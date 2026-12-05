"""Build the LA model with the live physics corridor's slope breaks rounded (traffic/smooth_road.py), as NEW files.

The original model (highway_usd/la_10_110/, pinned by checksum) is only read. Written to --out (default
highway_usd/la_10_110_smooth/):
- la_10_110_smooth.usda: the root layer (defaultPrim World) sublayering road_overrides.usda over the unchanged
  ../la_10_110/la_10_110_flat.usdc (the file the physics server loads);
- road_overrides.usda: `over` specs with the moved points (and extents) of the corridor ways' Deck, Structure,
  Barrier, PaintWhite, PaintYellow, LightPoles and Piers meshes; a point moves by its way's vertex height change
  interpolated at its place along the lane (the decks have a point row at every lane-graph vertex, so the rows move
  and no point is added); a pier point moves only within PIER_TOP_M of the deck above it (the columns stretch);
  where the Adams ramp's deck overlaps the main road's deck before J, the ramp's points are then put into the main
  deck's plane (they differed by up to 2.4 cm, and a crawling PhysX car stuck on that step: goal-ramp-12);
- lanegraph.json: the model lane graph with the moved vertices' heights (the physics server's Surface and grade
  feed-forward read it through the corridor manifest);
- corridors/<corridor>/corridor-manifest.json: the corridor manifest naming that lane graph (network unchanged);
- build-manifest.json: inputs' sha256, the rule and K, every break before and after, the moved stretches, clearances,
  the deck check (deck height under every lane centreline every 0.25 m against the new lane graph) and outputs' sha256.

Needs pxr and scipy: run with Isaac Sim's python, from the checkout root:
  C:\\isaacsim\\python.bat scripts/build_la_smooth_road.py --k 16
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import smooth_road as S  # noqa: E402

CORRIDOR = 'la-110-sb-adams-onramp'
CORRIDOR_DIR = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01' / CORRIDOR
FLAT = S.MODEL_DIR / 'la_10_110_flat.usdc'
LANEGRAPH = S.MODEL_DIR / 'lanegraph.json'
MESHES = ('Deck', 'Structure', 'Barrier', 'PaintWhite', 'PaintYellow', 'LightPoles', 'Piers')
PIER_TOP_M = 3.          # pier points within this of the deck height above them move with the deck
HOLD_M = 5.              # nodes this close to the window's ends keep their height
END_MARGIN_M = 2.        # the window stops this far inside the chain's ends
WINDOW_MARGIN_M = 10.    # the default window starts this far before the corridor network's start
EDGE_STEP_M, EDGE_REACH_M = 1., 8.   # clearance also checked across the deck beyond the outer lanes
DECK_STEP_M = .25
MOVED_M = .001
MERGE_MAIN_WAY, MERGE_RAMP_WAY = 113403570, 123561870   # the Adams merge: the decks overlap before J
MERGE_OVERLAP_S = (-30., -40.)   # ramp station from J: the ramp deck in the main deck's plane from the first, none from the second


# --------------------------------------------------------------------------- the model's surfaces

def world_triangles(stage, prims):
    """Triangles (m, 3, 3) of the given Mesh prims in world space (fans of each face)."""
    from pxr import UsdGeom
    cache = UsdGeom.XformCache()
    out = []
    for prim in prims:
        mesh = UsdGeom.Mesh(prim)
        pts = np.asarray(mesh.GetPointsAttr().Get(), float)
        if not len(pts):
            continue
        m = np.asarray(cache.GetLocalToWorldTransform(prim), float)
        pts = pts @ m[:3, :3] + m[3, :3]
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), int)
        idx = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), int)
        tris, k = [], 0
        for c in counts:
            f = idx[k:k + c]
            for j in range(1, c - 1):
                tris.append((f[0], f[j], f[j + 1]))
            k += c
        out.append(pts[np.asarray(tris)])
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


class Surfaces:
    """Heights of a set of triangles straight above or below query points (a uniform grid over their bounds)."""

    def __init__(self, tris, labels, cell=10.):
        self.tris, self.labels, self.cell = tris, np.asarray(labels), cell
        lo, hi = tris[:, :, :2].min(1), tris[:, :, :2].max(1)
        self.lo, self.hi = lo, hi
        self.grid = {}
        for t, (a, b) in enumerate(zip(np.floor(lo / cell).astype(int), np.floor(hi / cell).astype(int))):
            for i in range(a[0], b[0] + 1):
                for j in range(a[1], b[1] + 1):
                    self.grid.setdefault((i, j), []).append(t)

    def heights(self, x, y):
        """[(height, label)] of every triangle whose xy footprint holds (x, y)."""
        cand = self.grid.get((int(math.floor(x / self.cell)), int(math.floor(y / self.cell))), [])
        out = []
        for t in cand:
            a, b, c = self.tris[t]
            d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            if abs(d) < 1e-12:
                continue
            l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / d
            l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / d
            l3 = 1. - l1 - l2
            if min(l1, l2, l3) >= -1e-9:
                out.append((float(l1 * a[2] + l2 * b[2] + l3 * c[2]), str(self.labels[t])))
        return out


def way_of_prim(name):
    try:
        return int(name.rsplit('_', 1)[1])
    except (IndexError, ValueError):
        return None


def surface_sets(stage, own_ways):
    """Other roads' decks and the street decks (everything the corridor's ways must clear), and the corridor's own decks."""
    from pxr import Usd
    other, other_labels, own, own_labels = [], [], {}, {}
    for prim in stage.GetPrimAtPath('/World/Freeway').GetChildren():
        deck = prim.GetChild('Deck')
        if not deck:
            continue
        way = way_of_prim(prim.GetName())
        tris = world_triangles(stage, [deck])
        if way in own_ways:
            own[way] = tris
        else:
            other.append(tris)
            other_labels += [prim.GetName()] * len(tris)
    for tile in stage.GetPrimAtPath('/World/Streets').GetChildren():
        for child in tile.GetChildren():
            if child.GetName() == 'Deck':
                tris = world_triangles(stage, [child])
                other.append(tris)
                other_labels += [f'Streets/{tile.GetName()}'] * len(tris)
    return Surfaces(np.concatenate(other), other_labels), own


# --------------------------------------------------------------------------- the build

def lane_xy_at(graph, ways, lane_index, frac):
    """xy of a lane chain at fractional vertex indices (chains of one carriageway share vertex numbering)."""
    p, _ = S.chain(graph, ways, lane_index)
    i = np.arange(len(p))
    return np.stack([np.interp(frac, i, p[:, 0]), np.interp(frac, i, p[:, 1])], 1)


def build(args):
    from pxr import Gf, Sdf, Usd, UsdGeom, Vt
    t0 = time.perf_counter()
    graph = json.loads(LANEGRAPH.read_text(encoding='utf-8'))
    lanes = S.lanes_by_id(graph)
    prof, ramp = S.corridor_profile(graph), S.ramp_profile(graph)
    s_v, z_v = prof['s'], prof['points'][:, 2]
    manifest_in = CORRIDOR_DIR / 'corridor-manifest.json'
    manifest = json.loads(manifest_in.read_text(encoding='utf-8'))
    lo, hi = s_v[0] + END_MARGIN_M, s_v[-1] - END_MARGIN_M
    # by default only the corridor's own road (its network starts stations[1] m before J), with a margin
    window = args.window or (-float(manifest['layout']['stations_m'][1]) - WINDOW_MARGIN_M, hi)
    lo, hi = max(lo, window[0]), min(hi, window[1])
    breaks = [b for b in S.vertex_steps(s_v, z_v, args.break_pct) if lo + HOLD_M < b['s'] < hi - HOLD_M]
    ns, nz0, is_vertex = S.nodes(s_v, z_v, lo, hi)
    frac = np.interp(ns, s_v, np.arange(len(s_v)))
    stage = Usd.Stage.Open(str(FLAT))
    own_ways = set(S.UPSTREAM + S.DOWNSTREAM + S.RAMP)
    others, own_decks = surface_sets(stage, own_ways)

    # what lies above and below each node: under each lane's centre (and the ramp's, before J)
    queries = [lane_xy_at(graph, S.UPSTREAM + S.DOWNSTREAM, k, frac) for k in range(3)]
    ramp_xy = np.stack([np.interp(ns, ramp['s'], ramp['points'][:, k]) for k in (0, 1)], 1)
    ramp_on = (ns >= ramp['s'][0]) & (ns <= 0.)
    ramp_z0 = np.interp(ns, ramp['s'], ramp['points'][:, 2])
    # and across the rest of the deck: outward of the outer lanes (and both sides of the ramp) every EDGE_STEP_M while
    # the point is still on the corridor's own deck at that height
    own = Surfaces(np.concatenate(list(own_decks.values())), ['own'] * sum(len(t) for t in own_decks.values()))

    def outward(xy, sign):
        d = np.gradient(xy, axis=0)
        d /= np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)[:, None]
        return sign * np.stack([-d[:, 1], d[:, 0]], 1)        # left normal for sign +1
    edges = [(queries[0], outward(queries[0], 1.), nz0), (queries[2], outward(queries[2], -1.), nz0),
             (ramp_xy, outward(ramp_xy, 1.), ramp_z0), (ramp_xy, outward(ramp_xy, -1.), ramp_z0)]
    heights, side_by_side, deck_spots = [], [], 0
    for i in range(len(ns)):
        hs = []
        spots = [(q[i], nz0[i]) for q in queries] + ([(ramp_xy[i], ramp_z0[i])] if ramp_on[i] else [])
        for k, (xy, normal, zs) in enumerate(edges):
            if k >= 2 and not ramp_on[i]:
                continue
            for d in np.arange(EDGE_STEP_M, EDGE_REACH_M + 1e-9, EDGE_STEP_M):
                x, y = xy[i] + d * normal[i]
                if not any(abs(h - zs[i]) < S.SAME_LEVEL_M for h, _ in own.heights(x, y)):
                    break
                spots.append(((x, y), zs[i]))
                deck_spots += 1
        for (x, y), z_self in spots:
            for zo, label in others.heights(x, y):
                # a node's own height may differ from the ramp's by a centimetre: carry the separation over
                zo_node = nz0[i] - (z_self - zo)
                if abs(z_self - zo) < S.SAME_LEVEL_M:
                    side_by_side.append(dict(s=round(float(ns[i]), 2), surface=label, separation_m=round(z_self - zo, 3)))
                hs.append(zo_node)
        heights.append(hs)
    lower, upper = S.clearance_bounds(nz0, heights)
    held = (ns <= lo + HOLD_M) | (ns >= hi - HOLD_M)
    steepest = float(np.abs(S.grades_pct(s_v[(s_v >= lo) & (s_v <= hi)], z_v[(s_v >= lo) & (s_v <= hi)])).max()) / 100.
    # side-by-side surfaces at the same level: their meeting edge must not move
    for item in side_by_side:
        k = int(np.argmin(np.abs(ns - item['s'])))
        held[k] = True
    regions = [(a, b, k, None if pts < 0 else pts) for a, b, k, pts in (args.region or [])]
    caps = S.grade_caps(ns, nz0, steepest, S.regional((ns[1:] + ns[:-1]) / 2, args.steeper_pts, regions, 3))
    k_nodes = S.regional(ns[1:-1], args.k, regions, 2)
    nz = S.solve(ns, nz0, k_nodes, [b['s'] for b in breaks], lower=lower, upper=upper, held=held, grade_cap=caps,
                 vertex=is_vertex)
    ndz = nz - nz0
    ndz[np.abs(ndz) < 1e-6] = 0.

    # the existing vertices only
    changes = S.vertex_changes(ns, ns, ndz, prof['refs'], s_v)
    ramp_changes = S.vertex_changes(ns, ns, ndz, ramp['refs'], ramp['s'])
    changes.update({r: d for r, d in ramp_changes.items() if r[0] in S.RAMP})
    dz_by_way = {w: d for w, d in S.way_vertex_dz(graph, changes).items() if np.abs(d).max() > MOVED_M}
    new_graph = S.smoothed_graph(graph, dz_by_way)

    # breaks before and after, read at the vertices (middle lane and ramp)
    prof_new, ramp_new = S.corridor_profile(new_graph), S.ramp_profile(new_graph)
    def step_table(sv, zold, znew, least):
        old = {round(b['s'], 2): b for b in S.vertex_steps(sv, zold)}
        rows = []
        for b in S.vertex_steps(sv, znew):
            o = old[round(b['s'], 2)]
            if (abs(o['step_pct']) >= least or abs(b['step_pct']) >= least) and lo <= b['s'] <= hi:
                rows.append(dict(s=round(b['s'], 1), model_step_pct=round(o['step_pct'], 2),
                                 rounded_step_pct=round(b['step_pct'], 2), model_grades_pct=[round(o['grade_from_pct'], 2), round(o['grade_to_pct'], 2)],
                                 rounded_grades_pct=[round(b['grade_from_pct'], 2), round(b['grade_to_pct'], 2)],
                                 dz_m=round(b['z'] - o['z'], 3)))
        return rows
    corridor_steps = step_table(s_v, z_v, prof_new['points'][:, 2], .5)
    ramp_steps = step_table(ramp['s'], ramp['points'][:, 2], ramp_new['points'][:, 2], .5)

    # clearances after (node heights read at the vertex-only profile)
    z_vertex_only = np.interp(ns, prof_new['s'], prof_new['points'][:, 2])
    clear = []
    for i in range(len(ns)):
        for zo in heights[i]:
            sep0, sep1 = nz0[i] - zo, z_vertex_only[i] - zo
            if abs(sep0) >= S.SAME_LEVEL_M and abs(ndz[i]) > MOVED_M:
                clear.append((abs(sep1) - min(S.CLEARANCE_M, abs(sep0)), float(ns[i]), sep0, sep1))
    worst = min(clear) if clear else None

    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    lanegraph_out = out / 'lanegraph.json'
    lanegraph_out.write_text(json.dumps(new_graph, separators=(',', ':')), encoding='utf-8')

    # the USD overrides
    overrides = out / 'road_overrides.usda'
    root_layer = out / 'la_10_110_smooth.usda'
    for p in (overrides, root_layer):
        if p.exists():
            p.unlink()
    layer = Sdf.Layer.CreateNew(str(overrides))
    layer.comment = ('Moved points of the live physics corridor ways (scripts/build_la_smooth_road.py); '
                     'see build-manifest.json. Over la_10_110_flat.usdc.')
    root = Sdf.Layer.CreateNew(str(root_layer))
    root.defaultPrim = 'World'
    root.pseudoRoot.SetInfo('metersPerUnit', 1.)
    root.pseudoRoot.SetInfo('upAxis', 'Z')
    root.subLayerPaths.append('./road_overrides.usda')
    root.subLayerPaths.append(Path(os.path.relpath(FLAT, out)).as_posix())
    root.comment = ('The LA I-10/I-110 model with the live physics corridor slope breaks rounded '
                    f'(K = {args.k:g} m per 1% grade change). Built by scripts/build_la_smooth_road.py; '
                    'the original highway_usd/la_10_110 is unchanged.')
    root.Save()
    stage_new = Usd.Stage.Open(str(root_layer))
    stage_new.SetEditTarget(Usd.EditTarget(layer))
    moved = {}
    for prim in stage_new.GetPrimAtPath('/World/Freeway').GetChildren():
        way = way_of_prim(prim.GetName())
        if way not in dz_by_way:
            continue
        line = np.asarray(lanes[f'{way}_{1 if f"{way}_1" in lanes else 0}']['pts'], float)
        lane_z = line[:, 2]
        moved[prim.GetName()] = {}
        for name in MESHES:
            child = prim.GetChild(name)
            if not child:
                continue
            mesh = UsdGeom.Mesh(child)
            pts = np.asarray(mesh.GetPointsAttr().Get(), float)
            f = S.project_fraction(pts[:, :2], line[:, :2])
            dz = np.interp(f, np.arange(len(line)), dz_by_way[way])
            if name == 'Piers':
                deck_z = np.interp(f, np.arange(len(line)), lane_z)
                dz = np.where(pts[:, 2] >= deck_z - PIER_TOP_M, dz, 0.)
            if np.abs(dz).max() <= MOVED_M:
                continue
            new = pts.copy()
            new[:, 2] += dz
            mesh.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in new]))
            mesh.GetExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, new.min(0))), Gf.Vec3f(*map(float, new.max(0)))]))
            moved[prim.GetName()][name] = dict(points=len(pts), moved=int((np.abs(dz) > MOVED_M).sum()),
                                               raise_m=round(float(dz.max()), 3), lower_m=round(float(dz.min()), 3))

    # the ramp deck where it overlaps the main road's deck: into the main deck's plane (traffic/smooth_road.py)
    overlap = None
    if args.merge_overlap:
        main_prim = stage_new.GetPrimAtPath(f'/World/Freeway/CA_110_{MERGE_MAIN_WAY}')
        ramp_prim = stage_new.GetPrimAtPath(f'/World/Freeway/motorway_link_{MERGE_RAMP_WAY}')
        main_deck = np.asarray(UsdGeom.Mesh(main_prim.GetChild('Deck')).GetPointsAttr().Get(), float)
        main_line = np.asarray(lanes[f'{MERGE_MAIN_WAY}_1']['pts'], float)[:, :2]
        ramp_deck = np.asarray(UsdGeom.Mesh(ramp_prim.GetChild('Deck')).GetPointsAttr().Get(), float)
        ramp_xy = ramp['points'][:, :2]
        def ramp_station(xy):
            f = S.project_fraction(xy, ramp_xy)
            return np.interp(f, np.arange(len(ramp_xy)), ramp['s'])
        full, zero = MERGE_OVERLAP_S
        weight = np.clip((ramp_station(ramp_deck[:, :2]) - zero) / (full - zero), 0., 1.)
        deck_dz = S.merge_overlap_dz(ramp_deck, main_deck, main_line, weight)
        deck_dz[np.abs(deck_dz) < 1e-5] = 0.
        overlap = dict(rule=f'ramp way {MERGE_RAMP_WAY} deck points into way {MERGE_MAIN_WAY} deck plane; weight 1 from '
                            f'{full:g} m before J, 0 from {zero:g} m; the ramp lane by the same rule; other meshes take the nearest '
                            'deck point\'s change',
                       deck_points=len(ramp_deck), moved=int((np.abs(deck_dz) > MOVED_M).sum()),
                       raise_m=round(float(deck_dz.max()), 4), lower_m=round(float(deck_dz.min()), 4), meshes={})
        for name in MESHES:
            child = ramp_prim.GetChild(name)
            if not child:
                continue
            mesh = UsdGeom.Mesh(child)
            pts = np.asarray(mesh.GetPointsAttr().Get(), float)
            dz = deck_dz if name == 'Deck' else S.nearest_dz(pts[:, :2], ramp_deck[:, :2], deck_dz)
            if np.abs(dz).max() <= 1e-5:
                continue
            new = pts.copy()
            new[:, 2] += dz
            mesh.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in new]))
            mesh.GetExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, new.min(0))), Gf.Vec3f(*map(float, new.max(0)))]))
            overlap['meshes'][name] = int((np.abs(dz) > 1e-5).sum())
        for lane in new_graph['lanes']:
            if lane['way'] == MERGE_RAMP_WAY:
                p = np.asarray(lane['pts'], float)     # on the deck (within 1 mm): the same rule at its own points
                w = np.clip((ramp_station(p[:, :2]) - zero) / (full - zero), 0., 1.)
                lane_dz = S.merge_overlap_dz(p, main_deck, main_line, w)
                for q, d in zip(lane['pts'], np.where(np.abs(lane_dz) < 1e-5, 0., lane_dz)):
                    q[2] = float(q[2]) + float(d)
        lanegraph_out.write_text(json.dumps(new_graph, separators=(',', ':')), encoding='utf-8')
    layer.Save()

    # deck check: the composed deck under every lane centreline of the moved ways, against the new lane graph
    stage_check = Usd.Stage.Open(str(root_layer))
    deck_report = {}
    for prim in stage_check.GetPrimAtPath('/World/Freeway').GetChildren():
        way = way_of_prim(prim.GetName())
        if way not in dz_by_way:
            continue
        surf = Surfaces(world_triangles(stage_check, [prim.GetChild('Deck')]), [way] * 1, cell=5.)
        surf.labels = np.asarray([way] * len(surf.tris))
        worst_d, samples, found = 0., 0, 0
        for lane in new_graph['lanes']:
            if lane['way'] != way:
                continue
            p = np.asarray(lane['pts'], float)
            sl = S.arc(p)
            for sv in np.arange(DECK_STEP_M, sl[-1] - DECK_STEP_M, DECK_STEP_M):
                x, y, z = (np.interp(sv, sl, p[:, k]) for k in range(3))
                hs = [h for h, _ in surf.heights(x, y)]
                samples += 1
                if hs:
                    found += 1
                    worst_d = max(worst_d, min(abs(h - z) for h in hs))
        deck_report[prim.GetName()] = dict(samples=samples, deck_found=found, largest_difference_m=round(worst_d, 4))

    # the corridor manifest(s) naming the new lane graph
    lanegraph_rel = lanegraph_out.relative_to(ROOT).as_posix() if lanegraph_out.is_relative_to(ROOT) else str(lanegraph_out)
    lanegraph_sha = S.sha256(lanegraph_out)
    if manifest['lanegraph_sha256'] != S.sha256(LANEGRAPH):
        raise RuntimeError('The corridor manifest names a different lane graph')
    manifest_out = out / 'corridors' / CORRIDOR / 'corridor-manifest.json'
    S.write_json(manifest_out, S.smoothed_manifest(manifest, lanegraph_rel, lanegraph_sha))

    def runs(sv, mask):
        out_runs, start = [], None
        for i, m in enumerate(mask):
            if m and start is None:
                start = i
            if start is not None and (not m or i == len(mask) - 1):
                end = i if m else i - 1
                out_runs.append([round(float(sv[start]), 1), round(float(sv[end]), 1)])
                start = None
        return out_runs

    moved_mask = np.abs(ndz) > MOVED_M
    window = (s_v >= lo) & (s_v <= hi)
    record = dict(
        schema='la_10_110_smooth_v01',
        built_by='scripts/build_la_smooth_road.py (traffic/smooth_road.py)',
        built_s=round(time.perf_counter() - t0, 1),
        label=('A 3D-model copy for the live physics scene: the original highway_usd/la_10_110 is unchanged; the SUMO '
               'corridor networks and their manifests are unchanged (SUMO grades still come from the original lane graph).'),
        inputs={str(p.relative_to(ROOT).as_posix()): S.sha256(p) for p in (FLAT, LANEGRAPH, manifest_in)},
        rule=dict(k_m_per_pct=args.k, break_pct=args.break_pct, node_m=S.NODE_M, clearance_m=S.CLEARANCE_M,
                  same_level_m=S.SAME_LEVEL_M, hold_m=HOLD_M, grade_cap_pct=round(steepest * 100, 2), steeper_pts=args.steeper_pts,
                  regions=[dict(from_m=a, to_m=b, k_m_per_pct=k, steeper_pts=pts) for a, b, k, pts in regions],
                  window_m=[round(lo, 1), round(hi, 1)], pier_top_m=PIER_TOP_M,
                  profile='one profile along the middle lane (s = 0 at J); the ramp takes the same dz at the same s',
                  objective='least sum |dz| on the nodes (HiGHS via scipy)',
                  applied='the rounded profile read at the existing vertices only; points move, none are added'),
        breaks_rounded=[dict(s=round(b['s'], 1), step_pct=round(b['step_pct'], 2), z=round(b['z'], 3)) for b in breaks],
        corridor_vertex_steps=corridor_steps, ramp_vertex_steps=ramp_steps,
        largest_step_pct=dict(model=round(S.largest_step(s_v, z_v, lo, hi), 2),
                              rounded=round(S.largest_step(prof_new['s'], prof_new['points'][:, 2], lo, hi), 2),
                              ramp_model=round(S.largest_step(ramp['s'], ramp['points'][:, 2]), 2),
                              ramp_rounded=round(S.largest_step(ramp_new['s'], ramp_new['points'][:, 2]), 2)),
        steepest_grade_pct=dict(model=round(float(np.abs(S.grades_pct(s_v[window], z_v[window])).max()), 2),
                                rounded=round(float(np.abs(S.grades_pct(prof_new['s'][window], prof_new['points'][window, 2])).max()), 2)),
        moved_runs_m=runs(ns, moved_mask), largest_raise_m=round(float(ndz.max()), 3),
        largest_lowering_m=round(float(ndz.min()), 3),
        ways_moved={str(w): dict(largest_raise_m=round(float(d.max()), 3), largest_lowering_m=round(float(d.min()), 3),
                                 vertices_moved=int((np.abs(d) > MOVED_M).sum()), vertices=len(d))
                    for w, d in sorted(dz_by_way.items())},
        meshes_moved=moved,
        clearance=dict(rule='6.4 m to every other deck or street above or below, or the model\'s own if smaller',
                       worst_margin_m=None if worst is None else round(worst[0], 4),
                       at_s=None if worst is None else round(worst[1], 1),
                       model_separation_m=None if worst is None else round(worst[2], 3),
                       rounded_separation_m=None if worst is None else round(worst[3], 3),
                       side_by_side_held=side_by_side[:50], side_by_side_count=len(side_by_side),
                       sampled='under each lane centre and across the deck beyond the outer lanes every 1 m',
                       deck_edge_points=deck_spots),
        deck_check=deck_report,
        merge_overlap=overlap,
        node_profile=dict(s=[round(float(v), 3) for v in ns], dz=[round(float(v), 5) for v in ndz]),
        outputs={p.relative_to(out).as_posix(): S.sha256(p) for p in (root_layer, overrides, lanegraph_out, manifest_out)})
    S.write_json(out / 'build-manifest.json', record)
    summary = {k: v for k, v in record.items() if k not in ('node_profile', 'meshes_moved', 'corridor_vertex_steps', 'ramp_vertex_steps')}
    print(json.dumps(summary, indent=1)[:8000])
    print('corridor vertex steps (|step| >= 0.5% before or after):')
    for r in corridor_steps:
        if abs(r['model_step_pct']) >= 1 or abs(r['rounded_step_pct']) >= 1 or abs(r['dz_m']) > .001:
            print('  ', r)
    print('ramp:', [r for r in ramp_steps if abs(r['dz_m']) > .001 or abs(r['model_step_pct']) >= 1])
    return record


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--k', type=float, default=16., help='metres of road per 1%% grade change (16: the live run under 1%%)')
    parser.add_argument('--break-pct', type=float, default=S.BREAK_PCT)
    parser.add_argument('--region', type=float, nargs=4, action='append', metavar=('S0', 'S1', 'K', 'PTS'),
                        help='K and steeper-pts (negative: none) for s0 <= s < s1 from J; repeatable, later wins')
    parser.add_argument('--steeper-pts', type=float, default=None,
                        help='no node segment more than this many grade points steeper than the model there')
    parser.add_argument('--window', type=float, nargs=2, default=None, help='s from J (m): only round inside')
    parser.add_argument('--out', type=Path, default=S.SMOOTH_DIR)
    parser.add_argument('--no-merge-overlap', dest='merge_overlap', action='store_false',
                        help='leave the ramp deck where it overlaps the main deck (the first build, before goal-ramp-12)')
    args = parser.parse_args(argv)
    if Path(args.out).resolve() == S.MODEL_DIR.resolve():
        parser.error('Never write into the original model')
    build(args)


if __name__ == '__main__':
    main()
