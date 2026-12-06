"""Build the LA model with the live physics corridors' slope breaks rounded (traffic/smooth_road.py), as NEW files.

Corridors (traffic/smooth_road.CORRIDOR_FOLDERS): Adams (December 4, 2026), and since December 5 Pasadena, the centre
and the NW-loop exit, rounded one after another into one model copy; each corridor's clearances are checked against
the model as already rounded for the corridors before it. A ramp takes the main road's height change where its deck
meets the main road's deck goes into the main road's new profile, its own breaks rounded too (ramp_heights; Adams
keeps its December 4 rule: the main road's change at the same s).

The original model (highway_usd/la_10_110/, pinned by checksum) is only read. Written to --out (default
S.SMOOTH_DIR):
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
- corridors/<corridor>/corridor-manifest.json: each corridor's manifest naming that lane graph (network unchanged);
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

CORRIDORS = tuple(S.CORRIDOR_FOLDERS)      # all four live corridors, Adams first (its result is today's build)
FLAT = S.MODEL_DIR / 'la_10_110_flat.usdc'
LANEGRAPH = S.MODEL_DIR / 'lanegraph.json'
MESHES = ('Deck', 'Structure', 'Barrier', 'PaintWhite', 'PaintYellow', 'LightPoles', 'Piers')
PIER_TOP_M = 3.          # pier points within this of the deck height above them move with the deck
HOLD_M = 5.              # nodes this close to the window's ends keep their height
END_MARGIN_M = 2.        # the window stops this far inside the chain's ends
WINDOW_MARGIN_M = 10.    # the default window starts this far before the corridor network's start
EDGE_STEP_M, EDGE_REACH_M = 1., 8.   # clearance also checked across the deck beyond the outer lanes
DECK_STEP_M = .25
CHECK_STEP_M = 2.        # final_clearance: sample spacing along every moved lane
MOVED_M = .001
BREAK_HELD_M = 2.        # a break with a held node this close is not rounded (it could not be)
SURFACE_NEAR_M = 30.     # side-by-side surfaces named for a break not rounded: within this along the road
OVERLAP_CHECK_M = .5     # ramp deck points within this of a main deck's height are on it (overlap report)
TOUCH_LEVEL_M = .3       # ramp_touch: deck within this of the line from the ramp's lane to the main lane counts
TOUCH_SAMPLES = 41       # ramp_touch: points sampled along that line
TOUCH_GAP_M = 25.        # touch_runs: gaps up to this long between touching vertices are bridged
TOUCH_WEIGHT = 100.      # ramp_heights: cost per metre off the main road's profile where the decks meet
RAMP_OFF_MAIN_M = .05    # ramp_heights: a ramp break whose rounding leaves the main road by more than this is kept
RAMP_BREAK_NEAR_M = 10.  # ... measured at nodes within this of the break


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


def set_points(mesh, new):
    from pxr import Gf, Vt
    mesh.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in new]))
    mesh.GetExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, new.min(0))), Gf.Vec3f(*map(float, new.max(0)))]))


def prim_of_way(stage, way):
    for prim in stage.GetPrimAtPath('/World/Freeway').GetChildren():
        if way_of_prim(prim.GetName()) == way:
            return prim
    return None


def ramp_on_main(stage, corridor):
    """{(ramp way, deck point index): ramp deck height minus the main deck's} for the ramp's deck points lying on one of
    the corridor's main-road decks (within OVERLAP_CHECK_M)."""
    from pxr import UsdGeom
    mains = [prim_of_way(stage, w) for w in tuple(corridor.upstream) + tuple(corridor.downstream)]
    tris = [world_triangles(stage, [p.GetChild('Deck')]) for p in mains if p and p.GetChild('Deck')]
    surf = Surfaces(np.concatenate(tris), ['main'] * sum(len(t) for t in tris), cell=5.)
    out = {}
    for way in corridor.ramp:
        prim = prim_of_way(stage, way)
        if not prim or not prim.GetChild('Deck'):
            continue
        m = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(prim.GetChild('Deck')), float)
        pts = np.asarray(UsdGeom.Mesh(prim.GetChild('Deck')).GetPointsAttr().Get(), float) @ m[:3, :3] + m[3, :3]
        for k, (x, y, z) in enumerate(pts):
            near = [z - h for h, _ in surf.heights(x, y) if abs(h - z) < OVERLAP_CHECK_M]
            if near:
                out[(way, k)] = (min(near, key=abs), float(x), float(y))
    return out


def overlap_change(before, after):
    """How rounding changed the ramp deck's height against the main deck where they overlap."""
    keys = sorted(set(before) & set(after))
    change = [after[k][0] - before[k][0] for k in keys]
    worst = int(np.argmax(np.abs(change))) if change else None
    return dict(points=len(keys), largest_model_difference_m=round(max((abs(before[k][0]) for k in keys), default=0.), 4),
                largest_rounded_difference_m=round(max((abs(after[k][0]) for k in keys), default=0.), 4),
                largest_change_m=None if worst is None else round(float(change[worst]), 4),
                at_xy=None if worst is None else [round(v, 1) for v in before[keys[worst]][1:]],
                changed_over_1cm=int(sum(abs(v) > .01 for v in change)))


def ramp_touch(c, graph, own_decks, ramp):
    """Per ramp vertex: True where the deck is continuous (within TOUCH_LEVEL_M of the straight line's height) from the
    ramp's lane to the nearest main lane's centre, i.e. the ramp's deck meets the main road's deck there."""
    ways = [w for w in c.ways if w in own_decks]
    surf = Surfaces(np.concatenate([own_decks[w] for w in ways]), ['own'] * sum(len(own_decks[w]) for w in ways), cell=5.)
    lanes = [S.chain(graph, tuple(c.upstream) + tuple(c.downstream), k)[0] for k in range(3)]
    out = []
    for x, y, z in ramp['points']:
        q, best = np.array([x, y]), None
        for p in lanes:
            a, d = p[:-1, :2], p[1:, :2] - p[:-1, :2]
            u = np.clip(((q - a) * d).sum(1) / np.maximum((d ** 2).sum(1), 1e-12), 0., 1.)
            foot = a + u[:, None] * d
            dist = np.hypot(*(q - foot).T)
            i = int(np.argmin(dist))
            if best is None or dist[i] < best[0]:
                best = (dist[i], foot[i], p[i, 2] + u[i] * (p[i + 1, 2] - p[i, 2]))
        _, foot, zf = best
        out.append(all(any(abs(h - (z + t * (zf - z))) < TOUCH_LEVEL_M for h, _ in surf.heights(*(q + t * (foot - q))))
                       for t in np.linspace(0., 1., TOUCH_SAMPLES)))
    return np.asarray(out)


def touch_runs(s, touching):
    """The stretches [s0, s1] where the ramp's deck meets the main deck, gaps of up to TOUCH_GAP_M bridged."""
    runs = []
    for i in np.nonzero(touching)[0]:
        if runs and s[i] - runs[-1][1] <= TOUCH_GAP_M + 1e-9:
            runs[-1][1] = float(s[i])
        else:
            runs.append([float(s[i]), float(s[i])])
    return runs


def ramp_start_joined(c, graph, others, ramp):
    """Whether something meets the ramp's start: a lane before it in the lane graph, or another deck or street at its
    height just behind it (then the start keeps its height)."""
    if S.lanes_by_id(graph)[f'{c.ramp[0]}_0']['pred']:
        return True
    p = ramp['points']
    d = (p[1, :2] - p[0, :2]) / max(float(np.hypot(*(p[1, :2] - p[0, :2]))), 1e-9)
    n = np.array([-d[1], d[0]])
    for back in (.5, 1., 2., 3.):
        for lat in (-2., 0., 2.):
            x, y = p[0, :2] - back * d + lat * n
            if any(abs(h - p[0, 2]) < S.SAME_LEVEL_M for h, _ in others.heights(x, y)):
                return True
    return False


def ramp_heights(c, graph, own_decks, others, ramp, prof, ns, nz, args):
    """The ramp's new heights. Where its deck meets the main road's deck (touch_runs) it goes into the main road's
    new profile (the height of the main road's middle lane at the ramp point's place along it; the main road's rows
    are level across); elsewhere it keeps its own heights as far as it can. Its own breaks are rounded by the same rule
    as the main road's (unless that would take it off the main road where the decks meet), its start is held if anything
    meets it (ramp_start_joined), and its clearances to every other
    deck and street are held like the main road's. The cost weights a metre off the main road TOUCH_WEIGHT times a
    metre of movement elsewhere, so where both cannot hold the ramp eases in and the record says by how much."""
    touching = ramp_touch(c, graph, own_decks, ramp)
    runs = touch_runs(ramp['s'], touching)
    rs, rz = ramp['s'], ramp['points'][:, 2]
    rn, rz0, rvert = S.nodes(rs, rz, rs[0], rs[-1])
    rxy = np.stack([np.interp(rn, rs, ramp['points'][:, k]) for k in (0, 1)], 1)
    main_xy = prof['points'][:, :2]

    def main_new_at(xy):
        f = S.project_fraction(xy, main_xy)
        return np.interp(np.interp(f, np.arange(len(main_xy)), prof['s']), ns, nz)
    def meets(sv):
        return np.array([any(a - 1e-9 <= v <= b + 1e-9 for a, b in runs) for v in sv], bool)
    follow = meets(rn)
    target = np.where(follow, main_new_at(rxy), rz0)
    weight = np.where(follow, TOUCH_WEIGHT, 1.)
    start_joined = ramp_start_joined(c, graph, others, ramp)
    held = (rn <= rn[0] + HOLD_M) if start_joined else np.zeros(len(rn), bool)
    lower, upper = S.clearance_bounds(rz0, [[h for h, _ in others.heights(x, y)] for x, y in rxy])
    breaks = [b['s'] for b in S.vertex_steps(rs, rz, args.break_pct) if not start_joined or b['s'] > rn[0] + HOLD_M]

    def run(brk):
        return S.solve(rn, rz0, args.k, brk, lower=lower, upper=upper, held=held, vertex=rvert, target=target,
                       weight=weight)
    z = run(breaks)
    # a ramp break where the decks meet and the main road does not bend with it cannot be rounded without leaving the
    # main road: kept as it is
    off = np.abs(z - target) * follow
    kept = [b for b in breaks if (off * (np.abs(rn - b) <= RAMP_BREAK_NEAR_M)).max() > RAMP_OFF_MAIN_M]
    if kept:
        breaks = [b for b in breaks if b not in kept]
        z = run(breaks)
    dz = np.interp(rs, rn, z - rz0)
    dz[np.abs(dz) < 1e-6] = 0.
    on = meets(rs)
    main_v = main_new_at(ramp['points'][:, :2])
    main_v0 = np.interp(np.interp(S.project_fraction(ramp['points'][:, :2], main_xy), np.arange(len(main_xy)), prof['s']),
                        prof['s'], prof['points'][:, 2])
    miss = np.abs(rz + dz - main_v) * on
    model_miss = np.abs(rz - main_v0) * on
    k = int(np.argmax(miss))
    info = dict(rule=("into the main road's new profile where the ramp's deck meets the main deck; its own breaks rounded; "
                      'start held; clearances held'),
                deck_meets_main_m=[[round(a, 1), round(b, 1)] for a, b in runs],
                touching_vertices=int(touching.sum()), vertices=len(rs), start_joined=bool(start_joined),
                ramp_breaks_rounded=[round(v, 1) for v in breaks], ramp_breaks_kept=[round(v, 1) for v in kept],
                off_main_m=dict(model=round(float(model_miss.max()), 4), rounded=round(float(miss[k]), 4),
                                at_s=round(float(rs[k]), 1)),
                off_main_last_40_m=dict(model=round(float((model_miss * (rs >= -40.)).max()), 4),
                                        rounded=round(float((miss * (rs >= -40.)).max()), 4)))
    return dz, info


def round_corridor(c, graph, stage, args):
    """Round one corridor against `stage` (the model as rounded so far). Returns (record, dz_by_way, the new lane graph)."""
    lanes = S.lanes_by_id(graph)
    prof, ramp = S.corridor_profile(graph, c), S.ramp_profile(graph, c)
    s_v, z_v = prof['s'], prof['points'][:, 2]
    manifest = json.loads(c.manifest.read_text(encoding='utf-8'))
    lo, hi = s_v[0] + END_MARGIN_M, s_v[-1] - END_MARGIN_M
    # only the corridor's own road (its network starts stations[1] m before J), with a margin
    lo = max(lo, -float(manifest['layout']['stations_m'][1]) - WINDOW_MARGIN_M)
    breaks = [b for b in S.vertex_steps(s_v, z_v, args.break_pct) if lo + HOLD_M < b['s'] < hi - HOLD_M]
    ns, nz0, is_vertex = S.nodes(s_v, z_v, lo, hi)
    frac = np.interp(ns, s_v, np.arange(len(s_v)))
    own_ways = set(c.ways)
    others, own_decks = surface_sets(stage, own_ways)
    main_ways = tuple(c.upstream) + tuple(c.downstream)

    # what lies above and below each node: under each lane's centre (and the ramp's, before J)
    queries = [lane_xy_at(graph, main_ways, k, frac) for k in range(3)]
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
    window = (s_v >= lo) & (s_v <= hi)
    steepest = float(np.abs(S.grades_pct(s_v[window], z_v[window])).max()) / 100.
    # side-by-side surfaces at the same level: their meeting edge must not move
    for item in side_by_side:
        held[int(np.argmin(np.abs(ns - item['s'])))] = True
    # a break with held nodes right at it cannot be rounded (the road beside it must keep its height): left as is
    kept, not_rounded = [], []
    for b in breaks:
        near = np.abs(ns - b['s']) <= BREAK_HELD_M
        if held[near].any():
            beside = sorted({item['surface'] for item in side_by_side if abs(item['s'] - b['s']) <= SURFACE_NEAR_M})
            not_rounded.append(dict(s=round(b['s'], 1), step_pct=round(b['step_pct'], 2), z=round(b['z'], 3),
                                    reason='held: a surface at the same level meets the deck here', surfaces=beside))
        else:
            kept.append(b)
    breaks = kept
    caps = S.grade_caps(ns, nz0, steepest, None)
    nz = S.solve(ns, nz0, args.k, [b['s'] for b in breaks], lower=lower, upper=upper, held=held, grade_cap=caps,
                 vertex=is_vertex)
    ndz = nz - nz0
    ndz[np.abs(ndz) < 1e-6] = 0.

    # the existing vertices only; the ramp by its corridor's rule
    changes = S.vertex_changes(ns, ns, ndz, prof['refs'], s_v)
    if c.ramp_follows_main:
        ramp_dz = np.interp(ramp['s'], ns, ndz, left=0., right=0.)
        ramp_rule = dict(rule='the main road\'s height change at the same s from J (the December 4 build)')
    else:
        ramp_dz, ramp_rule = ramp_heights(c, graph, own_decks, others, ramp, prof, ns, nz, args)
    changes.update({r: float(d) for r, d in zip(ramp['refs'], ramp_dz) if r[0] in c.ramp})
    dz_by_way = {w: d for w, d in S.way_vertex_dz(graph, changes).items() if np.abs(d).max() > MOVED_M}
    new_graph = S.smoothed_graph(graph, dz_by_way)

    # breaks before and after, read at the vertices (middle lane and ramp)
    prof_new, ramp_new = S.corridor_profile(new_graph, c), S.ramp_profile(new_graph, c)

    def step_table(sv, zold, znew, least):
        old = {round(b['s'], 2): b for b in S.vertex_steps(sv, zold)}
        rows = []
        for b in S.vertex_steps(sv, znew):
            o = old[round(b['s'], 2)]
            if (abs(o['step_pct']) >= least or abs(b['step_pct']) >= least) and lo <= b['s'] <= hi:
                rows.append(dict(s=round(b['s'], 1), model_step_pct=round(o['step_pct'], 2),
                                 rounded_step_pct=round(b['step_pct'], 2),
                                 model_grades_pct=[round(o['grade_from_pct'], 2), round(o['grade_to_pct'], 2)],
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

    record = dict(
        corridor_manifest=dict(path=c.manifest.relative_to(ROOT).as_posix(), sha256=S.sha256(c.manifest)),
        ways=dict(upstream=list(c.upstream), downstream=list(c.downstream), ramp=list(c.ramp)),
        window_m=[round(lo, 1), round(hi, 1)], grade_cap_pct=round(steepest * 100, 2),
        breaks_rounded=[dict(s=round(b['s'], 1), step_pct=round(b['step_pct'], 2), z=round(b['z'], 3)) for b in breaks],
        breaks_not_rounded=not_rounded,
        corridor_vertex_steps=corridor_steps, ramp_vertex_steps=ramp_steps,
        largest_step_pct=dict(model=round(S.largest_step(s_v, z_v, lo, hi), 2),
                              rounded=round(S.largest_step(prof_new['s'], prof_new['points'][:, 2], lo, hi), 2),
                              ramp_model=round(S.largest_step(ramp['s'], ramp['points'][:, 2]), 2),
                              ramp_rounded=round(S.largest_step(ramp_new['s'], ramp_new['points'][:, 2]), 2)),
        steepest_grade_pct=dict(model=round(float(np.abs(S.grades_pct(s_v[window], z_v[window])).max()), 2),
                                rounded=round(float(np.abs(S.grades_pct(prof_new['s'][window], prof_new['points'][window, 2])).max()), 2)),
        ramp=ramp_rule,
        moved_runs_m=runs(ns, np.abs(ndz) > MOVED_M), largest_raise_m=round(float(ndz.max()), 3),
        largest_lowering_m=round(float(ndz.min()), 3),
        ways_moved={str(w): dict(largest_raise_m=round(float(d.max()), 3), largest_lowering_m=round(float(d.min()), 3),
                                 vertices_moved=int((np.abs(d) > MOVED_M).sum()), vertices=len(d))
                    for w, d in sorted(dz_by_way.items())},
        clearance=dict(rule='6.4 m to every other deck or street above or below, or the model\'s own if smaller',
                       worst_margin_m=None if worst is None else round(worst[0], 4),
                       at_s=None if worst is None else round(worst[1], 1),
                       model_separation_m=None if worst is None else round(worst[2], 3),
                       rounded_separation_m=None if worst is None else round(worst[3], 3),
                       side_by_side_held=side_by_side[:50], side_by_side_count=len(side_by_side),
                       sampled='under each lane centre and across the deck beyond the outer lanes every 1 m',
                       deck_edge_points=deck_spots),
        node_profile=dict(s=[round(float(v), 3) for v in ns], dz=[round(float(v), 5) for v in ndz]))
    return record, dz_by_way, new_graph


def move_meshes(stage, graph0, dz_by_way):
    """Author every moved way's meshes' points (a point moves by its way's vertex dz at its place along the lane)."""
    from pxr import UsdGeom
    lanes = S.lanes_by_id(graph0)
    moved = {}
    for prim in stage.GetPrimAtPath('/World/Freeway').GetChildren():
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
            set_points(mesh, new)
            moved[prim.GetName()][name] = dict(points=len(pts), moved=int((np.abs(dz) > MOVED_M).sum()),
                                               raise_m=round(float(dz.max()), 3), lower_m=round(float(dz.min()), 3))
    return moved


def merge_overlap(stage, c, graph0, new_graph):
    """The ramp deck where it overlaps the main road's deck: into the main deck's plane (traffic/smooth_road.py)."""
    from pxr import UsdGeom
    main_way, ramp_way, full, zero = c.merge_overlap
    lanes = S.lanes_by_id(graph0)
    ramp = S.ramp_profile(graph0, c)
    main_prim, ramp_prim = prim_of_way(stage, main_way), prim_of_way(stage, ramp_way)
    main_deck = np.asarray(UsdGeom.Mesh(main_prim.GetChild('Deck')).GetPointsAttr().Get(), float)
    main_line = np.asarray(lanes[f'{main_way}_1']['pts'], float)[:, :2]
    ramp_deck = np.asarray(UsdGeom.Mesh(ramp_prim.GetChild('Deck')).GetPointsAttr().Get(), float)
    ramp_xy = ramp['points'][:, :2]

    def ramp_station(xy):
        f = S.project_fraction(xy, ramp_xy)
        return np.interp(f, np.arange(len(ramp_xy)), ramp['s'])
    weight = np.clip((ramp_station(ramp_deck[:, :2]) - zero) / (full - zero), 0., 1.)
    deck_dz = S.merge_overlap_dz(ramp_deck, main_deck, main_line, weight)
    deck_dz[np.abs(deck_dz) < 1e-5] = 0.
    overlap = dict(rule=f'ramp way {ramp_way} deck points into way {main_way} deck plane; weight 1 from '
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
        set_points(mesh, new)
        overlap['meshes'][name] = int((np.abs(dz) > 1e-5).sum())
    for lane in new_graph['lanes']:
        if lane['way'] == ramp_way:
            p = np.asarray(lane['pts'], float)     # on the deck (within 1 mm): the same rule at its own points
            w = np.clip((ramp_station(p[:, :2]) - zero) / (full - zero), 0., 1.)
            lane_dz = S.merge_overlap_dz(p, main_deck, main_line, w)
            for q, d in zip(lane['pts'], np.where(np.abs(lane_dz) < 1e-5, 0., lane_dz)):
                q[2] = float(q[2]) + float(d)
    return overlap


def deck_check(stage, graph, ways):
    """The composed deck under every lane centreline of the given ways, against the lane graph."""
    report = {}
    for prim in stage.GetPrimAtPath('/World/Freeway').GetChildren():
        way = way_of_prim(prim.GetName())
        if way not in ways:
            continue
        surf = Surfaces(world_triangles(stage, [prim.GetChild('Deck')]), [way] * 1, cell=5.)
        surf.labels = np.asarray([way] * len(surf.tris))
        worst_d, samples, found = 0., 0, 0
        for lane in graph['lanes']:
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
        report[prim.GetName()] = dict(samples=samples, deck_found=found, largest_difference_m=round(worst_d, 4))
    return report


def all_surfaces(stage):
    """Every freeway deck (labelled by its prim) and street deck of a stage."""
    tris, labels = [], []
    for prim in stage.GetPrimAtPath('/World/Freeway').GetChildren():
        deck = prim.GetChild('Deck')
        if deck:
            t = world_triangles(stage, [deck])
            tris.append(t)
            labels += [prim.GetName()] * len(t)
    for tile in stage.GetPrimAtPath('/World/Streets').GetChildren():
        for child in tile.GetChildren():
            if child.GetName() == 'Deck':
                t = world_triangles(stage, [child])
                tris.append(t)
                labels += [f'Streets/{tile.GetName()}'] * len(t)
    return Surfaces(np.concatenate(tris), labels)


def final_clearance(stage0, stage1, graph0, graph1, ways):
    """Across all rounded corridors at once: along every lane of every moved way (every CHECK_STEP_M, new lane graph),
    the vertical separation to every other deck or street above or below, against the model's at the same place.
    Each must be at least CLEARANCE_M, or the model's own if smaller."""
    before, after = all_surfaces(stage0), all_surfaces(stage1)
    prim_names = {way_of_prim(p.GetName()): p.GetName() for p in stage1.GetPrimAtPath('/World/Freeway').GetChildren()}
    lanes0 = S.lanes_by_id(graph0)
    worst, samples = None, 0
    for lane in graph1['lanes']:
        if lane['way'] not in ways:
            continue
        p1, p0 = np.asarray(lane['pts'], float), np.asarray(lanes0[lane['id']]['pts'], float)
        sl = S.arc(p1)
        own = prim_names.get(lane['way'])
        for sv in np.arange(0., sl[-1], CHECK_STEP_M):
            x, y = (np.interp(sv, sl, p1[:, k]) for k in (0, 1))
            z1, z0 = np.interp(sv, sl, p1[:, 2]), np.interp(sv, sl, p0[:, 2])
            h0 = [(h, lab) for h, lab in before.heights(x, y) if lab != own and abs(h - z0) >= S.SAME_LEVEL_M]
            h1 = [(h, lab) for h, lab in after.heights(x, y) if lab != own]
            samples += 1
            for a, lab in h0:              # the same surface after rounding: same label, the height nearest its own
                b = min((h for h, l1 in h1 if l1 == lab), key=lambda h: abs(h - a), default=None)
                if b is None:
                    continue
                margin = abs(z1 - b) - min(S.CLEARANCE_M, abs(z0 - a))
                if (z1 - b) * (z0 - a) < 0:
                    margin = -abs(margin) - 1.          # crossed through it
                if worst is None or margin < worst[0]:
                    worst = (margin, lane['id'], round(float(sv), 1), round(float(z0 - a), 3), round(float(z1 - b), 3))
    return dict(rule=("every lane of every moved way, every %g m: separation to other decks and streets >= %g m or the "
                      "model's own" % (CHECK_STEP_M, S.CLEARANCE_M)), samples=samples,
                worst_margin_m=None if worst is None else round(worst[0], 4),
                at=None if worst is None else dict(lane=worst[1], s_m=worst[2], model_separation_m=worst[3],
                                                    rounded_separation_m=worst[4]))


def build(args):
    from pxr import Sdf, Usd
    t0 = time.perf_counter()
    graph0 = json.loads(LANEGRAPH.read_text(encoding='utf-8'))
    lanegraph_sha0 = S.sha256(LANEGRAPH)
    corridors = [S.corridor(ident) for ident in args.corridors]
    seen = set()
    for c in corridors:
        if seen & set(c.ways):
            raise ValueError(f'{c.id} shares ways with an earlier corridor: {sorted(seen & set(c.ways))}')
        seen |= set(c.ways)
        if json.loads(c.manifest.read_text(encoding='utf-8'))['lanegraph_sha256'] != lanegraph_sha0:
            raise RuntimeError(f'{c.id}: the corridor manifest names a different lane graph')

    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    overrides = out / 'road_overrides.usda'
    root_layer = out / 'la_10_110_smooth.usda'
    for p in (overrides, root_layer):
        if p.exists():
            p.unlink()
    layer = Sdf.Layer.CreateNew(str(overrides))
    layer.comment = ('Moved points of the live physics corridors\' ways (scripts/build_la_smooth_road.py); '
                     'see build-manifest.json. Over la_10_110_flat.usdc.')
    layer.Save()
    root = Sdf.Layer.CreateNew(str(root_layer))
    root.defaultPrim = 'World'
    root.pseudoRoot.SetInfo('metersPerUnit', 1.)
    root.pseudoRoot.SetInfo('upAxis', 'Z')
    root.subLayerPaths.append('./road_overrides.usda')
    root.subLayerPaths.append(Path(os.path.relpath(FLAT, out)).as_posix())
    root.comment = ('The LA I-10/I-110 model with the live physics corridors\' slope breaks rounded '
                    f'(K = {args.k:g} m per 1% grade change). Built by scripts/build_la_smooth_road.py; '
                    'the original highway_usd/la_10_110 is unchanged.')
    root.Save()
    stage = Usd.Stage.Open(str(root_layer))
    stage.SetEditTarget(Usd.EditTarget(layer))

    graph = graph0
    records, moved_meshes, moved_ways = {}, {}, set()
    for c in corridors:
        print('rounding', c.id, flush=True)
        before = ramp_on_main(stage, c)
        record, dz_by_way, graph = round_corridor(c, graph, stage, args)
        moved_meshes.update(move_meshes(stage, graph0, dz_by_way))
        moved_ways |= set(dz_by_way)
        record['merge_overlap'] = merge_overlap(stage, c, graph0, graph) if (args.merge_overlap and c.merge_overlap) else None
        if record['merge_overlap']:
            moved_ways.add(c.merge_overlap[1])
        record['ramp_on_main_deck'] = overlap_change(before, ramp_on_main(stage, c))
        records[c.id] = record
    layer.Save()

    lanegraph_out = out / 'lanegraph.json'
    lanegraph_out.write_text(json.dumps(graph, separators=(',', ':')), encoding='utf-8')
    stage_check = Usd.Stage.Open(str(root_layer))
    decks = deck_check(stage_check, graph, moved_ways)
    clearance_all = final_clearance(Usd.Stage.Open(str(FLAT)), stage_check, graph0, graph, moved_ways)

    lanegraph_rel = lanegraph_out.relative_to(ROOT).as_posix() if lanegraph_out.is_relative_to(ROOT) else str(lanegraph_out)
    lanegraph_sha = S.sha256(lanegraph_out)
    manifests = {}
    for c in corridors:
        manifest = json.loads(c.manifest.read_text(encoding='utf-8'))
        manifest_out = out / 'corridors' / c.id / 'corridor-manifest.json'
        S.write_json(manifest_out, S.smoothed_manifest(manifest, lanegraph_rel, lanegraph_sha))
        manifests[c.id] = manifest_out

    record = dict(
        schema='la_10_110_smooth_v02',
        built_by='scripts/build_la_smooth_road.py (traffic/smooth_road.py)',
        built_s=round(time.perf_counter() - t0, 1),
        label=('A 3D-model copy for the live physics scene: the original highway_usd/la_10_110 is unchanged; the SUMO '
               'corridor networks and their manifests are unchanged (SUMO grades still come from the original lane graph).'),
        inputs={str(p.relative_to(ROOT).as_posix()): S.sha256(p) for p in [FLAT, LANEGRAPH] + [c.manifest for c in corridors]},
        rule=dict(k_m_per_pct=args.k, break_pct=args.break_pct, node_m=S.NODE_M, clearance_m=S.CLEARANCE_M,
                  same_level_m=S.SAME_LEVEL_M, hold_m=HOLD_M, pier_top_m=PIER_TOP_M,
                  profile='one profile along the middle lane (s = 0 at J); the ramp takes the same dz at the same s '
                          'where its lane lies at the main road\'s level (within same_level_m)',
                  order='corridors one after another; each against the model as rounded for those before it',
                  objective='least sum |dz| on the nodes (HiGHS via scipy)',
                  applied='the rounded profile read at the existing vertices only; points move, none are added'),
        corridors=records,
        meshes_moved=moved_meshes,
        deck_check=decks,
        clearance_all_corridors=clearance_all,
        outputs={p.relative_to(out).as_posix(): S.sha256(p) for p in [root_layer, overrides, lanegraph_out] + list(manifests.values())})
    S.write_json(out / 'build-manifest.json', record)
    for cid, r in records.items():
        print('=====', cid)
        print(json.dumps({k: v for k, v in r.items() if k not in ('node_profile', 'corridor_vertex_steps', 'ramp_vertex_steps')}, indent=1)[:5000])
        for row in r['corridor_vertex_steps']:
            if abs(row['model_step_pct']) >= 1 or abs(row['rounded_step_pct']) >= 1 or abs(row['dz_m']) > .001:
                print('  ', row)
        print('ramp:', [row for row in r['ramp_vertex_steps'] if abs(row['dz_m']) > .001 or abs(row['model_step_pct']) >= 1])
    print('deck check:', json.dumps(decks))
    print('clearance, all corridors:', json.dumps(clearance_all))
    print('built in', record['built_s'], 's')
    return record


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--k', type=float, default=16., help='metres of road per 1%% grade change (16: the live run under 1%%)')
    parser.add_argument('--break-pct', type=float, default=S.BREAK_PCT)
    parser.add_argument('--corridors', nargs='+', default=list(CORRIDORS), choices=list(CORRIDORS),
                        help='corridor ids, rounded in this order (default all four, Adams first)')
    parser.add_argument('--out', type=Path, default=S.SMOOTH_DIR)
    parser.add_argument('--no-merge-overlap', dest='merge_overlap', action='store_false',
                        help='leave the Adams ramp deck where it overlaps the main deck (the first build, before goal-ramp-12)')
    args = parser.parse_args(argv)
    if Path(args.out).resolve() == S.MODEL_DIR.resolve():
        parser.error('Never write into the original model')
    build(args)


if __name__ == '__main__':
    main()
