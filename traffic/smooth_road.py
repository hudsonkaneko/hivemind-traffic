"""Rounding the LA model's slope breaks on the live physics corridors (first CA-110 southbound at the Adams on-ramp;
since December 5, 2026 also Pasadena, the centre and the NW-loop exit: CORRIDORS below).

Why: the model lane graph (highway_usd/la_10_110/lanegraph.json) changes grade only at its vertices (about 4.8 m apart
here), and the road decks the PhysX cars ride follow those polylines with a point row at every vertex, so every vertex
is a kink. Where the grade changes by several percent (a short hump over a street just past the Adams junction J:
+4.46%, -7.00%, -5.03% within 18 m; and plateau edges of about 2.4-4.9% elsewhere) the cars' realized acceleration
leaves the command (physics plan v01's road strand, branch hak/physics-road-whatif-517e1a, 6a5949c; the live 24-car
run, December 4, 2026).

The rounding (this module's own code, following that sizing's rule):
- one height profile for the whole carriageway, along the middle lane's chain (lanes of a way share their heights
  vertex by vertex), with s measured from J (the start of the merge way); the ramp takes the same height change at the
  same s from J (its profile is within about 1 cm of the mainline's over the last 80 m);
- nodes at every vertex and at most NODE_M apart; least total height movement (sum |dz|, a linear programme) such
  that, around every break (a vertex whose grade changes by BREAK_PCT or more), the grade changes by at most 1% per K
  metres; elsewhere no node triple gets a sharper bend than the model's own or the bound, whichever is larger; no grade
  steeper than the steepest now within the window; clearances to every other deck and street above or below held at
  6.4 m or the model's own if smaller (the model's own rule); the window's ends held;
- the rounded profile is then read at the model's own vertices only: the decks' existing point rows move, no point is
  added, so a smaller kink is left at each vertex (reported).

The linear programme needs scipy (Isaac Sim's python has it; the traffic venv does not): solve() imports it on call.
Everything else here is numpy and runs anywhere. scripts/build_la_smooth_road.py drives it and writes the files.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = ROOT / 'highway_usd/la_10_110'
SMOOTH_DIR = ROOT / 'highway_usd/la_10_110_smooth'
SMOOTH_MODEL = SMOOTH_DIR / 'la_10_110_smooth.usda'
SMOOTH_LANEGRAPH = SMOOTH_DIR / 'lanegraph.json'
SMOOTH_CORRIDORS = SMOOTH_DIR / 'corridors'

# the corridor's ways (outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/corridor-manifest.json):
UPSTREAM = (148252682, 148252661, 148252691, 113403574, 229633966, 113403570)
DOWNSTREAM = (113403573, 113403566)
RAMP = (526743920, 123561870)
MIDDLE_LANE = 1


@dataclass(frozen=True)
class Corridor:
    """One corridor's ways in the model lane graph (its corridor manifest's lane_graph_ways), s = 0 at J: the last
    vertex of the last upstream way (the merge way's first vertex), where the ramp's lane also ends.
    merge_overlap: (main way, ramp way, station from J where the ramp deck is fully in the main deck's plane, station
    where it is not at all) for a ramp deck lying over the main deck before J, or None.
    ramp_follows_main: the ramp takes the main road's height change at the same s wherever the main road moved (the
    Adams build, December 4); otherwise only where the ramp's deck meets the main road's deck (scripts/build_la_smooth_road
    .py), easing to its own heights elsewhere."""
    id: str
    upstream: tuple
    downstream: tuple
    ramp: tuple
    manifest: Path
    merge_overlap: tuple | None = None
    ramp_follows_main: bool = False

    @property
    def ways(self):
        return tuple(self.upstream) + tuple(self.downstream) + tuple(self.ramp)


# the corridors the live scene drives (traffic/la_live.CORRIDORS): where each corridor's manifest lives
BENCHMARK_CORRIDORS = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01'
LIVE_CORRIDORS = ROOT / 'outputs/live-loop/la-corridors-live-01'     # scripts/build_la_live_corridors.py
CORRIDOR_FOLDERS = {'la-110-sb-adams-onramp': BENCHMARK_CORRIDORS, 'la-110-nb-pasadena-onramp': BENCHMARK_CORRIDORS,
                    'la-10-wb-centre-onramp': LIVE_CORRIDORS, 'la-10-eb-nw-loop-onramp': LIVE_CORRIDORS}
# where a ramp's deck overlaps the main road's deck before J (the Adams merge: goal-ramp-12)
MERGE_OVERLAPS = {'la-110-sb-adams-onramp': (113403570, 123561870, -30., -40.)}
RAMP_FOLLOWS_MAIN = {'la-110-sb-adams-onramp'}       # the December 4 rule, kept so Adams' road is unchanged


def corridor_from_manifest(path, merge_overlap=None, ramp_follows_main=False):
    """A Corridor from a corridor manifest's lane_graph_ways (ramp ways from its ramp lanes, in order)."""
    m = json.loads(Path(path).read_text(encoding='utf-8'))
    ways = m['lane_graph_ways']
    ramp = tuple(int(lane.rsplit('_', 1)[0]) for lane in ways['ramp_lanes'])
    return Corridor(m['id'], tuple(int(w) for w in ways['upstream']), tuple(int(w) for w in ways['downstream']), ramp,
                    Path(path), merge_overlap, ramp_follows_main)


def corridor(ident):
    """The named live corridor (CORRIDOR_FOLDERS), read from its manifest."""
    return corridor_from_manifest(CORRIDOR_FOLDERS[ident] / ident / 'corridor-manifest.json', MERGE_OVERLAPS.get(ident),
                                  ident in RAMP_FOLLOWS_MAIN)


ADAMS = Corridor('la-110-sb-adams-onramp', UPSTREAM, DOWNSTREAM, RAMP,
                 BENCHMARK_CORRIDORS / 'la-110-sb-adams-onramp' / 'corridor-manifest.json',
                 MERGE_OVERLAPS['la-110-sb-adams-onramp'], True)

BREAK_PCT = 1.             # a vertex whose grade changes by this much or more is rounded
NODE_M = 1.                # largest node spacing of the rounded profile
CLEARANCE_M = 6.4          # the model's deck-to-deck clearance (la_10_110.usda customLayerData minClearance)
SAME_LEVEL_M = .5          # surfaces closer than this vertically are side by side, not above or below
TOL = 1e-9
JOIN_M = .01               # consecutive ways' lanes meet within this (the model has a 3 mm joint on lanes 0 and 2)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def lanes_by_id(graph):
    return {lane['id']: lane for lane in graph['lanes']}


# --------------------------------------------------------------------------- profiles

def chain(graph, ways, lane_index):
    """The polyline of one lane index along consecutive ways: points (n, 3) and, per point, (way, vertex index).
    A shared end vertex is kept once and belongs to the earlier way (and is also the later way's vertex 0)."""
    lanes = lanes_by_id(graph)
    pts, refs = [], []
    for k, way in enumerate(ways):
        p = lanes[f'{way}_{lane_index}']['pts']
        start = 0 if k == 0 else 1
        if k:
            if np.hypot(p[0][0] - pts[-1][0], p[0][1] - pts[-1][1]) > JOIN_M or abs(p[0][2] - pts[-1][2]) > JOIN_M:
                raise ValueError(f'{way}_{lane_index} does not start where the previous way ends')
        for i in range(start, len(p)):
            pts.append(tuple(map(float, p[i])))
            refs.append((way, i))
    return np.asarray(pts), refs


def arc(points):
    return np.concatenate([[0.], np.cumsum(np.hypot(*np.diff(points[:, :2], axis=0).T))])


def corridor_profile(graph, corridor=None):
    """The carriageway's profile along the middle lane, s = 0 at J (the merge way's first vertex). Adams by default."""
    c = corridor or ADAMS
    up = tuple(c.upstream)
    p, refs = chain(graph, up + tuple(c.downstream), MIDDLE_LANE)
    s = arc(p)
    j = next(i for i, r in enumerate(refs) if r == (up[-1], len(lanes_by_id(graph)[f'{up[-1]}_{MIDDLE_LANE}']['pts']) - 1))
    return dict(s=s - s[j], points=p, refs=refs, junction=j)


def ramp_profile(graph, corridor=None):
    """The on-ramp's lane, s = 0 at J (its last vertex), negative before. Adams by default."""
    p, refs = chain(graph, tuple((corridor or ADAMS).ramp), 0)
    s = arc(p)
    return dict(s=s - s[-1], points=p, refs=refs)


def grades_pct(s, z):
    return np.diff(z) / np.diff(s) * 100.


def vertex_steps(s, z, least=0.):
    """Every interior vertex's grade change (%), as (s, z, grade before, grade after, step) for |step| >= least."""
    g = grades_pct(s, z)
    out = []
    for i, step in enumerate(np.diff(g)):
        if abs(step) >= least:
            out.append(dict(s=float(s[i + 1]), z=float(z[i + 1]), grade_from_pct=float(g[i]),
                            grade_to_pct=float(g[i + 1]), step_pct=float(step)))
    return out


def largest_step(s, z, lo=-np.inf, hi=np.inf):
    """Largest |grade change| (%) at an interior vertex with lo <= s <= hi."""
    g = grades_pct(s, z)
    steps = np.abs(np.diff(g))
    inside = (s[1:-1] >= lo) & (s[1:-1] <= hi)
    return float(steps[inside].max()) if inside.any() else 0.


def nodes(s_vertices, z_vertices, lo, hi, spacing=NODE_M):
    """Node stations from lo to hi: every vertex inside plus fill points at most `spacing` apart; heights linear.
    Returns (s, z, is_vertex)."""
    inside = s_vertices[(s_vertices > lo) & (s_vertices < hi)]
    marks = np.concatenate([[lo], inside, [hi]])
    out = [marks[:1]]
    for a, b in zip(marks[:-1], marks[1:]):
        n = max(1, int(np.ceil((b - a) / spacing - 1e-9)))
        out.append(a + (b - a) * np.arange(1, n + 1) / n)
    s = np.concatenate(out)
    is_vertex = np.isin(s, inside)
    return s, np.interp(s, s_vertices, z_vertices), is_vertex


def curvature_coefficients(s):
    """Second-derivative stencil (a, b, c weights) of every interior node on a non-uniform grid."""
    h1, h2 = np.diff(s)[:-1], np.diff(s)[1:]
    return np.stack([2. / (h1 * (h1 + h2)), -2. / (h1 * h2), 2. / (h2 * (h1 + h2))], axis=1)


def curvature_limits(s, z0, k, break_s):
    """Per interior node: 1/(100 K) where a break lies within the triple's span, else max(bound, the model's own).
    K is a number or one per interior node (see regional())."""
    coef = curvature_coefficients(s)
    own = np.abs(coef[:, 0] * z0[:-2] + coef[:, 1] * z0[1:-1] + coef[:, 2] * z0[2:])
    bound = 1. / (100. * np.asarray(k, float))
    marks = np.asarray(sorted(break_s), float)
    lo, hi = s[:-2] - 1e-6, s[2:] + 1e-6
    rounded = np.array([bool(np.any((marks >= a) & (marks <= b))) for a, b in zip(lo, hi)]) if len(marks) else \
        np.zeros(len(lo), bool)
    return np.where(rounded, bound, np.maximum(bound, own + TOL)), coef


def solve(s, z0, k, break_s, *, lower=None, upper=None, held=None, grade_cap=None, vertex=None, target=None,
          weight=None):
    """Least sum |z - z0| with the curvature limits, |grade| <= grade_cap (fraction; a number, or one per node
    segment), lower <= z <= upper (per node,
    None or inf for none) and z == z0 at `held` nodes (bool mask). With `vertex` (bool mask of the nodes that are model
    vertices), the bounds also hold for the profile read at the vertices only (straight between them), which is what
    the moved deck rows give. With `target` (and `weight`, per node), the cost is sum weight |z - target| instead; the
    curvature limits still come from z0 (a ramp following the main road's new heights where its deck meets it).
    Returns z. Needs scipy (HiGHS)."""
    from scipy.optimize import linprog
    from scipy.sparse import coo_matrix
    n = len(s)
    limits, coef = curvature_limits(s, z0, k, break_s)
    rows, cols, vals, rhs = [], [], [], []

    def add(entries, bound):
        r = len(rhs)
        for c, v in entries:
            rows.append(r), cols.append(c), vals.append(v)
        rhs.append(bound)

    for i, (w, lim) in enumerate(zip(coef, limits)):
        add([(i, w[0]), (i + 1, w[1]), (i + 2, w[2])], lim)
        add([(i, -w[0]), (i + 1, -w[1]), (i + 2, -w[2])], lim)
    if grade_cap is not None:
        h = np.diff(s)
        caps = np.broadcast_to(np.asarray(grade_cap, float), (n - 1,))
        for i in range(n - 1):
            add([(i + 1, 1. / h[i]), (i, -1. / h[i])], caps[i] + TOL)
            add([(i + 1, -1. / h[i]), (i, 1. / h[i])], caps[i] + TOL)
    if vertex is not None and (lower is not None or upper is not None):
        vi = np.nonzero(vertex)[0]
        for i in range(n):
            if vertex[i]:
                continue
            j = int(np.searchsorted(s[vi], s[i]))
            if j == 0 or j >= len(vi):
                continue
            a, b = vi[j - 1], vi[j]
            t = (s[i] - s[a]) / (s[b] - s[a])
            if lower is not None and np.isfinite(lower[i]):
                add([(a, -(1. - t)), (b, -t)], -float(lower[i]))
            if upper is not None and np.isfinite(upper[i]):
                add([(a, 1. - t), (b, t)], float(upper[i]))
    goal = z0 if target is None else np.asarray(target, float)
    for i in range(n):                                    # |z - goal| <= t
        add([(i, 1.), (n + i, -1.)], goal[i])
        add([(i, -1.), (n + i, -1.)], -goal[i])
    a_ub = coo_matrix((vals, (rows, cols)), shape=(len(rhs), 2 * n)).tocsr()
    bounds = []
    for i in range(n):
        lo = None if lower is None or not np.isfinite(lower[i]) else float(lower[i])
        hi = None if upper is None or not np.isfinite(upper[i]) else float(upper[i])
        if held is not None and held[i]:
            lo = hi = float(z0[i])
        bounds.append((lo, hi))
    bounds += [(0., None)] * n
    cost = np.concatenate([np.zeros(n), np.ones(n) if weight is None else np.asarray(weight, float)])
    res = linprog(cost, A_ub=a_ub, b_ub=np.asarray(rhs), bounds=bounds, method='highs')
    if res.status != 0:
        raise RuntimeError(f'No rounding fits (K = {np.unique(np.round(np.asarray(k, float), 3)).tolist()}): {res.message}')
    return res.x[:n]


def grade_caps(s, z0, steepest, steeper_pts=None):
    """Per node segment, the largest |grade| (fraction) allowed: the steepest now, and with steeper_pts, also no more
    than that many points steeper than the model's own grade on that segment (a raised stretch's approaches may not
    steepen beyond it: a steeper approach asks more drive than the SUMO side, which keeps the original heights,
    plans for)."""
    g0 = np.abs(np.diff(z0) / np.diff(s))
    caps = np.full(len(g0), float(steepest))
    if steeper_pts is not None:
        pts = np.asarray(steeper_pts, float)
        caps = np.where(np.isfinite(pts), np.minimum(caps, g0 + np.where(np.isfinite(pts), pts, 0.) / 100.), caps)
    return np.maximum(caps, g0)


def regional(at_s, default, regions, column):
    """A value per station: `default`, or a region's (s0, s1, K, steeper_pts) column where s0 <= s < s1 (later regions
    win). Used for K per interior node (at_s = the node) and steeper_pts per segment (at_s = its middle)."""
    out = np.full(len(at_s), np.nan if default is None else float(default))
    for region in regions or ():
        value = region[column]
        out[(at_s >= region[0]) & (at_s < region[1])] = np.nan if value is None else float(value)
    return out


def clearance_bounds(z0, others, margin=0.):
    """Per node, the lowest and highest height keeping each other surface (list of heights per node) at least
    CLEARANCE_M (+ margin) away, or as far as it is now if nearer. Side-by-side surfaces (within SAME_LEVEL_M) are
    ignored here. The margin covers reading the rounded profile at the vertices only (straight between them)."""
    lower = np.full(len(z0), -np.inf)
    upper = np.full(len(z0), np.inf)
    for i, heights in enumerate(others):
        for zo in heights:
            sep = z0[i] - zo
            if abs(sep) < SAME_LEVEL_M:
                continue
            need = min(CLEARANCE_M + margin, abs(sep)) - 1e-4
            if sep > 0:
                lower[i] = max(lower[i], zo + need)
            else:
                upper[i] = min(upper[i], zo - need)
    return lower, upper


# --------------------------------------------------------------------------- applying a height change

def vertex_changes(profile_s, dz_nodes_s, dz_nodes, refs, s_vertices):
    """{(way, vertex index): dz} for a chain's vertices at stations s_vertices (dz 0 outside the nodes)."""
    dz = np.interp(s_vertices, dz_nodes_s, dz_nodes, left=0., right=0.)
    out = {}
    for ref, d in zip(refs, dz):
        out[ref] = float(d)
    return out


def way_vertex_dz(graph, changes):
    """{way: array of dz per vertex index} from {(way, i): dz}; a chain's shared end vertex sets both ways' copies."""
    lanes = lanes_by_id(graph)
    out = {}
    for (way, i), d in changes.items():
        n = len(lanes[f'{way}_0']['pts'])
        out.setdefault(way, np.zeros(n))[i] = d
    # the vertex shared by consecutive ways: vertex 0 of a way equals the previous way's last vertex
    for way, arr in out.items():
        lane = lanes[f'{way}_0']
        for pred in lane['pred']:
            pw = lanes[pred]['way']
            if pw in out and (pw, len(lanes[f'{pw}_0']['pts']) - 1) in changes and (way, 0) not in changes:
                arr[0] = changes[(pw, len(lanes[f'{pw}_0']['pts']) - 1)]
    return out


def smoothed_graph(graph, dz_by_way):
    """A copy of the lane graph with every lane of each way raised by its vertex dz (lanes of a way share rows)."""
    out = copy.deepcopy(graph)
    for lane in out['lanes']:
        d = dz_by_way.get(lane['way'])
        if d is None:
            continue
        if len(d) != len(lane['pts']):
            raise ValueError(f"{lane['id']}: {len(lane['pts'])} points, {len(d)} changes")
        for p, dd in zip(lane['pts'], d):
            p[2] = float(p[2]) + float(dd)
    return out


def project_fraction(points_xy, line_xy):
    """For each point, its position on the polyline as a fractional vertex index (segment + u, clamped)."""
    a, d = line_xy[:-1], line_xy[1:] - line_xy[:-1]
    n = np.maximum((d ** 2).sum(1), 1e-12)
    out = np.empty(len(points_xy))
    for k, q in enumerate(np.asarray(points_xy, float)):
        u = np.clip(((q - a) * d).sum(1) / n, 0., 1.)
        dist = np.hypot(*(q - a - u[:, None] * d).T)
        i = int(np.argmin(dist))
        out[k] = i + u[i]
    return out


def merge_overlap_dz(points, main_deck, main_line_xy, weight):
    """Height change putting points of a joining way's deck into the plane of the main way's deck where they overlap.

    Where the Adams on-ramp's deck lies over the main road's deck before J, the two meshes differ in height by up to
    1.5 cm in the model and 2.4 cm after rounding; a PhysX car crawling along the seam pressed a tyre against that step
    and could not move on (goal-ramp-12). The main deck's rows are level across, so the target height at a point is
    the main deck's height at the point's station along `main_line_xy`. `weight` (0..1 per point) tapers it in."""
    points, main_deck = np.asarray(points, float), np.asarray(main_deck, float)
    fm = project_fraction(main_deck[:, :2], main_line_xy)
    order = np.argsort(fm, kind='stable')
    target = np.interp(project_fraction(points[:, :2], main_line_xy), fm[order], main_deck[order, 2])
    return np.asarray(weight, float) * (target - points[:, 2])


def nearest_dz(points_xy, source_xy, source_dz):
    """Each point takes the height change of the nearest source point (in plan)."""
    points_xy, source_xy = np.asarray(points_xy, float), np.asarray(source_xy, float)
    out = np.empty(len(points_xy))
    for k, q in enumerate(points_xy):
        out[k] = source_dz[int(np.argmin(((source_xy - q) ** 2).sum(1)))]
    return out


def point_dz(points_xy, line_xy, vertex_dz):
    """Height change of mesh points of a way: its vertex dz interpolated at each point's place along the lane."""
    f = project_fraction(points_xy, line_xy)
    return np.interp(f, np.arange(len(vertex_dz)), vertex_dz)


def smoothed_manifest(manifest, lanegraph_rel, lanegraph_sha):
    """A corridor manifest naming the smoothed lane graph (network and everything else unchanged)."""
    out = dict(manifest)
    out['lanegraph'] = lanegraph_rel
    out['lanegraph_sha256'] = lanegraph_sha
    out['smoothed_from'] = dict(lanegraph=manifest['lanegraph'], lanegraph_sha256=manifest['lanegraph_sha256'])
    return out


def write_json(path, obj):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(obj, indent=1), encoding='utf-8')
