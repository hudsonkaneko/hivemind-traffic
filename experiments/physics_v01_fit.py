"""Physics plan v01 Step 2, offline: can a road profile that meets the Caltrans Highway Design Manual fit at the two
physics corridors' merges? Nothing is simulated, charged or changed; the 3D model is only read.

What is fitted, per corridor: the model lane graph's lanes the physics car drives through the merge, as three
branches that meet where the ramp joins the merge way (the junction J):
- the ramp, from the manifest's ramp lanes (its start held where it leaves the street, or REACH before J);
- the mainline before J, back along its upstream ways for REACH metres;
- the trunk after J (merge way and onward), forward for REACH metres.
Every lane of a way shares its height profile (the README: "Shared surface height"), so lane 2's profile stands for
the way's deck. Heights are sampled every DS metres along the centreline.

The linear programme (HiGHS through scipy) moves the heights as little as possible (sum of |dz|) subject to:
- the outer ends of each branch keep the model's height and grade (two nodes held at each outer end);
- curvature: grade change per metre at most 1/K, with the stopping-sight K of HDM Figures 201.4 (crest) and 201.5
  (sag) at the branch's design speed (the S < L form, which asks for more than the S > L form on short curves);
- grade: at most MAX_GRADE_PCT (Table 204.3: freeways 6% in mountainous terrain, the loosest freeway row; ramps 8%);
- clearance: at every centreline crossing with another way, the deck-to-deck separation stays at least 6.4 m (the
  README's crossing rule) or the model's own, if smaller; and over the other way's crossing span plus
  SPAN_MARGIN_M either side, at least 6.2 m (the README's full-width rule) or the model's own there, if smaller.
  Ways that join at the same height (within SAME_LEVEL_M) are connections, not structures.
- surface streets: the lane graph has only the freeway network, but the model's street decks
  (/World/Streets/Tile_*/Deck in layers/roads.usda, which "keep their true overpass heights") pass under and over
  it. Wherever a fitted node lies above or below a street deck, the same separation rule holds (at least 6.4 m, or
  the model's own there, if smaller); where a street deck is at the node's own height (within SAME_LEVEL_M, e.g. a
  ramp starting on its street), the node stays within LEDGE_M of the model;
- no new trench: no node goes below the model's grade level (GRADE_M, the height of at-grade freeway lanes; the
  README: "Terrain is flat") unless the model already has it lower there. The README's ground has cut-outs only
  where the freeway is depressed, so a lower road would need a new one.
After the fit, each curve is checked against Index 204.4's minimum length (10V ft for changes of 2% or more, 200 ft
for 0.5-2%), which the K bound doesn't by itself guarantee. A second, strict fit uses one curvature bound that does
guarantee those lengths (strict_k_per_m: K = 121.9 m per 1% at both design speeds); it is sufficient, not necessary,
so the standard fits for certain when the strict fit does, and for certain not when the first fit doesn't.

What this can't check: the model's build scripts (build_all.py, tools/roadway.py, the check_*.py checks) aren't on
this machine, so deck widths, side-by-side decks that aren't refitted, barriers, piers and obstacles are not checked.
SPAN_MARGIN_M stands in for a shoulder's width; it is this script's choice, not the model's. Streets are tested
under the fitted lane's centreline only.

Sensitivity (labelled as such, not the plan's rule): the same fit at slower design speeds from Table 201.1 and at the
stricter freeway grade rows (3% level, 4% rolling terrain).

usage: python -I experiments/physics_v01_fit.py   (needs scipy; writes documentation/evidence/physics-v01/standard-fit.json)
"""
from __future__ import annotations

import json
import re
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import physics_v01_profile as PR                        # noqa: E402

FT = PR.FT
STOPPING_SIGHT_FT = {25: 150, 30: 200, 35: 250, 40: 300, 45: 360, 50: 430, 55: 500, 60: 580, 65: 660}  # Table 201.1
DS = 1.
CLEARANCE_CROSSING_M = 6.4                     # README: centreline crossings
CLEARANCE_FULL_WIDTH_M = 6.2                   # README: full-width deck clearance
SAME_LEVEL_M = 1.
SPAN_MARGIN_M = 3.
MAX_GRADE_PCT = dict(mainline=6., ramp=8.)
DESIGN_SPEED_MPH = dict(PR.DESIGN_SPEED_MPH)   # 65 mainline, 45 ramp (the plan's choice)
REACHES_M = (300., 400., 600., 800., 1000., 1500.)
HOLD = 2                                       # nodes held at each outer end (height and grade)
MOVED_M = .05                                  # a node counts as moved beyond this
GRADE_M = .15                                  # at-grade freeway lanes in the lane graph
LEDGE_M = .15                                  # README: side-by-side ledges of 0.15 m or more are levelled
GRID_M = 20.
ROADS_USDA = ROOT / 'highway_usd/la_10_110/layers/roads.usda'
LANEGRAPH = PR.LANEGRAPH
CORRIDORS = PR.CORRIDORS
MANIFESTS = dict(southbound='la-110-sb-adams-onramp', northbound='la-110-nb-pasadena-onramp')
OUT = ROOT / 'documentation/evidence/physics-v01/standard-fit.json'


class NoFit(Exception):
    pass


class Undecided(Exception):
    """The solver stopped without deciding whether a profile exists."""


def k_per_m(kind, mph):
    """Largest grade change per metre (as a fraction) that a curve of the stopping-sight K allows."""
    s = STOPPING_SIGHT_FT[mph]
    k_ft = s * s / 1329. if kind == 'crest' else s * s / (400. + 3.5 * s)
    return 1. / (100. * k_ft * FT)


def lanes():
    return {lane['id']: lane for lane in json.loads(LANEGRAPH.read_text(encoding='utf-8'))['lanes']}


def _usd_meshes(section, name):
    """(points, polygons) of every `def Mesh "<name>"` in a USDA text section."""
    out = []
    for block in re.finditer(r'def Mesh "' + re.escape(name) + r'"\s*\(.*?\)\s*\{(.*?)\n\s*\}', section, re.S):
        body = block.group(1)
        counts = [int(x) for x in re.search(r'faceVertexCounts = \[([^\]]*)\]', body).group(1).split(',')]
        index = [int(x) for x in re.search(r'faceVertexIndices = \[([^\]]*)\]', body).group(1).split(',')]
        points = np.array(re.findall(r'\(([-\d.e+]+), ([-\d.e+]+), ([-\d.e+]+)\)',
                                     re.search(r'point3f\[\] points = \[([^\]]*)\]', body).group(1)), float)
        polygons, k = [], 0
        for c in counts:
            polygons.append(index[k:k + c])
            k += c
        out.append((points, polygons))
    return out


def _section(text, header):
    start = text.index(header)
    indent = start - (text.rfind('\n', 0, start) + 1)
    end = re.compile('\n' + ' ' * indent + r'(def|over|class) ').search(text, start + 1)
    return text[start:end.start() if end else len(text)]


class Decks:
    """Triangles of mesh decks with a grid index, to read the deck heights under a point."""

    def __init__(self, meshes):
        tris = []
        for points, polygons in meshes:
            for poly in polygons:
                for k in range(1, len(poly) - 1):
                    tris.append(points[[poly[0], poly[k], poly[k + 1]]])
        self.tris = np.asarray(tris)
        lo, hi = self.tris[:, :, :2].min(1), self.tris[:, :, :2].max(1)
        self.grid = {}
        for t, (a, b) in enumerate(zip(np.floor(lo / GRID_M).astype(int), np.floor(hi / GRID_M).astype(int))):
            for i in range(a[0], b[0] + 1):
                for j in range(a[1], b[1] + 1):
                    self.grid.setdefault((i, j), []).append(t)

    def heights(self, x, y):
        """Heights of every deck triangle containing (x, y), lowest first."""
        cell = self.grid.get((int(np.floor(x / GRID_M)), int(np.floor(y / GRID_M))), [])
        if not cell:
            return []
        t = self.tris[cell]
        a, b, c = t[:, 0], t[:, 1], t[:, 2]
        v0, v1 = b[:, :2] - a[:, :2], c[:, :2] - a[:, :2]
        v2 = np.array([x, y]) - a[:, :2]
        den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
        ok = np.abs(den) > 1e-12
        with np.errstate(divide='ignore', invalid='ignore'):
            u = (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / den
            w = (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / den
            inside = ok & (u >= -1e-9) & (w >= -1e-9) & (u + w <= 1 + 1e-9)
        z = a[inside, 2] + u[inside] * (b[inside, 2] - a[inside, 2]) + w[inside] * (c[inside, 2] - a[inside, 2])
        return sorted(set(np.round(z, 3).tolist()))


@lru_cache(maxsize=None)
def usd_text():
    return ROADS_USDA.read_text(encoding='utf-8')


@lru_cache(maxsize=None)
def streets():
    return Decks(_usd_meshes(_section(usd_text(), 'def Xform "Streets"'), 'Deck'))


def freeway_deck(way):
    """One freeway way's deck (used to check that the lane graph and the USD share a frame)."""
    text = usd_text()
    match = re.search(r'def Xform "[^"]*_' + str(way) + r'"', text)
    return Decks(_usd_meshes(_section(text, match.group(0)), 'Deck'))


def _length(points):
    p = np.asarray(points, float)
    return float(np.hypot(*(p[1:, :2] - p[:-1, :2]).T).sum())


def _pick(options, graph, ways, index):
    """The next lane along a chain: one in the corridor's listed ways first, then a motorway lane of the same
    index, then the first listed."""
    for test in (lambda l: l['way'] in ways, lambda l: l['type'] == 'motorway' and l['index'] == index):
        hits = [o for o in options if test(graph[o])]
        if hits:
            return hits[0]
    return options[0] if options else None


def branches(graph, corridor, reach):
    """Lane id lists of the ramp, the mainline before J and the trunk after J (trunk starts at J)."""
    manifest = json.loads((CORRIDORS / MANIFESTS[corridor] / 'corridor-manifest.json').read_text(encoding='utf-8'))
    ways = manifest['lane_graph_ways']
    ramp = list(ways['ramp_lanes'])
    merge = graph[ramp[-1]]['succ']
    merge = [m for m in merge if graph[m]['way'] == ways['merge_way']]
    if len(merge) != 1:
        raise ValueError(f'{corridor}: the ramp does not lead into exactly one merge-way lane: {merge}')
    merge = merge[0]
    index = graph[merge]['index']
    mainline = [p for p in graph[merge]['pred'] if p not in ramp]
    if len(mainline) != 1:
        raise ValueError(f'{corridor}: expected one mainline lane before the merge, got {mainline}')
    up, length = [mainline[0]], _length(graph[mainline[0]]['pts'])
    while length < reach:
        nxt = _pick(graph[up[0]]['pred'], graph, set(ways['upstream']), index)
        if nxt is None:
            break
        up.insert(0, nxt)
        length += _length(graph[nxt]['pts'])
    trunk, length = [merge], _length(graph[merge]['pts'])
    while length < reach:
        nxt = _pick(graph[trunk[-1]]['succ'], graph, set(ways['downstream']), index)
        if nxt is None:
            break
        trunk.append(nxt)
        length += _length(graph[nxt]['pts'])
    return dict(ramp=ramp, mainline=up, trunk=trunk, merge_lane=merge)


def polyline(graph, ids):
    points = []
    for lane_id in ids:
        p = [tuple(map(float, q)) for q in graph[lane_id]['pts']]
        points += p if not points else p[1:]
    p = np.asarray(points)
    keep = np.concatenate([[True], np.hypot(*(p[1:, :2] - p[:-1, :2]).T) > 1e-6])
    p = p[keep]
    s = np.concatenate([[0.], np.cumsum(np.hypot(*(p[1:, :2] - p[:-1, :2]).T))])
    return p, s


def crossings(graph, p, s, own_ways):
    """Centreline crossings of the polyline (p, s) with every lane of another way: (s, lane, way, z_self, z_other)."""
    a, b = p[:-1, :2], p[1:, :2]
    lo, hi = np.minimum(a, b).min(0) - 1., np.maximum(a, b).max(0) + 1.
    out = []
    for lane_id, lane in graph.items():
        if lane['way'] in own_ways:
            continue
        q = np.asarray(lane['pts'], float)
        if (q[:, :2].max(0) < lo).any() or (q[:, :2].min(0) > hi).any():
            continue
        c, d = q[:-1, :2], q[1:, :2]
        r = (b - a)[:, None, :]
        e = (d - c)[None, :, :]
        w = c[None, :, :] - a[:, None, :]
        den = r[..., 0] * e[..., 1] - r[..., 1] * e[..., 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[..., 0] * e[..., 1] - w[..., 1] * e[..., 0]) / den
            u = (w[..., 0] * r[..., 1] - w[..., 1] * r[..., 0]) / den
        hit = (np.abs(den) > 1e-12) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
        for i, j in zip(*np.nonzero(hit)):
            zs = p[i, 2] + t[i, j] * (p[i + 1, 2] - p[i, 2])
            zo = q[j, 2] + u[i, j] * (q[j + 1, 2] - q[j, 2])
            out.append(dict(s=float(s[i] + t[i, j] * (s[i + 1] - s[i])), lane=lane_id, way=lane['way'],
                            road=lane['road'], z_self=float(zs), z_other=float(zo)))
    return sorted(out, key=lambda x: x['s'])


def connections(graph, ids, s_starts, own_lanes):
    """Lanes outside the fitted chains that join a fitted lane's start or end: (s, lane, at)."""
    out = []
    for lane_id, s0 in zip(ids, s_starts):
        lane = graph[lane_id]
        for other in lane['pred']:
            if other not in own_lanes:
                out.append(dict(s=float(s0), lane=other, road=graph[other]['road'], joins='start of ' + lane_id))
        for other in lane['succ']:
            if other not in own_lanes:
                out.append(dict(s=float(s0 + _length(lane['pts'])), lane=other, road=graph[other]['road'],
                                joins='end of ' + lane_id))
    return out


class Profile:
    """The three branches resampled on one node list. Node 0..: mainline (towards J), ramp (towards J), trunk (J
    first). Each node has (branch, s from J, z model)."""

    def __init__(self, graph, corridor, reach, with_streets=True):
        self.corridor, self.reach = corridor, reach
        chains = branches(graph, corridor, reach)
        self.chains = chains
        self.nodes = []                       # (branch, s_from_J, z0)
        self.xy = []
        self.index = {}
        own_ways = {graph[i]['way'] for key in ('ramp', 'mainline', 'trunk') for i in chains[key]}
        own_lanes = {i for key in ('ramp', 'mainline', 'trunk') for i in chains[key]}
        self.crossings, self.connections, self.spans = [], [], {}
        for branch in ('mainline', 'ramp', 'trunk'):
            p, s = polyline(graph, chains[branch])
            total = s[-1]
            if branch == 'trunk':
                start, end = 0., min(reach, total)
                origin = 0.
            else:
                start, end = max(0., total - reach), total
                origin = total
            n = max(2, int(np.ceil((end - start) / DS)))
            ss = np.linspace(start, end, n + 1)
            if branch != 'trunk':
                ss = ss[:-1]                  # J belongs to the trunk
            z = np.interp(ss, s, p[:, 2])
            xs, ys = np.interp(ss, s, p[:, 0]), np.interp(ss, s, p[:, 1])
            ids = []
            for value, height, x, y in zip(ss, z, xs, ys):
                ids.append(len(self.nodes))
                self.nodes.append((branch, float(value - origin), float(height)))
                self.xy.append((float(x), float(y)))
            self.index[branch] = ids
            lane_starts, run = [], 0.
            for lane_id in chains[branch]:
                lane_starts.append(run - origin)
                run += _length(graph[lane_id]['pts'])
            cross = [dict(c, s=c['s'] - origin, branch=branch) for c in crossings(graph, p, s, own_ways)
                     if start - 1e-6 <= c['s'] <= end + 1e-6]
            self.crossings += cross
            self.connections += [dict(c, branch=branch) for c in connections(graph, chains[branch], lane_starts, own_lanes)
                                 if start - origin - 1e-6 <= c['s'] <= end - origin + 1e-6]
        self.z0 = np.array([n[2] for n in self.nodes])
        self.s = np.array([n[1] for n in self.nodes])
        decks = streets() if with_streets else None
        self.street = [decks.heights(x, y) if decks else [] for x, y in self.xy]

    def path(self, branch):
        """Node ids along a driving path: mainline or ramp, then the trunk."""
        return self.index[branch] + self.index['trunk']


def _triples(profile, branch):
    ids = profile.path(branch)
    for a, b, c in zip(ids, ids[1:], ids[2:]):
        yield a, b, c


def strict_k_per_m(mph):
    """One curvature bound that guarantees Index 204.4's minimum lengths for every curve as well as the stopping
    sight K: K at least 10V ft per 2% (changes of 2% or more), 200 ft per 0.5% (changes of 0.5-2%) and the sight K.
    It is sufficient, not necessary: a profile that fails it may still meet Index 204.4 with curves of varying K."""
    k_m = max(PR.min_curve_ft(2., mph) * FT / 2., 200. * FT / .5,
              1. / (100. * k_per_m('crest', mph)), 1. / (100. * k_per_m('sag', mph)))
    return 1. / (100. * k_m)


def fit(profile, mph=None, max_grade=None, trench=False, strict=False, hold_ramp_grade=True):
    """The least-movement profile meeting the standard, or NoFit. Returns z and the binding constraints. Streets
    count when the profile was built with them; trench=True lets a node go below the model's grade level;
    hold_ramp_grade=False holds only the height where the ramp starts (the lane graph has no lane before it)."""
    from scipy.optimize import linprog
    from scipy.sparse import coo_matrix
    mph = dict(DESIGN_SPEED_MPH, **(mph or {}))
    max_grade = dict(MAX_GRADE_PCT, **(max_grade or {}))
    n = len(profile.nodes)
    s, z0 = profile.s, profile.z0
    rows, cols, vals, rhs, labels = [], [], [], [], []

    def add(coefs, bound, label):
        r = len(rhs)
        for col, v in coefs:
            rows.append(r), cols.append(col), vals.append(v)
        rhs.append(bound)
        labels.append(label)

    branch_of = [nd[0] for nd in profile.nodes]
    road = lambda i: 'ramp' if branch_of[i] == 'ramp' else 'mainline'
    seen = set()
    for branch in ('mainline', 'ramp'):
        for a, b, c in _triples(profile, branch):
            if (a, b, c) in seen:
                continue
            seen.add((a, b, c))
            h1, h2 = abs(s[b] - s[a]), abs(s[c] - s[b])
            # second derivative of z (fraction per metre) by the three-point form
            ca, cb, cc = 2. / (h1 * (h1 + h2)), -2. / (h1 * h2), 2. / (h2 * (h1 + h2))
            speed = mph[road(b)] if road(a) == road(c) else min(mph['ramp'], mph['mainline'])
            sag, crest = ((strict_k_per_m(speed), strict_k_per_m(speed)) if strict else
                          (k_per_m('sag', speed), k_per_m('crest', speed)))
            add([(a, ca), (b, cb), (c, cc)], sag, ('sag', b))
            add([(a, -ca), (b, -cb), (c, -cc)], crest, ('crest', b))
        ids = profile.path(branch)
        for a, b in zip(ids, ids[1:]):
            h = abs(s[b] - s[a])
            g = max_grade[road(a) if road(a) == road(b) else 'ramp'] / 100.
            add([(b, 1. / h), (a, -1. / h)], g, ('grade', a))
            add([(b, -1. / h), (a, 1. / h)], g, ('grade', a))
    # clearance
    for c in profile.crossings:
        ids = profile.path(c['branch'])
        sep0 = c['z_self'] - c['z_other']
        if abs(sep0) < SAME_LEVEL_M:
            continue
        xs = s[ids]
        k = int(np.clip(np.searchsorted(xs, c['s']) - 1, 0, len(ids) - 2))
        t = (c['s'] - xs[k]) / (xs[k + 1] - xs[k])
        need = min(CLEARANCE_CROSSING_M, abs(sep0)) - 1e-3
        sign = 1. if sep0 > 0 else -1.             # above the other road: z >= zo + need
        add([(ids[k], -sign * (1 - t)), (ids[k + 1], -sign * t)], -sign * c['z_other'] - need, ('crossing', c['lane']))
    by_way = {}
    for c in profile.crossings:
        if abs(c['z_self'] - c['z_other']) >= SAME_LEVEL_M:
            by_way.setdefault((c['branch'], c['way']), []).append(c)
    for (branch, way), items in by_way.items():
        ids = profile.path(branch)
        lo = min(c['s'] for c in items) - SPAN_MARGIN_M
        hi = max(c['s'] for c in items) + SPAN_MARGIN_M
        zo = float(np.mean([c['z_other'] for c in items]))
        sign = 1. if items[0]['z_self'] > items[0]['z_other'] else -1.
        for i in ids:
            if lo <= s[i] <= hi:
                need = min(CLEARANCE_FULL_WIDTH_M, sign * (z0[i] - zo)) - 1e-3
                add([(i, -sign)], -sign * zo - need, ('span', way))
    # surface streets under or over a node
    for i, heights in enumerate(profile.street):
        for zs in heights:
            sep0 = z0[i] - zs
            if abs(sep0) < SAME_LEVEL_M:
                add([(i, 1.)], z0[i] + LEDGE_M, ('street level', i))
                add([(i, -1.)], -(z0[i] - LEDGE_M), ('street level', i))
                continue
            need = min(CLEARANCE_CROSSING_M, abs(sep0)) - 1e-3
            sign = 1. if sep0 > 0 else -1.
            add([(i, -sign)], -sign * zs - need, ('street', round(zs, 2)))
    # objective: sum |z - z0| through u >= +-(z - z0)
    for i in range(n):
        add([(i, 1.), (n + i, -1.)], z0[i], ('abs', i))
        add([(i, -1.), (n + i, -1.)], -z0[i], ('abs', i))
    a_ub = coo_matrix((vals, (rows, cols)), shape=(len(rhs), 2 * n)).tocsr()
    floor = [None if trench else min(z0[i], GRADE_M) - 1e-3 for i in range(n)]
    bounds = [(floor[i], None) for i in range(n)] + [(0, None)] * n
    for branch in ('mainline', 'ramp'):
        for i in profile.index[branch][:HOLD if branch == 'mainline' or hold_ramp_grade else 1]:
            bounds[i] = (z0[i], z0[i])
    for i in profile.index['trunk'][-HOLD:]:
        bounds[i] = (z0[i], z0[i])
    cost = np.concatenate([np.zeros(n), np.ones(n)])
    messages = []
    for method in ('highs', 'highs-ds', 'highs-ipm'):     # HiGHS can stop undecided; the other methods may decide
        res = linprog(cost, A_ub=a_ub, b_ub=np.asarray(rhs), bounds=bounds, method=method)
        if res.status == 2:
            raise NoFit('infeasible')
        if res.status == 0:
            break
        messages.append(f'{method}: {res.message}')
    else:
        raise Undecided('; '.join(messages))
    z = res.x[:n]
    slack = np.asarray(rhs) - a_ub @ res.x
    binding = sorted({labels[i][0] + ':' + str(labels[i][1]) for i in np.nonzero(slack < 1e-6)[0]
                      if labels[i][0] in ('crossing', 'span', 'street')})
    if not trench and np.any(z < np.array(floor) + 1e-6):
        binding.append('grade level (no new trench)')
    return z, binding


def curves(s, z, mph):
    """Each curve of a fitted path (runs of same-sign grade change), its change, length and Index 204.4's minimum.
    For fitted profiles only: the model's lane polylines change grade only at their vertices (about 4.5 m apart), so
    on them every vertex would read as its own short curve; physics_v01_profile's window K measures the model."""
    g = np.diff(z) / np.diff(s) * 100.
    mid = (s[1:] + s[:-1]) / 2.
    dg = np.diff(g)
    sign = np.where(dg > 1e-4, 1, np.where(dg < -1e-4, -1, 0))
    out, i = [], 0
    while i < len(sign):
        if sign[i] == 0:
            i += 1
            continue
        j = i
        while j + 1 < len(sign) and sign[j + 1] == sign[i]:
            j += 1
        a = abs(g[j + 1] - g[i])
        length = float(mid[j + 1] - mid[i])
        need = PR.min_curve_ft(a, mph) * FT
        if a > .5:
            out.append(dict(kind='sag' if sign[i] > 0 else 'crest', from_m=round(float(mid[i]), 1),
                            to_m=round(float(mid[j + 1]), 1), grade_from_pct=round(float(g[i]), 2),
                            grade_to_pct=round(float(g[j + 1]), 2), change_pct=round(float(a), 2),
                            length_m=round(length, 1), index_204_4_min_m=round(need, 1), meets=bool(length >= need - .5)))
        i = j + 1
    return out


def street_runs(profile, ids, z):
    """Runs of consecutive nodes along a path with a street deck above or below (not at the same level)."""
    out, current = [], None
    for i in ids:
        levels = [zs for zs in profile.street[i] if abs(profile.z0[i] - zs) >= SAME_LEVEL_M]
        if not levels:
            current = None
            continue
        zs = levels[0] if abs(profile.z0[i] - levels[0]) <= abs(profile.z0[i] - levels[-1]) else levels[-1]
        if current is None:
            current = dict(from_m=float(profile.s[i]), to_m=float(profile.s[i]), street_z_m=zs,
                           model_separation_m=profile.z0[i] - zs, fitted_separation_m=z[i] - zs)
            out.append(current)
        current['to_m'] = float(profile.s[i])
        for key, value in (('model_separation_m', profile.z0[i] - zs), ('fitted_separation_m', z[i] - zs)):
            if abs(value) < abs(current[key]):
                current[key] = value
    return [{k: round(v, 2) if isinstance(v, float) else v for k, v in r.items()} for r in out]


def report(profile, z, binding, mph):
    out = dict(reach_m=profile.reach, binding_clearances=binding, paths={})
    dz = z - profile.z0
    moved = np.abs(dz) > MOVED_M
    for branch in ('mainline', 'ramp'):
        ids = profile.path(branch)
        speed = mph.get('ramp' if branch == 'ramp' else 'mainline')
        s, zz, z0 = profile.s[ids], z[ids], profile.z0[ids]
        m = moved[ids]
        out['paths'][branch + ' then trunk'] = dict(
            from_m=round(float(s[0]), 1), to_m=round(float(s[-1]), 1),
            largest_raise_m=round(float((zz - z0).max()), 2), largest_lowering_m=round(float((zz - z0).min()), 2),
            moved_from_m=round(float(s[m].min()), 1) if m.any() else None,
            moved_to_m=round(float(s[m].max()), 1) if m.any() else None,
            grade_pct=[round(float(x), 2) for x in (np.diff(zz) / np.diff(s) * 100.)[[0, -1]]],
            grade_range_pct=[round(float((np.diff(zz) / np.diff(s)).min() * 100.), 2),
                             round(float((np.diff(zz) / np.diff(s)).max() * 100.), 2)],
            lowest_m=dict(model=round(float(z0.min()), 2), fitted=round(float(zz.min()), 2)),
            highest_m=dict(model=round(float(z0.max()), 2), fitted=round(float(zz.max()), 2)),
            street_crossings=street_runs(profile, ids, z),
            curves=curves(s, zz, speed))
    out['crossings'] = [dict(s=round(c['s'], 1), branch=c['branch'], road=c['road'], lane=c['lane'],
                             model_separation_m=round(c['z_self'] - c['z_other'], 2),
                             fitted_separation_m=round(float(np.interp(c['s'], profile.s[profile.path(c['branch'])],
                                                                       z[profile.path(c['branch'])])) - c['z_other'], 2))
                        for c in profile.crossings if abs(c['z_self'] - c['z_other']) >= SAME_LEVEL_M]
    joins = []
    for c in profile.connections:
        ids = profile.path(c['branch'])
        shift = float(np.interp(c['s'], profile.s[ids], dz[ids]))
        if abs(shift) > MOVED_M:
            joins.append(dict(s=round(c['s'], 1), lane=c['lane'], road=c['road'], joins=c['joins'], moves_m=round(shift, 2)))
    out['connecting_lanes_that_would_move'] = joins
    return out


def corridor_result(graph, corridor):
    tried, found = [], None
    for reach in REACHES_M:
        profile = Profile(graph, corridor, reach)
        try:
            z, binding = fit(profile)
        except NoFit:
            tried.append(dict(reach_m=reach, fits=False))
            continue
        except Undecided as error:
            tried.append(dict(reach_m=reach, fits=None, undecided=str(error)))
            continue
        tried.append(dict(reach_m=reach, fits=True))
        found = report(profile, z, binding, DESIGN_SPEED_MPH)
        break
    strict_tried, strict_found = [], None
    for reach in REACHES_M:
        profile = Profile(graph, corridor, reach)
        try:
            z, binding = fit(profile, strict=True)
        except NoFit:
            strict_tried.append(dict(reach_m=reach, fits=False))
            continue
        except Undecided as error:
            strict_tried.append(dict(reach_m=reach, fits=None, undecided=str(error)))
            continue
        strict_tried.append(dict(reach_m=reach, fits=True))
        strict_found = report(profile, z, binding, DESIGN_SPEED_MPH)
        break
    out = dict(chains=Profile(graph, corridor, REACHES_M[0]).chains, tried=tried, fit=found,
               strict=dict(note=strict_k_per_m.__doc__.split('.')[0], tried=strict_tried, fit=strict_found))
    largest = Profile(graph, corridor, REACHES_M[-1])
    lane_only = Profile(graph, corridor, REACHES_M[-1], with_streets=False)
    sens = {}
    for name, profile, mph, grade, trench, hold in (
            ('lane graph only (no streets, trenches allowed)', lane_only, None, None, True, True),
            ('trenches allowed', largest, None, None, True, True),
            ('ramp start: height held, grade free', largest, None, None, False, False),
            ('ramp 40 mph', largest, dict(ramp=40), None, False, True), ('ramp 35 mph', largest, dict(ramp=35), None, False, True),
            ('ramp 30 mph', largest, dict(ramp=30), None, False, True), ('ramp 25 mph', largest, dict(ramp=25), None, False, True),
            ('mainline 55 mph, ramp 35 mph', largest, dict(mainline=55, ramp=35), None, False, True),
            ('mainline 45 mph, ramp 25 mph', largest, dict(mainline=45, ramp=25), None, False, True),
            ('freeway grade 4% (rolling)', largest, None, dict(mainline=4.), False, True),
            ('freeway grade 3% (level)', largest, None, dict(mainline=3.), False, True)):
        try:
            z, binding = fit(profile, mph, grade, trench=trench, hold_ramp_grade=hold)
            r = report(profile, z, binding, dict(DESIGN_SPEED_MPH, **(mph or {})))
            sens[name] = dict(fits=True, reach_m=profile.reach, binding=binding,
                              moves={k: dict(lowering_m=v['largest_lowering_m'], raise_m=v['largest_raise_m'],
                                             moved_m=[v['moved_from_m'], v['moved_to_m']], lowest_m=v['lowest_m'],
                                             short_curves=sum(not c['meets'] for c in v['curves']))
                                     for k, v in r['paths'].items()})
        except NoFit:
            sens[name] = dict(fits=False, reach_m=profile.reach)
        except Undecided as error:
            sens[name] = dict(fits=None, reach_m=profile.reach, undecided=str(error))
    out['sensitivity'] = sens
    return out


def main():
    graph = lanes()
    result = dict(schema='physics_v01_standard_fit_v01', source=PR.HDM, simulated=False, charged=False,
                  model_changed=False,
                  rule=dict(design_speed_mph=DESIGN_SPEED_MPH, max_grade_pct=MAX_GRADE_PCT,
                            crest_k_m_per_pct={k: round(1. / (100. * k_per_m('crest', v)), 1) for k, v in DESIGN_SPEED_MPH.items()},
                            sag_k_m_per_pct={k: round(1. / (100. * k_per_m('sag', v)), 1) for k, v in DESIGN_SPEED_MPH.items()},
                            clearance_m=dict(crossing=CLEARANCE_CROSSING_M, full_width=CLEARANCE_FULL_WIDTH_M,
                                             span_margin=SPAN_MARGIN_M, note='or the model\'s own, if smaller'),
                            held_nodes_at_each_outer_end=HOLD, sample_m=DS, reaches_m=list(REACHES_M),
                            street_rule='street decks from layers/roads.usda under the fitted centreline',
                            grade_level_m=GRADE_M, ledge_m=LEDGE_M),
                  not_checked='deck widths, side-by-side decks that are not refitted, barriers, piers and obstacles '
                              '(the model\'s build and check scripts are not on this machine)',
                  corridors={c: corridor_result(graph, c) for c in ('southbound', 'northbound')})
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    summary = {c: dict(tried=r['tried'], strict_tried=r['strict']['tried'],
                       sensitivity={k: v['fits'] for k, v in r['sensitivity'].items()},
                       fit=None if r['fit'] is None else {k: {x: v[x] for x in ('largest_raise_m', 'largest_lowering_m',
                                                                                 'moved_from_m', 'moved_to_m', 'grade_range_pct')}
                                                          for k, v in r['fit']['paths'].items()})
               for c, r in result['corridors'].items()}
    print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    main()
