"""Where the live 3D view draws a SUMO car along its lane, so that a lane change does not make it hop.

Why. SUMO keeps one position along a way for all of its lanes (metres from the way's start; every lane of a way has
the way's length), and draws a car at that position on its own lane's line in proportion: position x the length of
the lane's line / the lane's length. On a bend the outer lane's line is longer than the inner one's, and the
difference builds up only where the way bends, so one position lands at different cross-sections on two lanes of the
same way. SUMO moves a changing car onto the other lane half-way through the change, with its position kept, so the
drawn car jumps along the road by that difference: up to 4.5 m backwards or forwards on the return loops that close
the model (w9000000001, w9000000007, w9000000012, w9000000004) and 3 to 4 m on two curved connectors of the 10/110
interchange (w148356684, w148356685). Measured on release v8 (600 cars, 50%, seed 1, 5 minutes, December 29, 2026):
675 backward and 615 forward jumps over 0.5 m, every one over 1.5 m a lane change on one of those ways.

What it does. On a way with more than one lane the middle lane is the reference: a car at position p is drawn on its
own lane's line at the cross-section of the reference lane's point for p (the nearest point of its lane's line to
that point) in place of SUMO's proportional point. Every lane of a way is then drawn side by side at one position,
as SUMO's model has them (it puts two cars at one position beside each other), and a lane change no longer moves a
car along the road. The shift fades in over the first and out over the last RAMP_M of every lane, so a car is drawn
exactly where SUMO draws it where it moves on to the next lane or junction lane.

Only the drawing changes: x and y of the frame rows. SUMO's state, the map, the driving and every sweep number are
untouched; the heading stays SUMO's. A car on a single-lane way, or on a lane whose shift is under LEAST_M
everywhere, is drawn where SUMO draws it.

Not covered: a car that crosses from one junction lane to a lane of another connection (SUMO's lanes of two ways),
and the short stall on very short junction lanes whose length is far above the length of their line (SUMO draws
the car at a third of its speed there for one step or two; at most 1.45 m in the same run). Neither moves a car
backwards.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

STEP_M = 2.         # spacing of the shift table along each lane
RAMP_M = 20.        # the shift fades in over the first and out over the last metres of a lane
LEAST_M = .05       # lanes whose shift never reaches this are left as SUMO draws them
WINDOW_M = 60.      # how far along its own line a lane's cross-section point is looked for (the largest shift is 9 m)
DENSE_M = .5        # spacing of the points of a lane's line for that search
SMOOTH_M = 20.      # the shift is a running mean over this many metres of lane (kinks in a lane's line)
_CACHE = {}


def _arcs(shape):
    """Points (n, 3) and the length along the line at each, in 3D as SUMO measures a lane's line."""
    p = np.asarray(shape, float)
    if p.shape[1] == 2:
        p = np.hstack([p, np.zeros((len(p), 1))])
    d = np.linalg.norm(np.diff(p, axis=0), axis=1)
    return p, np.concatenate([[0.], np.cumsum(d)])


def _at(points, arcs, a):
    """Points of the line at lengths `a` along it (clipped to the line)."""
    a = np.clip(np.asarray(a, float), 0., arcs[-1])
    i = np.clip(np.searchsorted(arcs, a, side='right') - 1, 0, len(arcs) - 2)
    span = np.maximum(arcs[i + 1] - arcs[i], 1e-12)
    return points[i] + (points[i + 1] - points[i]) * ((a - arcs[i]) / span)[:, None]


def _parse_shape(text):
    return [tuple(float(v) for v in xyz.split(',')) for xyz in text.split()]


def read_lanes(network):
    """{way: [(lane id, length, shape), ...] in lane-index order} for every way of a SUMO network file, junction ways
    included."""
    ways = {}
    for edge in ET.parse(str(network)).getroot().iter('edge'):
        lanes = []
        for lane in edge.iter('lane'):
            lanes.append((int(lane.get('index')), lane.get('id'), float(lane.get('length')), _parse_shape(lane.get('shape'))))
        if lanes:
            ways[edge.get('id')] = [(lid, length, shape) for _i, lid, length, shape in sorted(lanes)]
    return ways


def lane_shift(shape, length, ref_shape, ref_length, step_m=STEP_M, ramp_m=RAMP_M, window_m=WINDOW_M,
               dense_m=DENSE_M, smooth_m=SMOOTH_M):
    """(positions, shifts): the x/y shift (n, 2) from where SUMO draws a car at each position of one lane to its
    lane's point at the reference lane's cross-section, faded over the ends. The drawn point stays on the lane's
    line: the shift is worked out as metres along it."""
    pts, arcs = _arcs(shape)
    rpts, rarcs = _arcs(ref_shape)
    n = max(2, int(np.ceil(length / step_m)) + 1)
    pos = np.linspace(0., length, n)
    # SUMO: MSLane::geometryPositionAtOffset, position x (length of the line / lane length)
    factor = max(arcs[-1], 1e-6) / max(length, 1e-6)
    sumo_arc = pos * factor
    here = _at(pts, arcs, sumo_arc)[:, :2]
    ref = _at(rpts, rarcs, np.minimum(pos, ref_length) * max(rarcs[-1], 1e-6) / max(ref_length, 1e-6))[:, :2]
    # the lane's line as points every dense_m, searched within window_m of SUMO's point for the nearest to `ref`
    m = max(2, int(np.ceil(arcs[-1] / dense_m)) + 1)
    dense_arc = np.linspace(0., arcs[-1], m)
    dense = _at(pts, arcs, dense_arc)[:, :2]
    w = int(np.ceil(window_m / max(dense_arc[1] - dense_arc[0], 1e-6)))
    centre = np.clip(np.searchsorted(dense_arc, sumo_arc), 0, m - 1)
    idx = np.clip(centre[:, None] + np.arange(-w, w + 1)[None, :], 0, m - 1)
    dist = ((dense[idx] - ref[:, None, :]) ** 2).sum(-1)
    best = idx[np.arange(n), dist.argmin(1)]
    # refined on the two dense pieces either side of the nearest dense point; kept as metres along the lane's line
    near = np.empty(n)
    bestd = np.full(n, np.inf)
    for lo in (best - 1, best):
        a = np.clip(lo, 0, m - 2)
        pa, ab = dense[a], dense[a + 1] - dense[a]
        t = np.clip(((ref - pa) * ab).sum(1) / np.maximum((ab ** 2).sum(1), 1e-12), 0., 1.)
        d = ((pa + ab * t[:, None] - ref) ** 2).sum(1)
        take = d < bestd
        near[take] = (dense_arc[a] + (dense_arc[a + 1] - dense_arc[a]) * t)[take]
        bestd[take] = d[take]
    ahead = near - sumo_arc
    # Smoothed: where a lane's line has a kink, the nearest point to a point beside it skips across the kink (0.6 m
    # on w9000000013, a lane 7 m from the reference with a 5 degree kink), while the drift it stands for builds up
    # over hundreds of metres, so a running mean over smooth_m loses nothing
    k = int(round(smooth_m / 2. / max(pos[1] - pos[0], 1e-6)))
    if k >= 1 and n > 2:
        pad = np.concatenate([np.full(k, ahead[0]), ahead, np.full(k, ahead[-1])])
        ahead = np.convolve(pad, np.ones(2 * k + 1) / (2 * k + 1), mode='same')[k:-k]
    fade = np.clip(np.minimum(pos, length - pos) / ramp_m, 0., 1.) if ramp_m > 0 else np.ones(n)
    drawn = _at(pts, arcs, sumo_arc + ahead * fade)[:, :2]
    return pos, drawn - here


class LaneSections:
    """Shift tables for every lane of a network that needs one; `shifts` looks up many cars at once."""

    def __init__(self, network, step_m=STEP_M, ramp_m=RAMP_M, least_m=LEAST_M):
        self.network = str(network)
        self.lanes = {}                       # lane id -> (first row in table, rows, metres per row, length)
        tables = []
        rows = 0
        for _way, lanes in read_lanes(network).items():
            if len(lanes) < 2:
                continue
            ref_id, ref_length, ref_shape = lanes[len(lanes) // 2]
            for lid, length, shape in lanes:
                if lid == ref_id or len(shape) < 2 or len(ref_shape) < 2 or length <= 0.:
                    continue
                pos, shift = lane_shift(shape, length, ref_shape, ref_length, step_m=step_m, ramp_m=ramp_m)
                if np.abs(shift).max() < least_m:
                    continue
                self.lanes[lid] = (rows, len(pos), pos[1] - pos[0], length)
                tables.append(shift)
                rows += len(pos)
        self.table = np.vstack(tables) if tables else np.zeros((0, 2))
        # the same per lane as arrays, by a number per lane, for looking many cars up at once
        self.slot = {lid: i for i, lid in enumerate(self.lanes)}
        first, count, step, length = (np.array(v, float) for v in zip(*self.lanes.values())) if self.lanes \
            else (np.zeros(0),) * 4
        self.first, self.count, self.step, self.length = first.astype(np.int64), count, step, length

    def shifts(self, lane_ids, positions):
        """(n, 2) x/y shifts for cars on `lane_ids` at `positions` (metres along the lane, SUMO's); a lane without a
        table gets none."""
        slot = self.slot
        idx = np.fromiter((slot.get(lid, -1) for lid in lane_ids), np.int64, len(lane_ids))
        out = np.zeros((len(idx), 2))
        hit = idx >= 0
        if not hit.any():
            return out
        i = idx[hit]
        p = np.clip(np.asarray(positions, float)[hit], 0., self.length[i])
        u = p / self.step[i]
        row = np.clip(np.floor(u), 0, self.count[i] - 2)
        t = (u - row)[:, None]
        row = self.first[i] + row.astype(np.int64)
        out[hit] = self.table[row] * (1. - t) + self.table[row + 1] * t
        return out


def sections_for(network):
    """One LaneSections per network file, built on first use (about a second for the LA model)."""
    key = str(Path(network).resolve())
    if key not in _CACHE:
        _CACHE[key] = LaneSections(key)
    return _CACHE[key]


def along_lane_sections(cars, vehicle, network, states=None):
    """Frame rows [id, x, y, ...] of SUMO's cars (ids as SUMO has them), x and y moved to the reference cross-section
    of each car's way; changed in place and returned. `vehicle`: SUMO's vehicle API (libsumo or TraCI). `states`:
    the scene's car states of this step ({id: {'lane_id', 'lane_position', ...}}), if it keeps them, which saves two
    SUMO calls a car (about 5 ms a frame at 2,000 cars); a car missing from them is asked of SUMO."""
    if not cars:
        return cars
    sections = sections_for(network)
    if not sections.lanes:
        return cars
    states = states or {}
    lanes, pos, want = [], [], []
    for k, c in enumerate(cars):
        st = states.get(c[0])
        lane = st['lane_id'] if st is not None else vehicle.getLaneID(c[0])
        if lane in sections.lanes:
            want.append(k)
            lanes.append(lane)
            pos.append(st['lane_position'] if st is not None else vehicle.getLanePosition(c[0]))
    if not want:
        return cars
    xy = np.array([cars[k][1:3] for k in want], float) + sections.shifts(lanes, pos)
    for k, (x, y) in zip(want, np.round(xy, 3).tolist()):
        cars[k][1], cars[k][2] = x, y
    return cars
