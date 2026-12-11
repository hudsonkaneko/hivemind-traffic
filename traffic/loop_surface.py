"""Road heights for PhysX cars on the whole LA loop: the physics server's lookup, kept to the car's own deck.

Why. The live physics server (scripts/live_physics_server.py, BatchSurface) takes the road height under a point from
the two lane centrelines nearest in plan among every lane it was given, with no idea of level. On one ramp corridor
those are the 10 to 26 lanes of one roadway. On the whole model they are 341 lanes of roads that pass over and under
each other, so the answer can be another deck's height or a blend of two decks. That height sets a car's spawn height
and pitch and, on every physics tick, the slope fed to the low-level controller.

Two classes, numpy only (no Isaac Sim, no SUMO), so the loop's physics server and the SUMO-side runner can both
import this file:

- `LevelSurface(stock)` wraps the server's surface. Asked with a height hint for each point (the road height the
  car is known to be on), it gives the stock two-nearest blend among the lanes near the point that lie on the hint's
  level. Asked without hints it gives the stock answer unchanged, which the server's build self-check and its
  stills rely on. A hint that is None or not a number is never read as "no hint": it raises, naming what was asked.
  Where no lane near a point is within 1 m of its hint (a car in the air, a wrong hint) the answer is the nearest
  deck's and the point is counted in `counts['off_level']`, for the caller to refuse or report.
- `WayHeights(lanegraph_path)` gives the height of named lane-graph ways' centrelines at a point: the hint for a car
  that is being placed, taken from the lane graph the server loads. SUMO's own height will not do: the loop
  network's lane heights are up to 2.06 m off the lane graph it was built from (206 of 107,876 one-metre samples
  are over 0.5 m off), and up to 3.56 m off the rounded road's lane graph.

Measured offline on December 10, 2026 (tests/test_loop_surface.py repeats it where the files are on disk):
- The model's 296 circulating lanes sampled every metre (111,027 samples), each answer against the lane's own
  height. Stock lookup: 73 samples on the lane centre, 1,832 at 0.3 m and 3,754 at 1 m to the left of it are over
  0.5 m wrong (up to 14 m). With the hint from the lane's own way: none, on the centre and 0.3 and 1 m to either
  side, for the lane graph as built and for the rounded one (largest error 0.041 m).
- The loop network's 296 circulating lanes and 171 junction lanes between them (SUMO's lanes, up to 4.1 m from
  their own way's centrelines in the lane graph; 111,193 samples), same offsets: none over 0.5 m from the hint
  (largest 0.068 m). Two samples, on w148356702, are over 4 m from their own way and get no hint.
- On the Adams corridor's 26 lanes, hinted with the stock answer, the result is the stock one bit for bit wherever
  the stock's two lanes are within 5 m of the point and 1 m of each other in height (96% of 13,350 samples), and
  within 2.8 mm elsewhere (there the stock blends in a lane more than 5 m away).
- One call for 48 points on the 341 lanes takes 0.12 ms; the stock lookup takes 16 to 19 ms.

Known limit: a lane drops out of the blend at once when it passes 5 m in plan or 1 m in height. By the
inverse-square weights that step is small for a car near a lane centre and grows with its distance from every
centreline (at 1 m from the nearest, a lane 5 m away has a 25th of its weight).

How to run: there is nothing to run here. `python -m pytest tests/test_loop_surface.py -q` checks both classes, on
two stacked lanes always and on the LA model's lane graphs when they and the loop network are on disk.
"""
from __future__ import annotations

import json
import math
from contextlib import contextmanager
from pathlib import Path

import numpy as np

LEVEL_M = 1.       # a lane more than this above or below the chosen one belongs to another deck
NEAR_M = 5.        # with a hint only lanes within this distance of the point in plan are looked at
CELL_M = 10.       # side of the grid cells the lane segments are sorted into
WAY_LIMIT_M = 4.   # WayHeights: no height farther than this from the ways' centrelines (the server's own limit)
BATCH, AROUND_M = 128, 50.     # WayHeights.nearest: points taken at a time, and how far around them it looks first


def _number(value, what):
    """`value` as a finite float, or a ValueError that names what was asked for."""
    if value is None or isinstance(value, (str, bytes, bool)):
        raise ValueError(f'{what}: the height hint is {value!r}, not a number')
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f'{what}: the height hint is {value!r}, not a number') from None
    if not math.isfinite(number):
        raise ValueError(f'{what}: the height hint is {number}, not a height')
    return number


def _numbers(hints, x, y):
    """One finite height hint for each point, or a ValueError naming the first point whose hint is not one."""
    if len(hints) != len(x):
        raise ValueError(f'{len(hints)} height hints for {len(x)} points')
    if isinstance(hints, np.ndarray) and hints.dtype.kind == 'f' and np.isfinite(hints).all():
        return hints.astype(float).reshape(-1)
    return np.array([_number(v, f'point {k} ({x[k]:.1f}, {y[k]:.1f})') for k, v in enumerate(hints)], float)


class LevelSurface:
    """The server's two-nearest-lanes road height, among the lanes near the point and on the hinted level only."""

    def __init__(self, stock):
        """`stock`: the server's BatchSurface (scripts/live_physics_server.py); `stock.lanes` holds, for each lane,
        (segment start points, segment vectors), both n x 3, in the model's frame."""
        self.stock, self.np, self.lanes = stock, np, stock.lanes
        if not self.lanes:
            raise ValueError('The stock surface holds no lane')
        self._a = np.vstack([np.asarray(a, float) for a, _ in self.lanes])
        self._d = np.vstack([np.asarray(d, float) for _, d in self.lanes])
        self._n = np.maximum(self._d[:, 0] ** 2 + self._d[:, 1] ** 2, 1e-12)
        count = np.array([len(a) for a, _ in self.lanes])
        self._lane = np.repeat(np.arange(len(self.lanes)), count)        # each segment's lane
        # a grid over the plan: each cell lists the segments that can be within NEAR_M of a point in it
        ends = self._a[:, :2] + self._d[:, :2]
        low, high = np.minimum(self._a[:, :2], ends) - NEAR_M, np.maximum(self._a[:, :2], ends) + NEAR_M
        self._origin = np.floor(low.min(0) / CELL_M).astype(np.int64)
        c0 = np.floor(low / CELL_M).astype(np.int64) - self._origin
        c1 = np.floor(high / CELL_M).astype(np.int64) - self._origin
        self._shape = c1.max(0) + 1
        cells, segments = [], []
        for di in range(int((c1[:, 0] - c0[:, 0]).max()) + 1):
            for dj in range(int((c1[:, 1] - c0[:, 1]).max()) + 1):
                k = np.flatnonzero((c0[:, 0] + di <= c1[:, 0]) & (c0[:, 1] + dj <= c1[:, 1]))
                cells.append((c0[k, 0] + di) * self._shape[1] + c0[k, 1] + dj)
                segments.append(k)
        cells, segments = np.concatenate(cells), np.concatenate(segments)
        order = np.lexsort((segments, cells))                            # a cell's segments in their own order
        self._cell_segments = segments[order]
        edges = np.searchsorted(cells[order], np.arange(int(self._shape[0] * self._shape[1]) + 1))
        self._cell_start, self._cell_count = edges[:-1], np.diff(edges)
        self._hint, self._what = None, None
        # calls answered with a level hint and with the stock lookup; points answered off their hint's level
        self.counts = dict(level=0, stock=0, off_level=0)

    # --- hints -------------------------------------------------------------------------------------------------
    @property
    def hint(self):
        """The level hint in force for calls that bring none (inside `hinted`), else None."""
        return self._hint

    @contextmanager
    def hinted(self, z, what):
        """Inside the block every lookup that brings no hints of its own is answered on the level of `z`: for code
        that cannot be handed hints, such as the stock server's spawn. `what` says who asks (the car, the lane); a
        `z` of None or not a number raises with it, so a missing hint never becomes a stock lookup, and a lookup
        that fails inside the block is reported with it."""
        number = _number(z, what)
        if self._hint is not None:
            raise RuntimeError(f'{what}: a level hint is already in force ({self._what})')
        self._hint, self._what = number, what
        try:
            yield self
        finally:
            self._hint, self._what = None, None

    # --- lookups -----------------------------------------------------------------------------------------------
    def height(self, x, y, limit=4., hint=None):
        """One point (the stock surface's `height`), with or without a hint."""
        return float(self.heights([x], [y], limit, None if hint is None else [hint])[0])

    def heights(self, xs, ys, limit=4., hints=None):
        """Road height under each point.

        `hints`: for each point the road height its car is on (metres, model frame), or None for the stock answer
        among every lane (unless a `hinted` block is open). With hints:
        - only lanes within NEAR_M of the point in plan are looked at; a point with none raises ValueError;
        - the point's level is the height of the lane with the least (distance in plan + height off the hint) among
          those within LEVEL_M of the hint. Where no lane near is that close to the hint (a car in the air, a wrong
          hint) it is the lane with the least of that sum among all of them, and the point is counted in
          `counts['off_level']`: the answer is then another deck's, and the caller decides what that means;
        - lanes more than LEVEL_M above or below the point's level are left out;
        - the answer is the stock one on what is left: the two nearest lanes, inverse-square weighted;
        - a point farther than `limit` (at most NEAR_M; None for NEAR_M) from every lane on its level raises
          ValueError, as the stock does for a point off the road.
        """
        x, y = np.asarray(xs, float).reshape(-1), np.asarray(ys, float).reshape(-1)
        if len(x) != len(y):
            raise ValueError(f'{len(x)} x values for {len(y)} y values')
        if hints is None and self._hint is not None:
            try:
                return self.heights(x, y, limit, np.full(len(x), self._hint))
            except ValueError as error:                      # say whose lookup it was (the car being placed)
                raise ValueError(f'{self._what}: {error}') from None
        if hints is None:
            self.counts['stock'] += 1
            return self.stock.heights(xs, ys, limit)
        h = _numbers(hints, x, y)
        if limit is not None and limit > NEAR_M:
            raise ValueError(f'With height hints the limit is at most {NEAR_M:g} m, not {limit:g}')
        self.counts['level'] += 1
        if not len(x):
            return np.zeros(0)
        point, pair_dist, pair_z = self._near(x, y)          # in point order, a point's lanes in lane order
        # one row for each point, one column for each lane near it; the lane order is kept because the stock's
        # stable sort settles equal distances by it
        column = np.arange(len(point)) - np.searchsorted(point, np.arange(len(x)))[point]
        width = max(2, int(column.max(initial=0)) + 1)
        dist, z = np.full((len(x), width), np.inf), np.zeros((len(x), width))
        dist[point, column], z[point, column] = pair_dist, pair_z
        rows = np.arange(len(x))
        if not np.isfinite(dist[:, 0]).all():                # columns fill from the left: no lane near at all
            k = int(np.argmin(np.isfinite(dist[:, 0])))
            raise ValueError(f'({float(x[k]):.1f}, {float(y[k]):.1f}) has no model lane within {NEAR_M:g} m in plan '
                             f'(height hint {float(h[k]):.2f} m)')
        off_hint = np.abs(z - h[:, None])
        score = dist + off_hint
        on_level = np.where(off_hint <= LEVEL_M, score, np.inf)
        chosen = np.argmin(on_level, axis=1)                 # a lane on the hint's level comes first
        lost = ~np.isfinite(on_level[rows, chosen])          # none is: the nearest deck in plan and height, counted
        if lost.any():
            chosen = np.where(lost, np.argmin(score, axis=1), chosen)
            self.counts['off_level'] += int(lost.sum())
        level = z[rows, chosen]
        dist = np.where(np.abs(z - level[:, None]) <= LEVEL_M, dist, np.inf)
        order = np.argsort(dist, axis=1, kind='stable')[:, :2]
        d2, z2 = dist[rows[:, None], order], z[rows[:, None], order]
        if limit is not None and (d2[:, 0] > limit).any():
            k = int(np.argmax(d2[:, 0] > limit))
            raise ValueError(f'({float(x[k]):.1f}, {float(y[k]):.1f}) is {float(d2[k, 0]):.2f} m from the model road '
                             f'on its level (height hint {float(h[k]):.2f} m)')
        w = 1. / np.maximum(d2, .01) ** 2
        return (w * z2).sum(axis=1) / w.sum(axis=1)

    def _near(self, x, y):
        """For each (point, lane within NEAR_M of it in plan): the point's index, the distance in plan to the
        lane's centreline and the centreline's height there, by BatchSurface's per-lane arithmetic."""
        ij = np.floor(np.stack([x, y], 1) / CELL_M).astype(np.int64) - self._origin
        inside = (ij >= 0).all(1) & (ij < self._shape).all(1)
        cell = np.where(inside, ij[:, 0] * self._shape[1] + ij[:, 1], 0)
        count = np.where(inside, self._cell_count[cell], 0)
        if not count.sum():
            return np.zeros(0, np.int64), np.zeros(0), np.zeros(0)
        point = np.repeat(np.arange(len(x)), count)
        first = np.cumsum(count) - count
        segment = self._cell_segments[np.arange(len(point)) - first[point] + self._cell_start[cell][point]]
        a, d, n = self._a[segment], self._d[segment], self._n[segment]
        px, py = x[point], y[point]
        u = np.clip(((px - a[:, 0]) * d[:, 0] + (py - a[:, 1]) * d[:, 1]) / n, 0., 1.)
        dist2 = (px - a[:, 0] - u * d[:, 0]) ** 2 + (py - a[:, 1] - u * d[:, 1]) ** 2
        lane = self._lane[segment]
        new = np.ones(len(segment), bool)                    # a run of rows is one point and one of its lanes
        new[1:] = (point[1:] != point[:-1]) | (lane[1:] != lane[:-1])
        start, run = np.flatnonzero(new), np.cumsum(new) - 1
        hit = np.flatnonzero(dist2 == np.minimum.reduceat(dist2, start)[run])
        k = hit[np.unique(run[hit], return_index=True)[1]]   # a run's first segment at its least distance: argmin's
        dist = np.sqrt(dist2[k])
        keep = dist <= NEAR_M
        return point[k][keep], dist[keep], (a[k, 2] + u[k] * d[k, 2])[keep]


class WayHeights:
    """Heights of the lane graph's own centrelines, way by way: `z(x, y, ways)`."""

    def __init__(self, lanegraph_path):
        self.path = Path(lanegraph_path)
        graph = json.loads(self.path.read_text(encoding='utf-8'))
        lanes = {}
        for lane in graph['lanes']:
            p = np.asarray(lane['pts'], float)
            if len(p) >= 2:
                lanes.setdefault(int(lane['way']), []).append(p)
        if not lanes:
            raise ValueError(f'{self.path} holds no lane with two points')
        self.ways = {}                # way -> its segments' starts, vectors, plan lengths squared, low and high corners
        for way, parts in lanes.items():
            a, d = np.vstack([p[:-1] for p in parts]), np.vstack([p[1:] - p[:-1] for p in parts])
            ends = a[:, :2] + d[:, :2]
            self.ways[way] = (a, d, np.maximum(d[:, 0] ** 2 + d[:, 1] ** 2, 1e-12), np.minimum(a[:, :2], ends),
                              np.maximum(a[:, :2], ends))

    @staticmethod
    def way_id(way):
        """A lane-graph way id from 113403573, '113403573' or the loop network's edge name 'w113403573'."""
        if isinstance(way, (int, np.integer)) and not isinstance(way, bool):
            return int(way)
        text = way[1:] if isinstance(way, str) and way[:1] == 'w' else way
        if isinstance(text, str) and text.isdigit():
            return int(text)
        raise ValueError(f'{way!r} is not a lane-graph way (a number, or the network edge name w<number>)')

    def _ids(self, ways):
        if ways is None:
            raise ValueError('No way was named')
        ids = [self.way_id(w) for w in ([ways] if isinstance(ways, (str, int, np.integer)) else ways)]
        if not ids:
            raise ValueError('No way was named')
        missing = [w for w in ids if w not in self.ways]
        if missing:
            raise ValueError(f'{self.path.name} has no way {missing}')
        return ids

    def nearest(self, x, y, ways):
        """(distance in plan, height) of the nearest centreline point among the lanes of `ways`, for a point or
        for arrays of points."""
        ids = self._ids(ways)
        x, y = np.asarray(x, float), np.asarray(y, float)
        px, py = x.reshape(-1), y.reshape(-1)
        d2, z = np.full(len(px), np.inf), np.zeros(len(px))
        for k in range(0, len(px), BATCH):                   # a batch looks only at the segments around it
            d2[k:k + BATCH], z[k:k + BATCH] = self._nearest(px[k:k + BATCH], py[k:k + BATCH], ids, AROUND_M)
        far = np.flatnonzero(d2 > AROUND_M ** 2)             # nothing that near: these look at every segment
        if len(far):
            d2[far], z[far] = self._nearest(px[far], py[far], ids, None)
        return np.sqrt(d2).reshape(x.shape), z.reshape(x.shape)

    def _nearest(self, px, py, ids, around):
        best_d2, best_z = np.full(len(px), np.inf), np.zeros(len(px))
        px, py = px[:, None], py[:, None]
        for way in ids:
            a, d, n, low, high = self.ways[way]
            if around is not None:
                k = np.flatnonzero((high[:, 0] >= px.min() - around) & (low[:, 0] <= px.max() + around)
                                   & (high[:, 1] >= py.min() - around) & (low[:, 1] <= py.max() + around))
                if not len(k):
                    continue
                a, d, n = a[k], d[k], n[k]
            u = np.clip(((px - a[:, 0]) * d[:, 0] + (py - a[:, 1]) * d[:, 1]) / n, 0., 1.)
            dist2 = (px - a[:, 0] - u * d[:, 0]) ** 2 + (py - a[:, 1] - u * d[:, 1]) ** 2
            i = np.argmin(dist2, axis=1)
            rows = np.arange(len(i))
            better = dist2[rows, i] < best_d2
            best_d2 = np.where(better, dist2[rows, i], best_d2)
            best_z = np.where(better, a[i, 2] + u[rows, i] * d[i, 2], best_z)
        return best_d2, best_z

    def z(self, x, y, ways, limit=WAY_LIMIT_M):
        """Height of the nearest centreline among the lanes of `ways` at (x, y); None beyond `limit` metres. The
        caller must not pass that None on as a hint: `need` raises instead."""
        dist, z = self.nearest(float(x), float(y), ways)
        return float(z) if float(dist) <= limit else None

    def need(self, x, y, ways, what, limit=WAY_LIMIT_M):
        """`z`, or a ValueError naming `what` (the car, its lane) when the point is beyond `limit` from the ways."""
        dist, z = self.nearest(float(x), float(y), ways)
        if float(dist) > limit:
            raise ValueError(f'{what}: ({float(x):.1f}, {float(y):.1f}) is {float(dist):.2f} m from the centrelines '
                             f'of way {self._ids(ways)} in {self.path.name} (limit {limit:g} m): no height to hint')
        return float(z)
