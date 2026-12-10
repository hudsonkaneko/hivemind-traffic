"""The released GPUDrive actor on an LA merge corridor: its road map, its moving goal and its sensed neighbours.

The user, December 9, 2026: "i need you to do a test that gpudrive can work on our highway merge. convert whatever u
have to in order to make it accept our input. make sure it uses sensors. test it on both a highway strip and a merge
lane."

The actor is the frozen November port (traffic/gpudrive_pretrained.py): 6 own values, 63 nearby cars of 6 values, 200
road segments of 13 values, 91 actions. Nothing here trains or changes a weight. Three things differ from the November
trials (documentation/gpudrive-i110-v01.md to v05):

- **The goal moves.** The actor was trained to reach the place its car was 9 s later in a recorded scene. November
  gave it one fixed goal at the far end of the road. `RoutePath.goal` gives a point a fixed distance ahead of the car
  along its lane, moved every step.
- **Nearby cars come from the sensor model** (`SensedCars`): traffic/sensor_model.py's sweep and fitted detection
  (fit v02), then traffic/sensor_tracker.py's tracks. A track is a point and a velocity; the car's box is rebuilt
  from them with a standard size. The car's own pose and speed are taken as known, and the road is the map: this is
  how a mapped fleet drives, and the cheap sensor models cars only.
- **Road lines as GPUDrive thins them** (`CorridorMap`): lane centres, lines between lanes and outer edges, each
  polyline reduced with GPUDrive's Visvalingam-Whyatt area threshold (0.1, the released actor's
  `polyline_reduction_threshold`) and then cut to pieces no longer than `max_segment_m`. November used fixed 5 m
  pieces and marked both sides of every junction lane as a road edge, which put an edge between a ramp and the lane
  it joins. Here a lane's side is an edge only where no other lane lies beyond it.

Coordinates are SUMO's network coordinates (the LA model's ENU metres). Everything is in the plane; a corridor is one
deck. Kinematic: nothing here is physics.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from traffic import sensor_model as S
from traffic import sensor_tracker as T

ROOT = Path(__file__).resolve().parents[1]
EDGE, LINE, LANE = 1, 2, 3                     # traffic.gpudrive_pretrained.RoadType
REDUCTION_AREA = .1                            # the released actor's polyline_reduction_threshold
RADIUS_M = 50.                                 # its obs_radius
SLOTS = 200                                    # its road slots
SETTINGS = dict(
    max_segment_m=20.,       # my choice: a thinned piece is cut to this, so a straight road still has pieces whose
                             #   middles are within the 50 m the actor sees. Waymo's sampled lines are never exactly
                             #   straight, so GPUDrive's own pieces are rarely longer; the exact spread is not known
    probe_m=.4,              # a lane side is an edge where no other lane lies this far beyond it
    overlap_m=.5,            # a lane side this deep inside another lane (two lanes running together) is not drawn
    line_merge_m=.5,         # two lanes share one line: the second copy within this of the first is dropped
    shoulder_m=0.,           # the road edge the actor is shown is this far beyond the outer lane's side. 0: at the
                             #   lane's side. The off-road check always uses the lanes themselves
    fit='documentation/evidence/sensor-model-v01/detection-fit-v02.json',
    car_length_m=5.,         # a tracked car's box: a sensor point does not give its size (sensor_driver's values)
    car_width_m=1.8,
    heading_speed=1.,        # below this a track's heading is taken from the sensing car's
)


def reduce_polyline(points, area=REDUCTION_AREA):
    """Visvalingam-Whyatt: drop the point whose triangle with its neighbours is smallest until none is under
    `area` (m^2). The ends stay."""
    pts = [tuple(map(float, p)) for p in points]
    while len(pts) > 2:
        a = np.asarray(pts)
        tri = .5 * np.abs((a[1:-1, 0] - a[:-2, 0]) * (a[2:, 1] - a[:-2, 1])
                          - (a[2:, 0] - a[:-2, 0]) * (a[1:-1, 1] - a[:-2, 1]))
        k = int(tri.argmin())
        if tri[k] >= area:
            break
        del pts[k + 1]
    return np.asarray(pts)


def _pieces(points, kind, longest):
    out = []
    for a, b in zip(points, points[1:]):
        size = float(np.linalg.norm(b - a))
        if size < 1e-6:
            continue
        n = max(1, math.ceil(size / longest))
        out += [dict(start=a + (b - a) * j / n, end=a + (b - a) * (j + 1) / n, type=kind) for j in range(n)]
    return out


def _offset(points, distance):
    """The polyline moved `distance` to its left (negative: right), by each vertex's averaged normal."""
    d = np.diff(points, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1), 1e-9)[:, None]
    n = np.column_stack((-d[:, 1], d[:, 0]))
    v = np.vstack((n[:1], (n[:-1] + n[1:]) / 2., n[-1:]))
    v /= np.maximum(np.linalg.norm(v, axis=1), 1e-9)[:, None]
    return points + v * distance


class CorridorMap:
    """A SUMO network's lanes, junction lanes included, as the road pieces the actor reads."""

    def __init__(self, network, settings=None):
        s = self.s = dict(SETTINGS, **(settings or {}))
        self.lanes, self.links = {}, {}
        root = ET.parse(network).getroot()
        for edge in root.findall('edge'):
            for lane in edge.findall('lane'):
                pts = np.asarray([[float(v) for v in p.split(',')[:2]] for p in lane.get('shape').split()])
                keep = np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-6]
                self.lanes[lane.get('id')] = dict(points=pts[keep], width=float(lane.get('width', 3.2)),
                                                  edge=edge.get('id'), speed=float(lane.get('speed')),
                                                  internal=edge.get('function') == 'internal')
        for c in root.findall('connection'):
            self.links.setdefault(f"{c.get('from')}_{c.get('fromLane')}", []).append(
                (f"{c.get('to')}_{c.get('toLane')}", c.get('via')))
        seg_a, seg_d, seg_w, seg_lane = [], [], [], []
        self.order = list(self.lanes)
        for k, name in enumerate(self.order):
            p = self.lanes[name]['points']
            seg_a.append(p[:-1]); seg_d.append(np.diff(p, axis=0))
            seg_w.append(np.full(len(p) - 1, self.lanes[name]['width'] / 2.)); seg_lane.append(np.full(len(p) - 1, k))
        self.a, self.d = np.vstack(seg_a), np.vstack(seg_d)
        self.half, self.seg_lane = np.concatenate(seg_w), np.concatenate(seg_lane)
        self.dd = np.sum(self.d * self.d, axis=1)
        self.roads = self._build()
        self.midpoints = np.asarray([(r['start'] + r['end']) / 2. for r in self.roads])

    # --- geometry ------------------------------------------------------------------------------------------------
    def _distance(self, points):
        """For each point, its distance to every lane centre piece: (points, pieces)."""
        p = np.asarray(points, float)[:, None, :]
        t = np.clip(np.sum((p - self.a) * self.d, axis=2) / self.dd, 0., 1.)
        return np.linalg.norm(p - self.a - t[..., None] * self.d, axis=2)

    def depth(self, points, skip=None):
        """How far inside the nearest lane each point is (negative: inside, by that many metres from the lane's
        side). `skip`: a lane index left out."""
        margin = self._distance(points) - self.half
        if skip is not None:
            margin = np.where(self.seg_lane == skip, np.inf, margin)
        return margin.min(axis=1)

    def inside(self, points, tolerance=.05):
        return self.depth(points) <= tolerance

    def nearest_lane(self, x, y):
        """(lane id, signed offset to its centre in metres, left positive; the lane's direction as a yaw)."""
        dist = self._distance([(x, y)])[0]
        k = int(dist.argmin())
        d = self.d[k]
        rel = np.asarray((x, y)) - self.a[k]
        side = float(np.sign(d[0] * rel[1] - d[1] * rel[0]) or 1.)
        return self.order[int(self.seg_lane[k])], side * float(dist[k]), math.atan2(d[1], d[0])

    def _build(self):
        s = self.s
        roads, lines = [], []
        for k, name in enumerate(self.order):
            lane = self.lanes[name]
            pts, half = lane['points'], lane['width'] / 2.
            roads += _pieces(reduce_polyline(pts), LANE, s['max_segment_m'])
            for sign in (1., -1.):
                side = _offset(pts, sign * half)
                mid = (side[:-1] + side[1:]) / 2.
                out = (_offset(pts, sign * (half + s['probe_m']))[:-1] + _offset(pts, sign * (half + s['probe_m']))[1:]) / 2.
                beyond = self.depth(out, skip=k)             # is another lane out there?
                here = self.depth(mid, skip=k)               # is this side itself deep inside another lane?
                kind = np.where(beyond > 0., EDGE, np.where(here < -s['overlap_m'], 0, LINE))
                start = 0
                for j in range(1, len(kind) + 1):
                    if j == len(kind) or kind[j] != kind[start]:
                        run = side[start:j + 1]
                        if kind[start] == EDGE:
                            if s['shoulder_m']:
                                wide = _offset(pts, sign * (half + s['shoulder_m']))[start:j + 1]
                                free = self.depth(wide, skip=k) > .2          # not where another lane is
                                run = np.where(free[:, None], wide, run)
                            roads += _pieces(reduce_polyline(run), EDGE, s['max_segment_m'])
                        elif kind[start] == LINE:
                            lines.append(run)
                        start = j
        kept = np.zeros((0, 2))
        for run in lines:                                    # two lanes share a line: keep the first copy
            mid = (run[:-1] + run[1:]) / 2.
            if len(kept):
                far = np.linalg.norm(mid[:, None] - kept[None], axis=2).min(axis=1) > s['line_merge_m']
            else:
                far = np.ones(len(mid), bool)
            start = None
            for j in range(len(far) + 1):
                if j < len(far) and far[j]:
                    start = j if start is None else start
                elif start is not None:
                    roads += _pieces(reduce_polyline(run[start:j + 1]), LINE, s['max_segment_m'])
                    start = None
            kept = np.vstack((kept, mid))
        return roads

    def visible(self, x, y):
        """The nearest road pieces whose middles are within the actor's 50 m, at most 200, nearest first."""
        dist = np.linalg.norm(self.midpoints - (x, y), axis=1)
        order = np.argsort(dist, kind='stable')
        return [self.roads[i] for i in order[:SLOTS] if dist[i] <= RADIUS_M]

    def corners_inside(self, corners, tolerance=.05):
        return bool(np.all(self.inside(corners, tolerance)))

    # --- a car's lane sequence -----------------------------------------------------------------------------------
    def lane_sequence(self, start):
        """The lanes a car follows from `start` with no lane change, junction lanes included."""
        seq, lane = [start], start
        while self.links.get(lane):
            nxt, via = self.links[lane][0]
            while via:
                seq.append(via)
                via = next((v for _, v in self.links.get(via, []) if v), None)
            seq.append(nxt)
            lane = nxt
        return seq


class RoutePath:
    """A lane sequence as one line, for the moving goal and for progress along the road."""

    def __init__(self, corridor, lanes):
        pts = []
        for name in lanes:
            p = corridor.lanes[name]['points']
            pts += [q for q in p if not pts or np.linalg.norm(q - pts[-1]) > 1e-3]
        self.lanes = list(lanes)
        self.points = np.asarray(pts)
        self.s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(self.points, axis=0), axis=1))]
        self.length = float(self.s[-1])

    def project(self, x, y):
        """(distance along the path of the nearest point, signed offset from it, left positive)."""
        a, d = self.points[:-1], np.diff(self.points, axis=0)
        rel = np.asarray((x, y)) - a
        t = np.clip(np.sum(rel * d, axis=1) / np.sum(d * d, axis=1), 0., 1.)
        near = a + t[:, None] * d
        dist = np.linalg.norm(np.asarray((x, y)) - near, axis=1)
        k = int(dist.argmin())
        side = float(np.sign(d[k, 0] * rel[k, 1] - d[k, 1] * rel[k, 0]) or 1.)
        return float(self.s[k] + t[k] * np.linalg.norm(d[k])), side * float(dist[k])

    def point(self, s):
        """The point at distance `s`; past the end, on the last piece's line."""
        if s >= self.length:
            d = self.points[-1] - self.points[-2]
            return self.points[-1] + d / np.linalg.norm(d) * (s - self.length)
        k = min(len(self.s) - 2, max(0, int(np.searchsorted(self.s, s, side='right')) - 1))
        d = self.points[k + 1] - self.points[k]
        return self.points[k] + d * ((s - self.s[k]) / max(1e-9, self.s[k + 1] - self.s[k]))

    def goal(self, x, y, ahead_m):
        """The moving goal: the point `ahead_m` further along the path than the car is."""
        s, _ = self.project(x, y)
        return tuple(self.point(s + ahead_m))


def box_centre(px, py, yaw, ex, ey, length, width):
    """The middle of a box of the given size and heading whose nearest point to (ex, ey) is (px, py).

    The sensor's measured point is the nearest return, on the car's surface. The nearest point of a box to the eye
    is the eye's position in the box's frame cut to the box, so the middle is found by repeating that from a first
    guess at the point itself."""
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = px, py
    for _ in range(8):
        dx, dy = ex - cx, ey - cy
        u = max(-length / 2., min(length / 2., c * dx + s * dy))
        v = max(-width / 2., min(width / 2., -s * dx + c * dy))
        cx, cy = px - (c * u - s * v), py - (s * u + c * v)
    return cx, cy


class SensedCars:
    """What one car knows of the cars around it, from the cheap sensor and the tracker."""

    def __init__(self, seed=0, settings=None, root=ROOT):
        self.s = dict(SETTINGS, **(settings or {}))
        self.fit = S.Detection.load(Path(root) / self.s['fit'])
        self.tracker = T.FleetTracker()
        self.seed, self.number = int(seed), {}
        self.stats = dict(steps=0, true_near=0, known=0, tracks=0, ghost=0, position_error_m=0., speed_error_m_s=0.)

    def update(self, time, cars, ego_id):
        """cars: every car's true state (box middle x, y; yaw; speed; length; width; id). Returns the tracked cars
        as the actor's partner inputs (x, y, yaw, speed, length, width)."""
        s = self.s
        names = [c['id'] for c in cars]
        x, y = np.array([c['x'] for c in cars], float), np.array([c['y'] for c in cars], float)
        yaw, speed = np.array([c['yaw'] for c in cars], float), np.array([c['speed'] for c in cars], float)
        length, width = np.array([c['length'] for c in cars], float), np.array([c['width'] for c in cars], float)
        i = names.index(ego_id)
        stable = np.array([self.number.setdefault(n, len(self.number)) for n in names], np.int64)
        sweep = S.scan(x, y, np.zeros(len(names)), yaw, length, width, egos=np.array([i]))
        seen = S.detect(sweep, self.fit, seed=self.seed, step=int(round(time * 10)), ids=stable)
        px, py = T.points(seen, x, y)
        vx, vy = speed * np.cos(yaw), speed * np.sin(yaw)
        tracks = self.tracker.update(time, [0], vx[[i]], vy[[i]], np.zeros(len(px), int), px, py)
        m = tracks['confirmed']
        out = []
        for tx, ty, tvx, tvy in zip(tracks['x'][m], tracks['y'][m], tracks['vx'][m], tracks['vy'][m]):
            v = math.hypot(tvx, tvy)
            heading = math.atan2(tvy, tvx) if v >= s['heading_speed'] else float(yaw[i])
            cx, cy = box_centre(tx, ty, heading, x[i], y[i], s['car_length_m'], s['car_width_m'])
            out.append(dict(x=cx, y=cy, yaw=heading, speed=v, length=s['car_length_m'], width=s['car_width_m']))
        # how well the tracks match the true cars within the actor's 50 m (scoring only: nothing reads it back)
        near = (np.hypot(x - x[i], y - y[i]) <= RADIUS_M) & (np.arange(len(names)) != i)
        st = self.stats
        st['steps'] += 1; st['true_near'] += int(near.sum()); st['tracks'] += len(out)
        if out:
            tx, ty = np.array([o['x'] for o in out]), np.array([o['y'] for o in out])
            if near.any():
                d = np.hypot(tx[:, None] - x[near][None], ty[:, None] - y[near][None])
                hit = d.min(axis=0) <= 2.5
                st['known'] += int(hit.sum())
                st['position_error_m'] += float(d.min(axis=0)[hit].sum())
                k = d.argmin(axis=0)[hit]
                st['speed_error_m_s'] += float(np.abs(np.array([out[j]['speed'] for j in k]) - speed[near][hit]).sum())
            all_d = np.hypot(tx[:, None] - np.delete(x, i)[None], ty[:, None] - np.delete(y, i)[None])
            st['ghost'] += int((all_d.min(axis=1) > 2.5).sum()) if all_d.shape[1] else len(out)
        return out

    def summary(self):
        st = self.stats
        return dict(steps=st['steps'],
                    true_cars_within_50m_per_step=st['true_near'] / max(1, st['steps']),
                    share_of_them_tracked=st['known'] / max(1, st['true_near']),
                    tracks_per_step=st['tracks'] / max(1, st['steps']),
                    tracks_on_no_car_per_step=st['ghost'] / max(1, st['steps']),
                    mean_position_error_m=st['position_error_m'] / max(1, st['known']),
                    mean_speed_error_m_s=st['speed_error_m_s'] / max(1, st['known']))
