"""The planner screen: a top-down, driver-assist style picture of one episode's planner record (no simulation).

Build spec: documentation/hivemind-planner-build-v01.md, "The planner screen". The look follows
documentation/evidence/cooperative-planner-v01/concept.png (branch 2026-11-17-policy-candidate).

Input is one episode folder and nothing else: `planner.jsonl` (schema `hivemind_planner_v01`, the spec's table "The
planner record") and `network.net.xml` (the SUMO network; lane shapes and widths are read with sumolib).

What a frame shows:
- the road, from the network's own lane shapes, turned so the followed car travels to the right (the turn is the
  car's heading averaged over a few seconds, so the road does not spin); north is marked;
- every car as a box at its recorded place and angle: human grey, ours cyan, the followed car orange;
- each seen human car's predicted path for the next 5 s (a thin violet line that fades) and, at the 5 s end, the
  band the prediction gives (a faint stroke between its low and high place);
- the planner's path for the followed car, in blue. In watch mode the car does NOT follow it (it drives as v05), so
  the path is a dashed outline with the words "planned, not driven"; another mode draws it solid;
- what the car really did, in orange: a solid line where it has been, and dots where it went next (from the later
  `frame` lines, one every 0.5 s);
- the plan's gap as a green box between its two cars where they are now, with its length measured now;
- radio messages: one sent for the first time is a dashed arc between two cars for one second, with the kind in
  capitals (the driver's repeats are not drawn); a call that is agreed and still being confirmed is one thin line
  marked "agreed"; a car outside the picture gets a short stub and its name, never a line across the frame;
- a panel: time, the car's speed, the plan's state and v05's own state.

Usage (with .venv-traffic's Python, from this worktree):
    python -m experiments.hivemind_planner_view EPISODE_DIR --car agent_4 --stills 12.0 15.5 --out DIR
    python -m experiments.hivemind_planner_view EPISODE_DIR --car agent_4 --clip 8 20 --out DIR [--ffmpeg ffmpeg.exe]
    python -m experiments.hivemind_planner_view EPISODE_DIR --center 10 -40 --span 200 --stills 12 --out DIR

A drawing check without a planner (never a result): `--fixture-from SAVED_EPISODE_DIR` first writes a FAKE record
into EPISODE_DIR from a saved probe run's `room.jsonl` (see `fixture_from_room`); every frame of it says so.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import subprocess
import sys
from bisect import bisect_left, bisect_right
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_planner_v01'               # the record this reads
VIEW_SCHEMA = 'hivemind_planner_view_v01'     # the note it leaves beside its pictures
RECORD, NETWORK = 'planner.jsonl', 'network.net.xml'
SIZE = (1280, 720)
FPS, DT = 10, .1                              # a `frame` line every decision, 0.1 s (the spec's record table)
MPH = 2.23694

# Values that come from somewhere.
CAR_WIDTH_M = 1.8          # SUMO's default width of a passenger car. The record has no width and the saved runs'
#                            vehicle types set none (routes.rou.xml); `head.car_width_m` replaces it if written.
LANE_CHANGE_S = 3.1        # environments/highway_environment_v05.py:111 (lane_change_duration=3.) and :352 (+ DT)
PATH_AHEAD_S = 5.          # the spec: "each seen human car's predicted path 5 s ahead"
MSG_S = 1.                 # a message stays on the picture for about a second
AGREED_S = 3 * DT          # the driver sends `confirm` and `ack` again every decision (experiments/
#                            hivemind_planner_watch.py, `first`): a call counts as still being confirmed while one
#                            has come in the last three decisions
HORIZON_S, STEP_S, EVERY = 10., .5, 5   # used only when the `head` line does not say (the spec's record table)

# Choices of the drawing only: none of them is a measurement.
SS = 2                     # drawn at twice the size and reduced: Pillow does not smooth lines
SPAN_M = 180.              # metres of road across the picture
TOP, BOTTOM = 150, 628     # the map lies between the panel and the key
ANCHOR = (.36, .5)         # where the followed car sits in the map (fraction across, fraction down)
SMOOTH_S = 2.5             # the map's turn is the car's heading averaged this long either side of the frame
TRAIL_S = 12.              # how far back the driven line goes
NEXT_EVERY_S = .5          # one dot of "where it went next" every this long
OPEN_END_M = 30.           # how long a gap with no car at one end is drawn (its length is then not stated)
LANE_DASH_M, LANE_SPACE_M = 3., 9.
STUB_PX = 46               # a message to or from a car outside the picture: a stub this long, with the car's name
MODES = ('watch', 'drive')
WATCH_LABEL = 'SUMO motion replayed; plans as recorded by the planner; watch-only mode: the car drives as v05'
DRIVE_LABEL = 'SUMO motion replayed; plans as recorded by the planner'
NOT_DRIVEN = 'planned, not driven'
FIXTURE_LABEL = 'FIXTURE: not a planner result'
FONT_DIR = Path('C:/Windows/Fonts')
C = dict(bg='#131822', panel='#1a2030', rule='#2c3446', road='#2b303c', edge='#8d93a0', lane='#5d6472',
         human='#9c9c9c', predict='#c8a2ff', ours='#3cc8e8', followed='#ff9a2e', plan='#3b82f6', plan_text='#6aa5ff',
         gap='#4ade80',
         message='#ffffff', text='#e8ecf3', muted='#9aa4b5', warn='#fbbf24', refused='#f87171', ink='#10141c')
# Where the repository's other scripts keep an ffmpeg (scripts/render_highway_flow_comparison.py:14).
REPO_FFMPEG = 'outputs/i110-merge-visual/v01/encoder/imageio_ffmpeg/binaries/ffmpeg-win-x86_64-v7.1.exe'


# --------------------------------------------------------------------------- geometry (plain Python)

def shape_length(shape):
    return sum(math.dist(a, b) for a, b in zip(shape, shape[1:]))


def along_shape(shape, offset_m):
    """(x, y, hx, hy): the point `offset_m` along a polyline and the unit direction of travel there. An offset
    before the start or past the end is held at that end."""
    left, last = max(0., offset_m), None
    for a, b in zip(shape, shape[1:]):
        length = math.dist(a, b)
        if length <= 1e-9:
            continue
        last = (b[0], b[1], (b[0] - a[0]) / length, (b[1] - a[1]) / length)
        if left <= length:
            f = left / length
            return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, last[2], last[3]
        left -= length
    if last is None:
        return shape[0][0], shape[0][1], 0., 0.
    return last


def lane_point(lanes, lane_id, pos_m):
    """A lane position as (x, y, hx, hy), or None for a lane the network does not have. SUMO's lane length and the
    length of the drawn shape can differ, so the position is scaled as SUMO scales it."""
    lane = lanes.get(lane_id)
    if lane is None:
        return None
    scale = lane['drawn_m'] / lane['length'] if lane['length'] > 1e-9 else 1.
    return along_shape(lane['shape'], pos_m * scale)


def path_lane(path, travelled_m):
    """(lane id, metres into it) of travelled metres along a path, or None where the path does not reach. `path` is
    the record's `[[lane_id, start_m, length_m]]`: lanes ahead in order, `start_m` the distance from the car's front
    to the lane's start (zero or negative for the lane it is on)."""
    if not path:
        return None
    for lane_id, start, length in path:
        if start <= travelled_m < start + length:
            return lane_id, travelled_m - start
    lane_id, start, length = path[-1]
    if abs(travelled_m - (start + length)) <= 1e-6:
        return lane_id, length
    return None


def path_point(path, travelled_m, lanes):
    """Travelled metres along a path, as (x, y, hx, hy): the lane of the path that holds that distance, the offset
    inside it, and a walk along the lane's shape. None where the path does not reach or a lane is unknown."""
    found = path_lane(path, travelled_m)
    return None if found is None else lane_point(lanes, found[0], found[1])


def car_corners(x, y, angle_deg, length, width=CAR_WIDTH_M):
    """The four corners of a car, in SUMO's coordinates: front right, front left, rear left, rear right. `x, y` is
    the FRONT bumper and `angle_deg` SUMO's heading (0 = north, clockwise); the body runs back from the front."""
    fx, fy = heading_vector(angle_deg)
    rx, ry = fy, -fx                                   # the driver's right
    h = width / 2.
    return [(x + rx * h, y + ry * h), (x - rx * h, y - ry * h),
            (x - rx * h - fx * length, y - ry * h - fy * length), (x + rx * h - fx * length, y + ry * h - fy * length)]


def heading_vector(angle_deg):
    a = math.radians(angle_deg)
    return math.sin(a), math.cos(a)


def heading_angle(hx, hy):
    """SUMO's angle (degrees, 0 = north, clockwise) of a direction."""
    return math.degrees(math.atan2(hx, hy)) % 360.


def mean_angle(angles):
    sx, sy = sum(math.sin(math.radians(a)) for a in angles), sum(math.cos(math.radians(a)) for a in angles)
    return None if math.hypot(sx, sy) < 1e-9 else math.degrees(math.atan2(sx, sy)) % 360.


def offset_line(points, by):
    """A polyline moved `by` to the left of its direction (to the right if negative)."""
    out = []
    for i, p in enumerate(points):
        a, b = points[max(0, i - 1)], points[min(len(points) - 1, i + 1)]
        length = math.dist(a, b)
        if length <= 1e-9:
            out.append(p)
            continue
        out.append((p[0] - (b[1] - a[1]) / length * by, p[1] + (b[0] - a[0]) / length * by))
    return out


def dashes(points, dash, space):
    """A polyline cut into pieces `dash` long and `space` apart (the points' own units)."""
    out, piece, on, left = [], [], True, dash
    for a, b in zip(points, points[1:]):
        length, done = math.dist(a, b), 0.
        if length <= 1e-9:
            continue
        while done < length - 1e-9:
            step = min(left, length - done)
            if on:
                if not piece:
                    f = done / length
                    piece.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
                f = (done + step) / length
                piece.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
            done, left = done + step, left - step
            if left <= 1e-9:
                if on and len(piece) > 1:
                    out.append(piece)
                piece, on = [], not on
                left = dash if on else space
    if on and len(piece) > 1:
        out.append(piece)
    return out


def interpolate(xs, ys, x):
    """ys at x, straight between the points; None outside them."""
    if not xs or x < xs[0] - 1e-9 or x > xs[-1] + 1e-9:
        return None
    i = min(max(bisect_right(xs, x) - 1, 0), len(xs) - 2) if len(xs) > 1 else 0
    if len(xs) == 1 or xs[i + 1] - xs[i] <= 1e-12:
        return ys[i]
    f = min(1., max(0., (x - xs[i]) / (xs[i + 1] - xs[i])))
    return ys[i] + (ys[i + 1] - ys[i]) * f


# --------------------------------------------------------------------------- the network and the record

def load_lanes(net_file):
    """{lane id: shape, width, length, ...} of a SUMO network, junction lanes included."""
    import sumolib
    net = sumolib.net.readNet(str(net_file), withInternal=True)
    lanes = {}
    for edge in net.getEdges(withInternal=True):
        group = edge.getLanes()
        for lane in group:
            shape = [(float(p[0]), float(p[1])) for p in lane.getShape()]
            follows = []
            for link in lane.getOutgoing():
                via = link.getViaLaneID() or None
                follows.append((link.getToLane().getID(), via))
            lanes[lane.getID()] = dict(shape=shape, width=float(lane.getWidth()), length=float(lane.getLength()),
                                       drawn_m=shape_length(shape), edge=edge.getID(), index=lane.getIndex(),
                                       beside=len(group), internal=edge.getFunction() == 'internal', follows=follows)
    return lanes


def _car(row):
    """A `frame` line's car, `[ours, lane_id, lane_pos, speed, length, x, y, angle]`, as a dict. A line written
    without the angle keeps None there and the view takes the lane's direction instead."""
    return dict(ours=bool(row[0]), lane=row[1], pos=float(row[2]), speed=float(row[3]), length=float(row[4]),
                x=float(row[5]), y=float(row[6]), angle=float(row[7]) if len(row) > 7 and row[7] is not None else None)


class Record:
    """One episode's planner.jsonl, sorted for looking things up by time."""

    def __init__(self, lines):
        self.head, self.frames, self.predicts, self.plans, self.msgs = {}, [], [], {}, []
        self.errors = 0                                 # the planner's own `error` lines: counted, never drawn
        for row in lines:
            kind = row.get('kind')
            if kind == 'head':
                self.head = row
            elif kind == 'frame':
                self.frames.append(dict(t=float(row['t']), cars={k: _car(v) for k, v in row['cars'].items()}))
            elif kind == 'predict':
                self.predicts.append(row)
            elif kind == 'plan':
                self.plans.setdefault(row['agent'], []).append(row)
            elif kind == 'msg':
                self.msgs.append(row)
            elif kind == 'error':
                self.errors += 1
        if self.head.get('schema') not in (None, SCHEMA):
            raise ValueError(f'{self.head.get("schema")!r} is not {SCHEMA}')
        self.frames.sort(key=lambda f: f['t'])
        self.predicts.sort(key=lambda r: r['t'])
        self.msgs.sort(key=lambda r: r['t'])
        for rows in self.plans.values():
            rows.sort(key=lambda r: r['t'])
        self.times = [f['t'] for f in self.frames]
        self.fixture = bool(self.head.get('fixture'))
        self.horizon_s = float(self.head.get('horizon_s') or HORIZON_S)
        self.step_s = float(self.head.get('step_s') or STEP_S)
        # A plan or a prediction older than this is not drawn: one is written every `every` decisions.
        self.stale_s = float(self.head.get('every') or EVERY) * DT + DT
        self.car_width_m = float(self.head.get('car_width_m') or CAR_WIDTH_M)
        self._tracks, self._calls = {}, {}
        for m in self.msgs:                             # what settles or ends each call, in order
            if m.get('call') is not None and m.get('what') in ('confirm', 'ack', 'cancel', 'done'):
                self._calls.setdefault(m['call'], []).append((m['t'], m['what'], m.get('from'), m.get('to')))

    @classmethod
    def read(cls, path):
        with open(path, encoding='utf-8') as handle:
            return cls(json.loads(line) for line in handle if line.strip())

    def frame(self, t):
        """The frame nearest to a time."""
        if not self.frames:
            raise ValueError('The record has no frame lines')
        i = bisect_left(self.times, t)
        near = [j for j in (i - 1, i) if 0 <= j < len(self.times)]
        return self.frames[min(near, key=lambda j: abs(self.times[j] - t))]

    def track(self, car):
        """(times, cars) of one car's frames."""
        if car not in self._tracks:
            found = [(f['t'], f['cars'][car]) for f in self.frames if car in f['cars']]
            self._tracks[car] = ([t for t, _ in found], [c for _, c in found])
        return self._tracks[car]

    def car_at(self, car, t, within=DT / 2 + 1e-6):
        times, cars = self.track(car)
        i = bisect_left(times, t)
        near = [j for j in (i - 1, i) if 0 <= j < len(times)]
        if not near:
            return None
        j = min(near, key=lambda k: abs(times[k] - t))
        return cars[j] if abs(times[j] - t) <= within else None

    def _latest(self, rows, t):
        found = None
        for row in rows:                       # short lists: an episode has a row every 0.5 s
            if row['t'] > t + 1e-6:
                break
            found = row
        return found if found is not None and t - found['t'] <= self.stale_s + 1e-6 else None

    def plan(self, agent, t):
        return self._latest(self.plans.get(agent, ()), t)

    def predict(self, t):
        return self._latest(self.predicts, t)

    def pulses(self, t):
        """The messages to draw as a pulse at a time: those of the last second that were sent for the first time.
        The driver sends a message again every decision; the writer marks the first of each sender, kind, call and
        receivers with `first`. A line without the field counts as a first."""
        return [m for m in self.msgs
                if m.get('first', True) is not False and m['t'] - 1e-6 <= t < m['t'] + MSG_S - 1e-6]

    def agreed(self, t):
        """The calls that are agreed and still being confirmed at a time, as [(asker, helper, call)]. A call is
        agreed once its `ack` has been sent. It is drawn as agreed from when that first `ack`'s pulse has faded,
        for as long as a `confirm` or `ack` of it keeps coming (`AGREED_S`) and no `cancel` or `done` has."""
        out = []
        for call, rows in self._calls.items():
            past = [r for r in rows if r[0] <= t + 1e-6]
            acks = [r for r in past if r[1] == 'ack']
            if not acks or t < acks[0][0] + MSG_S - 1e-6:
                continue
            kept = [r for r in past if r[1] in ('confirm', 'ack')]
            ended = any(r[1] in ('cancel', 'done') and r[0] >= acks[0][0] for r in past)
            if ended or t - kept[-1][0] > AGREED_S + 1e-6:
                continue
            helper, asker = acks[-1][2], acks[-1][3]
            asker = asker[0] if isinstance(asker, (list, tuple)) and asker else asker
            if isinstance(asker, str) and isinstance(helper, str):
                out.append((asker, helper, call))
        return out


def heading_of(car, lanes):
    """A car's heading in SUMO's degrees: the record's angle, or the lane's direction where none was written."""
    if car['angle'] is not None:
        return car['angle']
    at = lane_point(lanes, car['lane'], car['pos'])
    return heading_angle(at[2], at[3]) if at and (at[2] or at[3]) else None


# --------------------------------------------------------------------------- what the record says, as places

def band_at(values, after_s, record):
    """A band's travelled metres `after_s` after its prediction. A list of horizon/step + 1 values starts at the
    prediction's own time; one value fewer starts a step later."""
    if not values:
        return None
    steps = round(record.horizon_s / record.step_s)
    first = 0. if len(values) != steps else record.step_s
    return interpolate([first + i * record.step_s for i in range(len(values))], list(values), after_s)


def predicted(predict, car, t, record, lanes, every_s=.25):
    """A human car's predicted places from now to 5 s on: (points [(x, y, hx, hy, seconds ahead)], low end, high
    end). The prediction was made up to 0.5 s ago, so the line starts at where it puts the car now."""
    path = (predict.get('paths') or {}).get(car)
    band = (predict.get('band') or {}).get(car) or {}
    if not path or not band.get('mid'):
        return [], None, None
    after = max(0., t - predict['t'])
    points, n = [], round(PATH_AHEAD_S / every_s)
    for i in range(n + 1):
        ahead = i * every_s
        travelled = band_at(band['mid'], after + ahead, record)
        at = None if travelled is None else path_point(path, travelled, lanes)
        if at is None:
            break
        points.append(at + (ahead,))
    ends = []
    for side in ('lo', 'hi'):
        travelled = band_at(band.get(side), after + PATH_AHEAD_S, record)
        ends.append(None if travelled is None else path_point(path, travelled, lanes))
    return points, ends[0], ends[1]


def profile_of(plan):
    """A chosen plan's profile as (seconds after the plan, travelled metres, speeds). The record's `t` is read as
    seconds after the plan's own time; a profile whose first `t` is the plan's time itself is taken as clock time."""
    profile = ((plan or {}).get('chosen') or {}).get('profile') or []
    if not profile:
        return [], [], []
    start = profile[0][0]
    clock = plan['t'] >= 1. and start >= plan['t'] - 1e-6
    return ([p[0] - (plan['t'] if clock else 0.) for p in profile], [p[1] for p in profile],
            [p[2] if len(p) > 2 else None for p in profile])


def plan_chains(plan):
    """(the car's own lanes, the lanes it changes into) of a plan's path. A lane-end path lists the car's own lanes
    to where its lane ends and then, from the target lane on, the lanes beside them; a yield path is one line of
    lanes and the second chain is empty."""
    path = plan.get('path') or []
    if plan.get('task') != 'lane_end':
        return path, []
    split = next((i for i, entry in enumerate(path) if entry[0] == plan.get('target_lane')), None)
    return (path, []) if not split else (path[:split], path[split:])


def plan_point(plan, travelled_m, after_s, lanes):
    """Where a plan puts the car when it has travelled `travelled_m`, `after_s` after the plan. On a lane-end task
    the car moves sideways from its lane's centre line to the target lane's over the 3.1 s of the change, at an
    even rate as SUMO moves it."""
    own, into = plan_chains(plan)
    a = path_point(own, travelled_m, lanes)
    change = (plan.get('chosen') or {}).get('lane_change_s')
    if not into or change is None:
        return a
    b = path_point(into, travelled_m, lanes)
    if a is None or b is None:
        return b if a is None else a
    w = min(1., max(0., (after_s - change) / LANE_CHANGE_S))
    hx, hy = a[2] + (b[2] - a[2]) * w, a[3] + (b[3] - a[3]) * w
    n = math.hypot(hx, hy) or 1.
    return a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w, hx / n, hy / n


def planned(plan, t, lanes, every_s=.1):
    """The chosen plan's places from now to its end: [(x, y, hx, hy, seconds after the plan)]."""
    times, travelled, _ = profile_of(plan)
    if not times:
        return []
    after, out = max(times[0], t - plan['t']), []
    n = int(math.floor((times[-1] - after) / every_s + 1e-9))
    for i in range(n + 1):
        s = after + i * every_s
        at = plan_point(plan, interpolate(times, travelled, s), s, lanes)
        if at is None:
            break
        out.append(at + (s,))
    return out


def gap_now(cars, front, rear, plan, predict, lanes):
    """The plan's gap where its two cars are in the current frame: dict(path, a, b, length_m). `a` is the rear
    car's front bumper and `b` the front car's rear bumper, as metres along `path`. The length is measured on one
    lane when both cars are on it, else along the plan's path, else along the rear or front car's recorded path;
    where none of these holds both cars it is None, and no number is drawn."""
    f, r = cars.get(front) if front else None, cars.get(rear) if rear else None
    here = [c for c in (r, f) if c]
    if not here:
        return None
    paths = []
    if len({c['lane'] for c in here}) == 1 and here[0]['lane'] in lanes:
        paths.append([[here[0]['lane'], 0., lanes[here[0]['lane']]['length']]])
    own, into = plan_chains(plan or {})
    paths += [p for p in (into, (plan or {}).get('path')) if p]
    recorded = (predict or {}).get('paths') or {}
    paths += [p for p in (recorded.get(rear), recorded.get(front)) if p]
    for path in paths:
        starts = {}
        for lane_id, start, _ in path:
            starts.setdefault(lane_id, start)
        if all(c['lane'] in starts for c in here):
            a = starts[r['lane']] + r['pos'] if r else None
            b = starts[f['lane']] + f['pos'] - f['length'] if f else None
            both = a is not None and b is not None
            return dict(path=path, a=a, b=b, length_m=round(b - a, 2) if both else None)
    return dict(path=None, a=None, b=None, length_m=None)


def smooth_heading(record, car, t, lanes, window_s=SMOOTH_S):
    """The car's heading averaged from `window_s` before to `window_s` after a time, in SUMO's degrees."""
    times, cars = record.track(car)
    lo, hi = bisect_left(times, t - window_s - 1e-6), bisect_right(times, t + window_s + 1e-6)
    return mean_angle([a for a in (heading_of(c, lanes) for c in cars[lo:hi]) if a is not None])


# --------------------------------------------------------------------------- the panel's words

def _speed(m_s):
    return f'{m_s * MPH:.1f} mph ({m_s:.1f} m/s)'


def _seconds(value):
    return f'{max(0., value):.1f} s'


def plan_words(plan, after_s=0.):
    """The panel's lines for the followed car's plan record (None: it has none now). The first is the headline.
    A yield plan gives two times: to the car's stop line (`line_s`, what v05's own `arrive_s` compares with) and
    to the merge point (`cross_s`)."""
    if plan is None:
        return ['no plan record now', 'the planner writes one only while the car has to merge']
    task = plan.get('task')
    lines = []
    chosen = plan.get('chosen')
    counts = None
    if plan.get('candidates') is not None and plan.get('feasible') is not None:
        counts = f'{plan["feasible"]} of {plan["candidates"]} candidates pass'
    if not chosen:
        lines.append('no plan passes')
        refused = plan.get('refused') or {}
        if refused:
            name, count = max(refused.items(), key=lambda item: item[1])
            lines.append(f'refused most by: {name} ({count})')
        else:
            lines.append('refusals: not recorded')
    else:
        front, rear = chosen.get('front'), chosen.get('rear')
        if front and rear:
            lines.append(f'gap chosen: behind {front}, ahead of {rear}')
        elif front:
            lines.append(f'gap chosen: behind {front}, no car behind')
        elif rear:
            lines.append(f'gap chosen: ahead of {rear}, no car ahead')
        else:
            lines.append('gap chosen: open road, no car either side')

        def when(words, seconds, speed):
            if chosen.get(seconds) is None:
                return f'{words}: time not recorded'
            at = '' if chosen.get(speed) is None else f' at {_speed(chosen[speed])}'
            return f'{words} in {_seconds(chosen[seconds] - after_s)}{at}'
        if task == 'lane_end':
            lines.append(when('lane change starts', 'cross_s', 'cross_m_s'))
        else:
            if chosen.get('line_s') is not None:
                lines.append(when('at the line', 'line_s', 'line_m_s'))
            lines.append(when('at the merge point', 'cross_s', 'cross_m_s'))
    about = {'yield': 'task: yield at the ramp', 'lane_end': 'task: leave the lane that ends'}.get(
        task, 'task: not recorded' if task is None else f'task: {task}')
    if plan.get('target_lane'):
        about += f', into {plan["target_lane"]}'
    lines.append(about)
    extra = [x for x in (counts, f'shape: {chosen["shape"]}' if chosen and chosen.get('shape') else None) if x]
    if extra:
        lines.append('; '.join(extra))
    return lines


def _said(value, yes, no, unknown):
    return unknown if value is None else yes if value else no


def v05_words(plan):
    """The panel's lines for what v05's own record says at this decision (`plan.v05`). At a yield line that is its
    junction plan, whose `go_s` and `arrive_s` are to its stop line. At a lane end v05 has no such plan: the record
    says whether it asks for the change now (`committed`, `lane_request`: +1 left, -1 right, as the environment's
    lane mask counts), whether the environment's own check allows it (`mask_allows`) and its own gap test (`safe`)."""
    v05 = (plan or {}).get('v05')
    if plan is None:
        return ['no plan record now']
    if not v05:
        return ['not recorded']
    committed = v05.get('committed')
    if plan.get('task') == 'lane_end':
        lines = [_said(committed, 'asking for the lane change now', 'not asking for the change yet',
                       'state not recorded'),
                 "environment's check: " + _said(v05.get('mask_allows'), 'allowed now', 'not allowed now',
                                                 'not recorded'),
                 'its own gap test: ' + _said(v05.get('safe'), 'yes', 'no', 'not recorded')]
        asks = {0: 'its own lane', 1: 'the lane on its left', -1: 'the lane on its right'}.get(v05.get('lane_request'))
        if asks:
            lines.append(f'it asks for: {asks}')
        return lines
    lines = [_said(committed, 'committed: going', 'not committed: waiting', 'state not recorded')]
    parts = []
    if v05.get('go_s') is not None:
        parts.append(f'go in {_seconds(v05["go_s"])}')
    if v05.get('arrive_s') is not None:
        parts.append(f'arrive at the line in {_seconds(v05["arrive_s"])}')
    lines.append(', '.join(parts) if parts else 'go and arrival times: not recorded')
    lines.append('entry speed: not recorded' if v05.get('entry_m_s') is None
                 else f'entry at {_speed(v05["entry_m_s"])}')
    waited = v05.get('waited_for')
    if waited is None:
        lines.append('waiting for: not recorded')
    else:
        lines.append('waiting for: ' + (', '.join(str(w) for w in waited) if waited else 'nobody'))
    return lines


# --------------------------------------------------------------------------- drawing

_FONTS = {}


def font(size, bold=False):
    key = (round(size), bold)
    if key not in _FONTS:
        from PIL import ImageFont
        try:
            _FONTS[key] = ImageFont.truetype(str(FONT_DIR / ('segoeuib.ttf' if bold else 'segoeui.ttf')), key[0])
        except OSError:
            _FONTS[key] = ImageFont.load_default(size=key[0])
    return _FONTS[key]


def rgba(colour, alpha=255):
    c = colour.lstrip('#')
    return int(c[0:2], 16), int(c[2:4], 16), int(c[4:6], 16), int(alpha)


class Canvas:
    """A picture drawn at `SS` times its size and reduced at the end. Positions and sizes are given in the final
    picture's pixels. Every text drawn is kept in `said`, so a test can ask what a frame says."""

    def __init__(self, size=SIZE, scale=SS, memory=None):
        from PIL import Image, ImageDraw
        self.size, self.k = size, scale
        self.image = Image.new('RGB', (size[0] * scale, size[1] * scale), C['bg'])
        self.draw = ImageDraw.Draw(self.image, 'RGBA')
        self.said, self.taken = [], []
        self.memory = memory                            # a clip's frames share it: {label: (side, how far out)}

    def _points(self, points):
        return [(x * self.k, y * self.k) for x, y in points]

    def line(self, points, colour, width=1., alpha=255):
        if len(points) > 1:
            self.draw.line(self._points(points), fill=rgba(colour, alpha), width=max(1, round(width * self.k)),
                           joint='curve')

    def dashed(self, points, colour, width=1., dash=6., space=4., alpha=255):
        for piece in dashes(points, dash, space):
            self.line(piece, colour, width, alpha)

    def polygon(self, points, fill=None, outline=None, width=1., alpha=255):
        if len(points) > 2:
            self.draw.polygon(self._points(points), fill=rgba(fill, alpha) if fill else None)
            if outline:
                self.line(list(points) + [points[0]], outline, width)

    def circle(self, centre, radius, fill=None, outline=None, width=1., alpha=255):
        box = [(centre[0] - radius) * self.k, (centre[1] - radius) * self.k,
               (centre[0] + radius) * self.k, (centre[1] + radius) * self.k]
        self.draw.ellipse(box, fill=rgba(fill, alpha) if fill else None, outline=rgba(outline) if outline else None,
                          width=max(1, round(width * self.k)))

    def box(self, rect, fill=None, outline=None, width=1., radius=0., alpha=255):
        self.draw.rounded_rectangle([v * self.k for v in rect], radius=radius * self.k,
                                    fill=rgba(fill, alpha) if fill else None,
                                    outline=rgba(outline) if outline else None, width=max(1, round(width * self.k)))

    def text_width(self, text, size=15, bold=False):
        return font(size * self.k, bold).getlength(text) / self.k

    def fit(self, text, width, size=15, bold=False):
        """The text, cut with an ellipsis if it is wider than `width`."""
        if self.text_width(text, size, bold) <= width:
            return text
        while len(text) > 1 and self.text_width(text + '...', size, bold) > width:
            text = text[:-1]
        return text.rstrip(' ,;') + '...'

    def text(self, xy, text, size=15, bold=False, colour=None, anchor='la'):
        self.draw.text((xy[0] * self.k, xy[1] * self.k), text, font=font(size * self.k, bold),
                       fill=rgba(colour or C['text']), anchor=anchor)
        self.said.append(text)

    def free(self, rect, within):
        """Whether a box lies inside `within` and on nothing already there (a car, a label, the plan's path)."""
        if not (rect[0] >= within[0] and rect[1] >= within[1] and rect[2] <= within[2] and rect[3] <= within[3]):
            return False
        return not any(rect[0] < o[2] and o[0] < rect[2] and rect[1] < o[3] and o[1] < rect[3] for o in self.taken)

    def label(self, around, text, colour, within, size=13, bold=False, sides=('above', 'below', 'right', 'left'),
              backing=True, must=False):
        """Write a label beside the box `around` where it covers no car and no other label, trying each side in
        turn and then a little further out. A label that fits nowhere is left out unless it `must` be drawn. In a
        clip a label first tries the side it had in the frame before, so it does not hop about."""
        w, h = self.text_width(text, size, bold) + 8, size + 7
        cx, cy = (around[0] + around[2]) / 2, (around[1] + around[3]) / 2

        def at(side, away):
            x, y = {'above': (cx - w / 2, around[1] - away - h), 'below': (cx - w / 2, around[3] + away),
                    'right': (around[2] + away, cy - h / 2), 'left': (around[0] - away - w, cy - h / 2)}[side]
            return x, y, x + w, y + h

        tries = [(side, away) for away in (4, 14, 26, 40) for side in sides]
        before = (self.memory or {}).get(text)
        if before in tries:
            tries.insert(0, before)
        for side, away in tries:
            rect = at(side, away)
            if self.free(rect, within):
                if away > 14:                           # far from what it names: a thin line back to it
                    near = (min(max(cx, rect[0]), rect[2]), min(max(cy, rect[1]), rect[3]))
                    self.line([near, (cx, cy)], colour, 1., alpha=150)
                if self.memory is not None:
                    self.memory[text] = (side, away)
                return self._label(rect, text, colour, size, bold, backing)
        if must:
            first = at(*tries[0])
            x = min(max(first[0], within[0]), within[2] - w)
            y = min(max(first[1], within[1]), within[3] - h)
            return self._label((x, y, x + w, y + h), text, colour, size, bold, backing)
        return None

    def _label(self, rect, text, colour, size, bold, backing):
        if backing:
            self.box(rect, fill=C['ink'], radius=4, alpha=190)
        self.text((rect[0] + 4, rect[1] + 2), text, size, bold, colour)
        self.taken.append(rect)
        return rect

    def finish(self):
        from PIL import Image
        return self.image.resize(self.size, Image.LANCZOS) if self.k != 1 else self.image


class Camera:
    """SUMO's coordinates to the picture's. `heading_deg` (SUMO's degrees) points right on the picture and the
    driver's left points up. SUMO's y runs north and the picture's y runs down, so this is a turn and never a
    mirror: with a heading of 90 (east) north is up."""

    def __init__(self, centre, heading_deg, px_per_m, anchor):
        self.centre, self.heading_deg, self.scale, self.anchor = centre, heading_deg, px_per_m, anchor
        self.d = heading_vector(heading_deg)
        self.n = (-self.d[1], self.d[0])               # the left of the heading

    def __call__(self, x, y):
        dx, dy = x - self.centre[0], y - self.centre[1]
        return (self.anchor[0] + (dx * self.d[0] + dy * self.d[1]) * self.scale,
                self.anchor[1] - (dx * self.n[0] + dy * self.n[1]) * self.scale)

    def north(self):
        """The direction of north on the picture (unit vector, y down)."""
        return self.d[1], -self.n[1]


def camera_for(record, lanes, t, car=None, center=None, span_m=SPAN_M, rotate=None, size=SIZE):
    """The camera of a frame: a fixed window (`center`, with north up unless `rotate` names the heading that points
    right), or one that follows `car` with the car's smoothed heading pointing right."""
    scale = size[0] / span_m
    if center is not None:
        return Camera(tuple(center), 90. if rotate is None else rotate, scale, (size[0] / 2, (TOP + BOTTOM) / 2))
    times, cars = record.track(car)
    if not times:
        raise ValueError(f'{car} is in no frame of the record')
    i = min(range(len(times)), key=lambda j: abs(times[j] - t))
    me = cars[i]
    heading = rotate if rotate is not None else smooth_heading(record, car, times[i], lanes)
    if heading is None:
        heading = 90.
    fx, fy = heading_vector(heading_of(me, lanes) if heading_of(me, lanes) is not None else heading)
    centre = (me['x'] - fx * me['length'] / 2, me['y'] - fy * me['length'] / 2)
    return Camera(centre, heading, scale, (size[0] * ANCHOR[0], TOP + (BOTTOM - TOP) * ANCHOR[1]))


def _bounds(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return min(xs), min(ys), max(xs), max(ys)


def _seen(points, within, margin=0.):
    b = _bounds(points)
    return b[2] >= within[0] - margin and b[0] <= within[2] + margin and b[3] >= within[1] - margin \
        and b[1] <= within[3] + margin


def _band(points, half_m):
    """The two edges of a strip `half_m` either side of places that carry their own direction."""
    left = [(p[0] - p[3] * half_m, p[1] + p[2] * half_m) for p in points]
    right = [(p[0] + p[3] * half_m, p[1] - p[2] * half_m) for p in points]
    return left, right


def _along(path, a, b, lanes, every_m=1.):
    """Places along a path from `a` to `b` metres."""
    if b <= a:
        return []
    n = max(1, int(math.ceil((b - a) / every_m)))
    found = [path_point(path, a + (b - a) * i / n, lanes) for i in range(n + 1)]
    return [p for p in found if p is not None]


def draw_road(canvas, camera, lanes, within):
    shown = []
    for lane_id, lane in lanes.items():
        points = [camera(x, y) for x, y in lane['shape']]
        if len(points) > 1 and _seen(points, within, 60.):
            shown.append((lane_id, lane, points))
    for colour, extra in ((C['edge'], 3.), (C['road'], .6)):
        for _, lane, points in shown:
            width = lane['width'] * camera.scale + extra
            canvas.line(points, colour, width)
            for end in (points[0], points[-1]):        # Pillow ends a line square: round it so lanes join
                canvas.circle(end, width / 2, fill=colour)
    for _, lane, _ in shown:
        if lane['index'] < lane['beside'] - 1:         # the line between this lane and the one on its left
            edge = offset_line(lane['shape'], lane['width'] / 2)
            for piece in dashes(edge, LANE_DASH_M, LANE_SPACE_M):
                canvas.line([camera(x, y) for x, y in piece], C['lane'], 1.3)


def draw_gap(canvas, camera, lanes, plan, found, within, notes):
    """The green box of the plan's gap, between its two cars where they are now."""
    if not found or found['path'] is None:
        return
    a, b, path = found['a'], found['b'], found['path']
    open_end = None
    if a is None:
        a, open_end = b - OPEN_END_M, 'behind'
    elif b is None:
        b, open_end = a + OPEN_END_M, 'ahead'
    places = _along(path, a, b, lanes)
    if len(places) < 2:
        return
    lane = lanes.get(plan.get('target_lane')) or lanes.get(path[0][0])
    half = lane['width'] / 2 - .25
    left, right = _band(places, half)
    left, right = [camera(*p) for p in left], [camera(*p) for p in right]
    if not _seen(left + right, within):
        return
    canvas.polygon(left + right[::-1], fill=C['gap'], alpha=62)
    for side in (left, right):
        canvas.dashed(side, C['gap'], 2., 7., 4.)
    if open_end != 'behind':
        canvas.dashed([left[0], right[0]], C['gap'], 2., 7., 4.)
    if open_end != 'ahead':
        canvas.dashed([left[-1], right[-1]], C['gap'], 2., 7., 4.)
    last = None
    for l, r in zip(left, right):                       # no car's name is written inside the gap
        spot = ((l[0] + r[0]) / 2, (l[1] + r[1]) / 2)
        seen = within[0] <= spot[0] <= within[2] and within[1] <= spot[1] <= within[3]
        if seen and (last is None or math.dist(spot, last) >= 12.):
            canvas.taken.append((spot[0] - 9, spot[1] - 9, spot[0] + 9, spot[1] + 9))
            last = spot
    words = 'target gap' if found['length_m'] is None else f'target gap {found["length_m"]:.1f} m'
    if open_end:
        words = f'target gap: no car {open_end}'
    notes.append((0, _bounds(left + right), words, C['gap'], True, ('above', 'below')))


def draw_predictions(canvas, camera, record, lanes, frame, t, within):
    """Each seen human car's predicted next 5 s: a thin unbroken line that fades, in a colour nothing else on the
    road has (lane markings are grey dashes), and at its end the band as a faint stroke between two ticks."""
    predict = record.predict(t)
    if predict is None:
        return []
    drawn = []
    for car in predict.get('seen') or sorted((predict.get('paths') or {})):
        if car not in frame['cars']:
            continue
        points, low, high = predicted(predict, car, t, record, lanes)
        if len(points) < 2:
            continue
        drawn.append(car)
        line = [camera(p[0], p[1]) for p in points]
        for a, b, p in zip(line, line[1:], points):
            canvas.line([a, b], C['predict'], 1.8, alpha=55 + 185 * (1. - p[4] / PATH_AHEAD_S))
        if low is not None and high is not None:
            for end in (low, high):                    # a tick across the lane at each end of the band
                l, r = _band([end], 1.1)
                canvas.line([camera(*l[0]), camera(*r[0])], C['predict'], 1.6, alpha=200)
            l, r = _band([low, high], .55)
            canvas.polygon([camera(*l[0]), camera(*l[1]), camera(*r[1]), camera(*r[0])], fill=C['predict'], alpha=70)
    return drawn


def draw_plan(canvas, camera, record, lanes, plan, t, mode, within, notes):
    """The planner's path for the followed car. Watch mode: a dashed blue outline, marked as not driven."""
    if plan is None:
        return
    own, _ = plan_chains(plan)
    task, chosen = plan.get('task'), plan.get('chosen') or {}

    def ring(at, words):
        spot = camera(at[0], at[1])
        if _seen([spot], within):
            canvas.circle(spot, 5.5, fill=C['text'], outline=C['plan'], width=2.)
            notes.append((3, (spot[0] - 7, spot[1] - 7, spot[0] + 7, spot[1] + 7), words, C['muted'], False,
                          ('below', 'above', 'right')))

    on = None if plan.get('stop_line_m') is None else path_lane(own, plan['stop_line_m'])
    at = None if on is None else lane_point(lanes, *on)
    if at is not None:                                  # a bar across the lane the stop line is on
        l, r = _band([at], lanes[on[0]]['width'] / 2)
        ends = [camera(*l[0]), camera(*r[0])]
        if _seen(ends, within):
            canvas.line(ends, C['text'], 2.5)
            notes.append((3, _bounds(ends), 'stop line', C['muted'], False, ('below', 'above', 'right')))
    places = planned(plan, t, lanes)
    if len(places) > 1:
        left, right = _band(places, record.car_width_m / 2)
        left, right = [camera(*p) for p in left], [camera(*p) for p in right]
        centre = [camera(p[0], p[1]) for p in places]
        if mode == 'watch':
            canvas.polygon(left + right[::-1], fill=C['plan'], alpha=58)
            for side in (left, right):
                canvas.dashed(side, C['plan'], 2.2, 9., 5.)
        else:
            canvas.polygon(left + right[::-1], fill=C['plan'], alpha=150)
            canvas.line(centre, C['plan_text'], 2.4)
        for place, l, r in zip(places, left, right):   # a bar across the path at each whole second of the plan
            if abs(place[4] - round(place[4])) < 1e-6 and place[4] > 0:
                canvas.line([l, r], C['plan_text'], 1.6)
        last = None
        for spot in centre:                             # labels keep off the path
            inside = within[0] <= spot[0] <= within[2] and within[1] <= spot[1] <= within[3]
            if inside and (last is None or math.dist(spot, last) >= 10.):
                canvas.taken.append((spot[0] - 8, spot[1] - 8, spot[0] + 8, spot[1] + 8))
                last = spot
        if mode == 'watch':
            clear = [q for q in centre
                     if within[0] + 80 <= q[0] <= within[2] - 80 and within[1] + 30 <= q[1] <= within[3] - 30]
            if clear:
                spot = clear[min(len(clear) - 1, len(clear) * 2 // 5)]
                notes.append((0, (spot[0] - 10, spot[1] - 10, spot[0] + 10, spot[1] + 10), NOT_DRIVEN, C['plan_text'],
                              True, ('below', 'above')))
    # The point the plan is made for. A yield plan crosses at the merge point, so one ring marks both.
    times, travelled, _ = profile_of(plan)
    after = t - plan['t']

    def planned_at(at_s):
        along = interpolate(times, travelled, at_s)
        return None if along is None or at_s < after else plan_point(plan, along, at_s, lanes)

    point = None if plan.get('to_point_m') is None else path_point(own, plan['to_point_m'], lanes)
    if task == 'lane_end':
        if point is not None:                           # named only where the record itself shows what it is
            ends_here = own and abs(plan['to_point_m'] - (own[-1][1] + own[-1][2])) <= .5
            ring(point, 'lane ends' if ends_here else 'to_point_m')
        if chosen.get('lane_change_s') is not None:
            for at_s, words in ((chosen['lane_change_s'], 'lane change starts'),
                                (chosen['lane_change_s'] + LANE_CHANGE_S, 'lane change ends')):
                at = planned_at(at_s)
                if at is not None:
                    ring(at, words)
    elif point is not None:
        ring(point, 'merge point')
    elif chosen.get('cross_s') is not None and planned_at(chosen['cross_s']) is not None:
        ring(planned_at(chosen['cross_s']), 'planned crossing')


def draw_driven(canvas, camera, record, car, t, within):
    """What the car did: a solid line where it has been and dots where it went next."""
    times, cars = record.track(car)
    lo, hi = bisect_left(times, t - TRAIL_S - 1e-6), bisect_right(times, t + 1e-6)
    canvas.line([camera(c['x'], c['y']) for c in cars[lo:hi]], C['followed'], 3.)
    for i in range(1, round(record.horizon_s / NEXT_EVERY_S) + 1):
        later = record.car_at(car, t + i * NEXT_EVERY_S)
        if later is None:
            continue
        spot = camera(later['x'], later['y'])
        if within[0] <= spot[0] <= within[2] and within[1] <= spot[1] <= within[3]:
            canvas.circle(spot, 3.2 if i % 2 == 0 else 2.2, fill=C['followed'])


def draw_cars(canvas, camera, record, lanes, frame, followed, within):
    """Every car as a box; returns each drawn car's box on the picture."""
    boxes = {}
    for car, c in sorted(frame['cars'].items(), key=lambda item: (item[0] == followed, item[1]['ours'])):
        angle = heading_of(c, lanes)
        if angle is None:
            continue
        corners = [camera(*p) for p in car_corners(c['x'], c['y'], angle, c['length'], record.car_width_m)]
        if not _seen(corners, within):
            continue
        colour = C['followed'] if car == followed else C['ours'] if c['ours'] else C['human']
        canvas.polygon(corners, fill=colour, outline=C['text'] if car == followed else C['ink'], width=1.4)
        fr, fl, rl, rr = corners                        # a dark band behind the front shows which way it points
        glass = [(fr[0] + (rr[0] - fr[0]) * f + (fl[0] - fr[0]) * g, fr[1] + (rr[1] - fr[1]) * f + (fl[1] - fr[1]) * g)
                 for f, g in ((.2, .14), (.2, .86), (.36, .86), (.36, .14))]
        canvas.polygon(glass, fill=C['ink'], alpha=150)
        boxes[car] = _bounds(corners)
        canvas.taken.append(boxes[car])
    return boxes


def _centre(box):
    return (box[0] + box[2]) / 2, (box[1] + box[3]) / 2


def _toward(a, b, start, end):
    """Two points on the way from a to b, `start` and `end` from a, and the direction."""
    span = math.dist(a, b) or 1.
    u = ((b[0] - a[0]) / span, (b[1] - a[1]) / span)
    return (a[0] + u[0] * start, a[1] + u[1] * start), (a[0] + u[0] * end, a[1] + u[1] * end), u


def _arrow(canvas, tip, u, colour, alpha=255):
    canvas.polygon([tip, (tip[0] - u[0] * 8 - u[1] * 4, tip[1] - u[1] * 8 + u[0] * 4),
                    (tip[0] - u[0] * 8 + u[1] * 4, tip[1] - u[1] * 8 - u[0] * 4)], fill=colour, alpha=alpha)


def draw_messages(canvas, record, t, spots, within):
    """Radio messages. `spots` is every car's middle on the picture, also of cars outside it.
    - A message sent for the first time in the last second is a pulse: a dashed arc from its sender to its receiver
      with the kind in capitals. An arc bends to the left of its own direction, so a question and its answer do
      not lie on each other; several messages one way in that second share one arc and one tag. The driver's
      repeats of a message are not drawn.
    - A call that is agreed and still being confirmed is one thin quiet line between its two cars, marked "agreed".
    - Where the other car is outside the picture there is no line across the frame: a short stub points to it from
      the car that is in the picture, and the tag names it."""
    named, tags = [], []

    def inside(spot, edge=18.):
        """Whether a car is in the picture: its middle may be `edge` outside, where half of it still shows."""
        if spot is None:
            return False
        return within[0] - edge <= spot[0] <= within[2] + edge and within[1] - edge <= spot[1] <= within[3] + edge

    def beside(start, end, u, w):
        """Places for a stub's tag: past its end, stacked above and below that, then beside the car."""
        x, y = end[0] + u[0] * (w / 2 + 8), end[1] + u[1] * 16
        return [(x, y)] + [(x, y + step) for step in (24, -24, 48, -48, 72, -72)] + [
            (start[0] - u[1] * 24, start[1] + u[0] * 24), (start[0] + u[1] * 24, start[1] - u[0] * 24)]

    def kinds(sent):
        return ', '.join(dict.fromkeys(kind for kind, *_ in sent))

    for asker, helper, _ in record.agreed(t):
        a, b = spots.get(asker), spots.get(helper)
        if a is None or b is None or not (inside(a) or inside(b)):
            continue
        if inside(a) and inside(b):
            canvas.line([a, b], C['ours'], 1.2, alpha=150)
            middle = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            places = [middle, (middle[0], middle[1] - 16), (middle[0], middle[1] + 16), (middle[0] + 40, middle[1])]
            tags.append(('agreed', places, False))
        else:
            here, there, name = (a, b, helper) if inside(a) else (b, a, asker)
            start, end, u = _toward(here, there, 12, STUB_PX)
            canvas.line([start, end], C['ours'], 1.2, alpha=150)
            words = f'agreed with {name}'
            tags.append((words, beside(start, end, u, canvas.text_width(words, 11) + 10), False))
        named += [asker, helper]
    arcs, stubs, rings = {}, {}, {}                     # this second's first messages, by the line they share
    for message in record.pulses(t):
        sender, to = message.get('from'), message.get('to')
        a = spots.get(sender)
        if a is None:                                   # a sender that is in no frame now: nothing to draw from
            continue
        sent = (str(message.get('what') or 'message').upper(), (t - message['t']) / MSG_S)
        names = [n for n in (to if isinstance(to, (list, tuple)) else [to]) if n is not None]
        if inside(a) and not names:                     # sent to every car
            rings.setdefault((sender, None), []).append(sent)
        for name in names:
            b = spots.get(name)
            if inside(a) and inside(b):
                arcs.setdefault((sender, name), []).append(sent)
            elif inside(a) and b is None:               # to a car that is not on the road
                rings.setdefault((sender, name), []).append(sent)
            elif inside(a):                             # to a car outside the picture
                stubs.setdefault((sender, name), []).append(sent + ('to',))
            elif inside(b):                             # from a car outside the picture
                stubs.setdefault((name, sender), []).append(sent + ('from',))
    for (sender, name), sent in arcs.items():
        a, b = spots[sender], spots[name]
        span = math.dist(a, b) or 1.
        lift = min(64., 18. + .16 * span)               # how far the arc stands off the straight line
        control = ((a[0] + b[0]) / 2 + (b[1] - a[1]) / span * lift * 2,
                   (a[1] + b[1]) / 2 - (b[0] - a[0]) / span * lift * 2)
        curve = [((1 - s) ** 2 * a[0] + 2 * s * (1 - s) * control[0] + s * s * b[0],
                  (1 - s) ** 2 * a[1] + 2 * s * (1 - s) * control[1] + s * s * b[1])
                 for s in (i / 40 for i in range(41))]
        canvas.dashed(curve, C['message'], 1.8, 7., 5., alpha=255 * (1. - .6 * min(age for _, age in sent)))
        for _, age in sent:
            canvas.circle(curve[min(40, int(80 * age))], 3.5, fill=C['message'])     # the pulse, on its way over
        _arrow(canvas, curve[37], _toward(curve[34], curve[37], 0, 1)[2], C['message'])
        tags.append((kinds(sent), [q for _, q in sorted((abs(i - 20), q) for i, q in enumerate(curve))], True))
        named += [sender, name]
    for (here, other), sent in stubs.items():
        start, end, u = _toward(spots[here], spots[other], 14, STUB_PX)
        canvas.dashed([start, end], C['message'], 1.8, 7., 5., alpha=255 * (1. - .6 * min(x[1] for x in sent)))
        ways = {x[2] for x in sent}
        if 'to' in ways:
            _arrow(canvas, end, u, C['message'])
        if 'from' in ways:
            _arrow(canvas, start, (-u[0], -u[1]), C['message'])
        words = f'{kinds(sent)} {ways.pop() if len(ways) == 1 else "with"} {other}'
        tags.append((words, beside(start, end, u, canvas.text_width(words, 13, True) + 14), True))
        named += [here, other]
    for (sender, name), sent in rings.items():
        a = spots[sender]
        canvas.circle(a, 16 + 14 * min(age for _, age in sent), outline=C['message'], width=1.6)
        words = kinds(sent) + (f' to {name}' if name else '')
        places = [(a[0], a[1] - 44), (a[0], a[1] + 44), (a[0] - 70, a[1] - 44), (a[0] + 70, a[1] - 44)]
        tags.append((words, places, True))
        named.append(sender)
    room = (within[0] + 4, within[1] + 4, within[2] - 4, within[3] - 4)
    for words, places, loud in sorted(tags, key=lambda tag: not tag[2]):    # after every line, the loud ones first
        size = 13 if loud else 11
        w = canvas.text_width(words, size, loud) + (14 if loud else 10)
        h = 11 if loud else 9
        rects = [(x - w / 2, y - h, x + w / 2, y + h) for x, y in places]
        rect = next((r for r in rects if canvas.free(r, room)), None)
        if rect is None:
            continue
        if loud:
            canvas.box(rect, fill=C['ink'], outline=C['message'], width=1.5, radius=8)
        else:
            canvas.box(rect, fill=C['ink'], radius=5, alpha=200)
        canvas.text(((rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2 - 1), words, size, loud,
                    C['message'] if loud else C['ours'], anchor='mm')
        canvas.taken.append(rect)
    return named


def draw_marks(canvas, camera, within):
    """A 20 m scale and which way north is."""
    x, y = within[0] + 20, within[3] - 16
    canvas.line([(x, y), (x + 20 * camera.scale, y)], C['muted'], 2.)
    for end in (x, x + 20 * camera.scale):
        canvas.line([(end, y - 4), (end, y + 4)], C['muted'], 2.)
    canvas.text((x + 20 * camera.scale + 8, y), '20 m', 12, colour=C['muted'], anchor='lm')
    nx, ny = camera.north()
    cx, cy = x + 20 * camera.scale + 70, y - 6
    tip, tail = (cx + nx * 13, cy + ny * 13), (cx - nx * 13, cy - ny * 13)
    canvas.line([tail, tip], C['muted'], 2.)
    canvas.polygon([tip, (tip[0] - nx * 7 - ny * 4, tip[1] - ny * 7 + nx * 4),
                    (tip[0] - nx * 7 + ny * 4, tip[1] - ny * 7 - nx * 4)], fill=C['muted'])
    canvas.text((cx + 20, y), 'N', 12, True, C['muted'], anchor='lm')


def draw_panel(canvas, frame, followed, plan, mode, t):
    w = canvas.size[0]
    canvas.box((0, 0, w, TOP), fill=C['panel'])
    canvas.line([(0, TOP), (w, TOP)], C['rule'], 1.5)
    columns = (24, 348, 818)
    for x in columns[1:]:
        canvas.line([(x - 18, 14), (x - 18, TOP - 14)], C['rule'], 1.)
    canvas.text((columns[0], 12), 'PLANNER SCREEN', 12, True, C['muted'])
    canvas.text((columns[0], 28), f't = {frame["t"]:.1f} s', 30, True)
    me = frame['cars'].get(followed) if followed else None
    if followed is None:
        canvas.text((columns[0], 76), 'fixed window, no car followed', 15, colour=C['muted'])
    elif me is None:
        canvas.text((columns[0], 76), followed, 18, True, C['followed'])
        canvas.text((columns[0], 102), 'not on the road at this time', 15, colour=C['muted'])
    else:
        canvas.text((columns[0], 74), followed, 18, True, C['followed'])
        canvas.text((columns[0], 98), f'{me["speed"] * MPH:.1f} mph', 20, True)
        canvas.text((columns[0] + canvas.text_width(f'{me["speed"] * MPH:.1f} mph', 20, True) + 10, 103),
                    f'{me["speed"]:.2f} m/s', 15, colour=C['muted'])
        canvas.text((columns[0], 126), canvas.fit(f'on {me["lane"]} at {me["pos"]:.1f} m', 290, 13), 13,
                    colour=C['muted'])
    x = columns[1]
    canvas.text((x, 12), 'THE PLANNER', 12, True, C['plan_text'])
    if mode == 'watch':
        canvas.text((x + canvas.text_width('THE PLANNER', 12, True) + 10, 12), NOT_DRIVEN, 12, True, C['plan_text'])
    words = plan_words(plan, max(0., t - plan['t']) if plan else 0.) if followed else ['no car followed']
    for i, line in enumerate(words[:5]):
        refused = plan is not None and not plan.get('chosen') and i < 2
        canvas.text((x, 32 + 23 * i), canvas.fit(line, columns[2] - x - 36, 17 if i == 0 else 15, i == 0),
                    17 if i == 0 else 15, i == 0, C['refused'] if refused else C['text'] if i < 2 else C['muted'])
    x = columns[2]
    canvas.text((x, 12), 'v05, THE DRIVER THAT DRIVES THE CAR', 12, True, C['followed'])
    words = v05_words(plan) if followed else ['no car followed']
    for i, line in enumerate(words[:5]):
        canvas.text((x, 32 + 23 * i), canvas.fit(line, w - x - 24, 17 if i == 0 else 15, i == 0),
                    17 if i == 0 else 15, i == 0, C['text'] if i < 2 else C['muted'])


def draw_key(canvas, mode):
    w, h = canvas.size
    canvas.box((0, BOTTOM, w, h), fill=C['panel'])
    canvas.line([(0, BOTTOM), (w, BOTTOM)], C['rule'], 1.5)
    rows = (BOTTOM + 18, BOTTOM + 42)
    plan_key = NOT_DRIVEN if mode == 'watch' else 'the plan the car follows'
    items = (('human', 'human car, its next 5 s predicted'), ('ours', 'our car'), ('followed', 'the followed car'),
             ('gap', "the plan's gap, measured now"), ('trail', 'driven: where the car has been'),
             ('next', 'driven: where it went next'), ('plan', plan_key), ('message', 'radio message, sent once'))
    for i, (what, words) in enumerate(items):
        x, y = 24 + (i % 4) * 310, rows[i // 4]
        if what in ('human', 'ours', 'followed'):
            canvas.box((x, y - 6, x + 26, y + 6), fill=C[what], radius=2)
            if what == 'human':
                canvas.line([(x + 30, y), (x + 56, y)], C['predict'], 1.8)
        elif what == 'gap':
            canvas.box((x, y - 7, x + 44, y + 7), fill=C['gap'], alpha=62)
            canvas.box((x, y - 7, x + 44, y + 7), outline=C['gap'], width=1.5)
        elif what == 'trail':
            canvas.line([(x, y), (x + 44, y)], C['followed'], 3.)
        elif what == 'next':
            for k in range(5):
                canvas.circle((x + 4 + k * 10, y), 2.6, fill=C['followed'])
        elif what == 'plan':
            canvas.box((x, y - 6, x + 44, y + 6), fill=C['plan'], alpha=58 if mode == 'watch' else 150)
            for yy in (y - 6, y + 6):
                (canvas.dashed if mode == 'watch' else canvas.line)([(x, yy), (x + 44, yy)], C['plan'], 2.)
        else:
            canvas.dashed([(x, y), (x + 44, y)], C['message'], 1.8, 6., 4.)
        canvas.text((x + 62, y), words, 13, colour=C['plan_text'] if what == 'plan' else C['muted'], anchor='lm')
    canvas.text((24, h - 15), WATCH_LABEL if mode == 'watch' else DRIVE_LABEL, 14, colour=C['text'], anchor='lm')


def render_frame(record, lanes, t, car=None, center=None, span_m=SPAN_M, rotate=None, mode='watch', memory=None):
    """One frame of the planner screen at time `t`: (picture, facts). `facts` holds what the frame says and the
    numbers it shows: `said` (every text drawn), `t`, `gap_m`, `plan_t`, `predicted` (cars with a drawn path).
    `memory` is a dict a clip hands to each of its frames in turn, so labels keep their side from frame to frame."""
    if mode not in MODES:
        raise ValueError(f'mode {mode!r} is not one of {MODES}')
    if car is None and center is None:
        raise ValueError('Give a car to follow or the centre of a fixed window')
    frame = record.frame(t)
    now = frame['t']
    canvas = Canvas(memory=memory)
    within = (0., float(TOP), float(SIZE[0]), float(BOTTOM))
    camera = camera_for(record, lanes, now, car, center, span_m, rotate)
    plan = record.plan(car, now) if car else None
    predict = record.predict(now)
    notes = []                                          # labels, placed after everything they must not cover
    draw_road(canvas, camera, lanes, within)
    found = None
    if plan and plan.get('chosen'):
        found = gap_now(frame['cars'], plan['chosen'].get('front'), plan['chosen'].get('rear'), plan, predict, lanes)
        draw_gap(canvas, camera, lanes, plan, found, within, notes)
    drawn = draw_predictions(canvas, camera, record, lanes, frame, now, within)
    draw_plan(canvas, camera, record, lanes, plan, now, mode, within, notes)
    if car:
        draw_driven(canvas, camera, record, car, now, within)
    boxes = draw_cars(canvas, camera, record, lanes, frame, car, within)
    chosen = (plan or {}).get('chosen') or {}
    ends = [boxes[name] for name in (chosen.get('rear'), chosen.get('front')) if name in boxes]
    for box in ends:                                    # the two cars of the plan's gap
        canvas.box((box[0] - 3, box[1] - 3, box[2] + 3, box[3] + 3), outline=C['gap'], width=1.6, radius=4)
    if found is not None and found['path'] is None and ends:
        notes.append((0, ends[0], 'target gap: length not measured', C['gap'], True, ('above', 'below')))
    tag = (16, TOP + 12, 36 + canvas.text_width(FIXTURE_LABEL, 15, True), TOP + 40)
    if record.fixture:
        canvas.taken.append(tag)
    spots = {}
    for name, c in frame['cars'].items():
        fx, fy = heading_vector(heading_of(c, lanes) or 0.)
        spots[name] = camera(c['x'] - fx * c['length'] / 2, c['y'] - fy * c['length'] / 2)
    talking = draw_messages(canvas, record, now, spots, within)
    if plan is not None and not chosen and car in boxes:
        notes.append((0, boxes[car], 'no plan passes', C['refused'], True, ('below', 'above')))
    first = [car, chosen.get('front'), chosen.get('rear')] + talking
    for name in boxes:                                  # the followed car and the cars the plan names come first
        colour = C['followed'] if name == car else C['ours'] if frame['cars'][name]['ours'] else C['text']
        rank = 1 if name == car else 2 if name in first else 4 if name in drawn else 5
        notes.append((rank, boxes[name], name, colour, name == car, ('above', 'below', 'right', 'left')))
    for rank, around, words, colour, must, sides in sorted(notes, key=lambda n: (n[0], n[2])):
        canvas.label(around, words, colour, within, 14 if rank == 0 else 12, must, sides, must=must)
    draw_marks(canvas, camera, within)
    if record.fixture:
        canvas.box(tag, fill=C['warn'], radius=5)
        canvas.text((tag[0] + 10, (tag[1] + tag[3]) / 2), FIXTURE_LABEL, 15, True, C['ink'], anchor='lm')
    draw_panel(canvas, frame, car, plan, mode, now)
    draw_key(canvas, mode)
    facts = dict(t=now, said=canvas.said, gap_m=found['length_m'] if found else None,
                 plan_t=plan['t'] if plan else None, predicted=drawn, heading_deg=round(camera.heading_deg, 2))
    return canvas.finish(), facts


# --------------------------------------------------------------------------- files

def find_ffmpeg(given=None):
    """The ffmpeg to encode with, or None. As experiments/hivemind_film.py takes it: the one named, else `ffmpeg`
    on the path; then the copy the repository's other scripts use, looked for in this checkout and the ones above
    it (a worktree lies under the main checkout's outputs folder)."""
    if given:
        return shutil.which(str(given)) or (str(given) if Path(str(given)).is_file() else None)
    if shutil.which('ffmpeg'):
        return shutil.which('ffmpeg')
    for base in (ROOT, *ROOT.parents[:3]):
        if (base / REPO_FFMPEG).is_file():
            return str(base / REPO_FFMPEG)
    return None


def load(episode):
    episode = Path(episode)
    for name in (RECORD, NETWORK):
        if not (episode / name).is_file():
            raise SystemExit(f'{episode / name} is missing: the view reads {RECORD} and {NETWORK} of one episode '
                             'folder')
    return Record.read(episode / RECORD), load_lanes(episode / NETWORK)


def render_stills(record, lanes, times, out, name, **view):
    """PNG stills at the given times. Returns [(file, facts)]."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    made = []
    for t in times:
        picture, facts = render_frame(record, lanes, t, **view)
        if abs(facts['t'] - t) > DT / 2 + 1e-6:
            print(f'no frame at {t:g} s: the nearest, {facts["t"]:g} s, is drawn')
        path = out / f'{name}-t{facts["t"]:07.1f}.png'
        picture.save(path)
        made.append((path, facts))
    return made


def render_clip(record, lanes, start, end, out, name, ffmpeg=None, **view):
    """An MP4 at 10 fps of every frame from `start` to `end`. Returns (file or None, frames folder, frames): with
    no ffmpeg the frames are still written and the file is None."""
    out = Path(out)
    frames_dir = out / f'{name}-frames'
    if frames_dir.exists():
        raise SystemExit(f'{frames_dir} exists: a clip is put together in a new folder')
    times = [t for t in record.times if start - 1e-6 <= t <= end + 1e-6]
    if not times:
        raise SystemExit(f'The record has no frame between {start:g} and {end:g} s')
    frames_dir.mkdir(parents=True)
    memory = {}
    for index, t in enumerate(times):
        render_frame(record, lanes, t, memory=memory, **view)[0].save(frames_dir / f'{index:05d}.png')
    found = find_ffmpeg(ffmpeg)
    if found is None:
        return None, frames_dir, len(times)
    video = out / f'{name}.mp4'
    done = subprocess.run([found, '-hide_banner', '-loglevel', 'error', '-n', '-framerate', str(FPS), '-i',
                           str(frames_dir / '%05d.png'), '-c:v', 'libx264', '-preset', 'medium', '-crf', '18',
                           '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(video)],
                          capture_output=True, text=True, timeout=900)
    if done.returncode != 0:
        raise SystemExit(done.stderr[-2000:])
    return video, frames_dir, len(times)


# --------------------------------------------------------------------------- a fixture to check the drawing with

FIXTURE_NOTE = ('FAKE. Positions are a saved probe run (room.jsonl, every 0.5 s) drawn out to 0.1 s; the angles, the '
                'predictions, the plan and the messages are made up to check the drawing. Not a planner result.')


def _chain(lanes, order):
    """Lane ids in driving order with the junction lanes SUMO's links name put back between them. It stops where
    two lanes do not connect (the car changed lane there)."""
    out = [order[0]]
    for wanted in order[1:]:
        if wanted == out[-1]:
            continue
        reach, trail = [(out[-1], [])], None
        for _ in range(4):
            further = []
            for lane_id, way in reach:
                for to, via in (lanes.get(lane_id) or dict(follows=[]))['follows']:
                    step = via or to
                    if step == wanted:
                        trail = way + [step]
                        break
                    further.append((step, way + [step]))
                if trail:
                    break
            if trail:
                break
            reach = further
        if trail is None:
            break
        out += trail
    return out


def _path(lanes, order, pos):
    path, start = [], -pos
    for lane_id in _chain(lanes, order):
        path.append([lane_id, round(start, 2), round(lanes[lane_id]['length'], 2)])
        start += lanes[lane_id]['length']
    return path


def fixture_from_room(source, out, agent=None):
    """Write a FAKE planner record into `out` from a saved probe run in `source` (its `room.jsonl` and
    `network.net.xml`; see experiments/hivemind_room.Probe._snapshot), so the drawing can be checked on real road
    geometry without a simulator. Real: where the cars were every 0.5 s, and the ramp car's own notes. Made up:
    the frames between (straight lines), the angles (direction of motion), each human car's band (its speed held,
    15% either side), the plan (a 1 m/s2 run to 20 m/s, between the stream cars either side of its crossing, with
    two seconds of "no plan passes") and the messages (every 4 s). The `head` line carries `fixture: true` and every
    frame drawn from it says "FIXTURE: not a planner result". Returns the record's path."""
    source, out = Path(source), Path(out)
    if out.resolve() == source.resolve() or source.resolve() in out.resolve().parents:
        raise SystemExit('A fixture is never written into the saved run it is made from')
    ticks, notes = [], {}
    with open(source / 'room.jsonl', encoding='utf-8') as handle:
        for line in handle:
            row = json.loads(line)
            if row['kind'] == 'tick':
                ticks.append(row)
            elif row['kind'] == 'car' and 'ramp' in row:
                notes[(row['t'], row['agent'])] = row['ramp']
    ticks.sort(key=lambda r: r['t'])
    out.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source / NETWORK, out / NETWORK)
    lanes = load_lanes(out / NETWORK)
    if agent is None:                                   # the ramp car with the most notes
        counts = {}
        for _, name in notes:
            counts[name] = counts.get(name, 0) + 1
        agent = max(sorted(counts), key=counts.get) if counts else None
    where = {}                                          # car -> [(tick index, row)]
    for i, tick in enumerate(ticks):
        for car, row in tick['cars'].items():
            where.setdefault(car, []).append((i, row))
    angles = {}
    for car, rows in where.items():
        last = None
        for k, (i, row) in enumerate(rows):
            a, b = rows[max(0, k - 1)][1], rows[min(len(rows) - 1, k + 1)][1]
            if math.hypot(b[5] - a[5], b[6] - a[6]) > .05:
                last = heading_angle(b[5] - a[5], b[6] - a[6])
            elif last is None:
                at = lane_point(lanes, row[1], row[2])
                last = heading_angle(at[2], at[3]) if at else 0.
            angles[(car, i)] = last
    lines = [dict(kind='head', schema=SCHEMA, driver='fixture from a saved rule:hivemind-v05-probe run', every=EVERY,
                  horizon_s=HORIZON_S, step_s=STEP_S, seen_m=120, settings=None, fixture=True,
                  fixture_source=source.name, fixture_note=FIXTURE_NOTE)]
    for i, tick in enumerate(ticks):
        after = ticks[i + 1] if i + 1 < len(ticks) else None
        steps = max(1, round((after['t'] - tick['t']) / DT)) if after else 1
        for k in range(steps):
            f, cars = k / steps, {}
            for car, a in tick['cars'].items():
                b = after['cars'].get(car) if after else None
                if b is None:
                    if k == 0:
                        cars[car] = a[:7] + [round(angles[(car, i)], 2)]
                    continue
                turn = (angles[(car, i + 1)] - angles[(car, i)] + 180.) % 360. - 180.
                if a[1] == b[1]:
                    lane, pos = a[1], a[2] + (b[2] - a[2]) * f
                elif f < .5:                            # it changed lane between the two: the old lane, then the new
                    lane, pos = a[1], a[2] + a[3] * f * steps * DT
                else:
                    lane, pos = b[1], max(0., b[2] - b[3] * (1 - f) * steps * DT)
                cars[car] = [a[0], lane, round(pos, 2), round(a[3] + (b[3] - a[3]) * f, 3), a[4],
                             round(a[5] + (b[5] - a[5]) * f, 2), round(a[6] + (b[6] - a[6]) * f, 2),
                             round((angles[(car, i)] + turn * f) % 360., 2)]
            lines.append(dict(kind='frame', t=round(tick['t'] + k * DT, 3), cars=cars))
    steps = round(HORIZON_S / STEP_S)
    first_plan = min((t for (t, name) in notes if name == agent), default=None)
    for i, tick in enumerate(ticks):
        ours = [row for row in tick['cars'].values() if row[0]]
        seen, paths, band = [], {}, {}
        for car, row in sorted(tick['cars'].items()):
            if row[0] or not any(math.hypot(row[5] - o[5], row[6] - o[6]) <= 120. for o in ours):
                continue
            later = [r[1] for j, r in where[car] if j >= i]
            seen.append(car)
            paths[car] = _path(lanes, later, row[2])
            mid = [row[3] * STEP_S * k for k in range(steps + 1)]
            band[car] = dict(lo=[round(.85 * m, 2) for m in mid], mid=[round(m, 2) for m in mid],
                             hi=[round(1.15 * m, 2) for m in mid])
        lines.append(dict(kind='predict', t=tick['t'], seen=seen, paths=paths, band=band))
        ramp = notes.get((tick['t'], agent))
        if ramp is None or agent not in tick['cars']:
            continue
        me = tick['cars'][agent]
        ahead = [r[1] for j, r in where[agent] if j >= i]
        if ramp['lane'] not in ahead:                   # the run ended before the car got there
            ahead.append(ramp['lane'])
        path = _path(lanes, ahead, me[2])
        speed, travelled, profile = me[3], 0., []
        for k in range(steps + 1):
            profile.append([round(k * STEP_S, 2), round(travelled, 2), round(speed, 3)])
            faster = min(20., speed + 1. * STEP_S)
            travelled, speed = travelled + (speed + faster) / 2 * STEP_S, faster
        cross = next((p for p in profile if p[1] >= ramp['to_point_m']), None)
        reach = (tick.get('points') or {}).get(ramp['lane']) or {}
        mine = (reach.get(agent) or [None, None])[1]
        stream = sorted((d / max(tick['cars'][car][3], .1), car) for car, (d, over) in reach.items()
                        if over != mine and car in tick['cars'])
        chosen = None
        if cross is not None and not 4. <= tick['t'] - first_plan < 6.:
            before = [car for s, car in stream if s < cross[0]]
            behind = [car for s, car in stream if s >= cross[0]]
            chosen = dict(front=before[-1] if before else None, rear=behind[0] if behind else None, cross_s=cross[0],
                          cross_m_s=cross[2], shape='steady', profile=profile, lane_change_s=None)
        lines.append(dict(kind='plan', t=tick['t'], agent=agent, task='yield', target_lane=ramp['lane'],
                          to_point_m=ramp['to_point_m'], stop_line_m=ramp['stop_line_m'], path=path, candidates=54,
                          feasible=0 if chosen is None else 7, chosen=chosen,
                          refused=dict(rear_brake=31, cross_after_front=16) if chosen is None else dict(rear_brake=29),
                          v05=dict(committed=ramp['committed'], go_s=None, arrive_s=ramp['eta_s'],
                                   entry_m_s=ramp['entry_m_s'], waited_for=ramp['waited_for'])))
        asked = [w for w in (ramp['waited_for'] or []) if tick['cars'].get(w, [0])[0]] or sorted(
            (c for c, row in tick['cars'].items() if row[0] and c != agent),
            key=lambda c: math.hypot(tick['cars'][c][5] - me[5], tick['cars'][c][6] - me[6]))
        if asked and round((tick['t'] - first_plan) / STEP_S) % 8 == 2:
            call = dict(call=f'{agent}#fixture-{i}', first=True)
            lines.append(dict(kind='msg', t=tick['t'], **{'from': agent}, to=asked[0], what='ask', **call))
            lines.append(dict(kind='msg', t=round(tick['t'] + STEP_S, 3), **{'from': asked[0]}, to=agent, what='ok',
                              **call))
            lines.append(dict(kind='msg', t=round(tick['t'] + 2 * STEP_S, 3), **{'from': agent}, to=None,
                              what='plan', **call))
    with open(out / RECORD, 'w', encoding='utf-8') as handle:
        for row in lines:
            handle.write(json.dumps(row, separators=(',', ':')) + '\n')
    return out / RECORD


# --------------------------------------------------------------------------- command line

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('episode', type=Path, help=f'the episode folder: {RECORD} and {NETWORK}')
    parser.add_argument('--car', help='the car to follow')
    parser.add_argument('--stills', type=float, nargs='*', default=[], help='times of PNG stills, seconds')
    parser.add_argument('--clip', type=float, nargs=2, metavar=('START', 'END'), help='an MP4 of these seconds')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mode', choices=MODES, default='watch')
    parser.add_argument('--center', type=float, nargs=2, metavar=('X', 'Y'),
                        help='a fixed window instead of a followed car')
    parser.add_argument('--span', type=float, default=SPAN_M, help='metres of road across the picture')
    parser.add_argument('--rotate', type=float, help="the heading (SUMO's degrees) that points right; fixed window: 90")
    parser.add_argument('--ffmpeg')
    parser.add_argument('--fixture-from', type=Path, metavar='SAVED_EPISODE',
                        help='first write a FAKE record into the episode folder from a saved probe run (a drawing '
                             'check only)')
    parser.add_argument('--fixture-agent')
    args = parser.parse_args(argv)
    if args.fixture_from is not None:
        made = fixture_from_room(args.fixture_from, args.episode, args.fixture_agent)
        print(f'fixture (not a planner result): {made}')
    if not args.stills and not args.clip:
        return
    if args.car is None and args.center is None:
        parser.error('give --car or --center')
    record, lanes = load(args.episode)
    if record.errors:
        print(f'the record has {record.errors} planner error lines: they are not drawn')
    view = dict(car=args.car, center=args.center, span_m=args.span, rotate=args.rotate, mode=args.mode)
    name = args.car or 'window'
    note = dict(schema=VIEW_SCHEMA, source=str(args.episode.resolve()), fixture=record.fixture, mode=args.mode,
                record_sha256=hashlib.sha256((args.episode / RECORD).read_bytes()).hexdigest(),
                planner_error_lines=record.errors,
                view={k: v for k, v in view.items() if k != 'mode'}, stills=[], clip=None,
                label=WATCH_LABEL if args.mode == 'watch' else DRIVE_LABEL)
    for path, facts in render_stills(record, lanes, args.stills, args.out, name, **view):
        note['stills'].append(dict(file=path.name, t=facts['t'], gap_m=facts['gap_m'], plan_t=facts['plan_t']))
        print(path)
    if args.clip:
        clip = f'{name}-{args.clip[0]:g}-{args.clip[1]:g}'
        video, frames_dir, count = render_clip(record, lanes, args.clip[0], args.clip[1], args.out, clip,
                                               args.ffmpeg, **view)
        note['clip'] = dict(file=video.name if video else None, frames=count, fps=FPS, frames_folder=frames_dir.name)
        print(video if video else f'no ffmpeg found: {count} frames are in {frames_dir}, and no MP4 was made')
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / f'{name}-view.json').write_text(json.dumps(note, indent=1) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
