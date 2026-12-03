"""Cooperative planner, phase 0: lane paths and the forward model (documentation/hivemind-planner-build-v01.md).

Plain Python, no simulator. Two things:

**Lane paths.** `paths_from_net` reads a SUMO network with sumolib (internal lanes included) into a `Lanes` table:
each lane's length, speed limit and the lanes that follow it. `path_for` walks from the lane a car is on along the
edges of its route and returns the car's `path`: `[(lane_id, start_m, length_m, limit_m_s)]`, `start_m` being the
distance from the car's front to that lane's start (zero or negative for the lane it is on). The walk follows the
route's EDGES and keeps the car's own lane where the network connects it; it never changes lane for the car, so a
lane that does not connect to the next edge of the route ends the path there (`path_info` says so). A planned lane
change can still be written as a path: end the lane where the car leaves it (a shorter `length_m`) and go on with
the lane beside it at the same `start_m`.

**The forward model.** `rollout` moves every car along its own path for `horizon_s`, at 0.1 s inside, and returns
each car's travelled metres and speed every `step_s`. `model='constant'` keeps every speed. `model=dict(...)` is
SUMO's IDM as the background cars are told to drive it (below): a car's leader at each inner step is the nearest
car ahead of it on its own path, out to `range_m`. A car with a plan follows the plan instead of the model, and a
car injected from outside (`extra`) appears on a lane at a time and place, so the planner can ask what a merge
would cost the cars behind. `band` runs three settings (cautious, nominal, eager) and returns the lowest, the
nominal and the highest travelled metres per car per step.

**Where every number comes from.**
- The background cars' driver model: `traffic/highway_v05_demand.py:23-27` (`PROFILES`) and `:344-350`: three
  vehicle types `native_cautious`, `native_balanced`, `native_attentive`, each written with
  `carFollowModel='IDM'`, `minGap` 2.5 m (`MIN_GAP`, `:22`), `maxSpeed` 26.8224 m/s (`CAP`, `:17`),
  `emergencyDecel` 9, `speedDev` 0 and `sigma` 0. The same types are in every saved `routes.rou.xml` of step p0-01
  (`experiments/hivemind_predict_check.py` records them). The experts cite the balanced type at
  `traffic/v15_rule_expert.py:129`. Nominal is `native_balanced`.
- IDM's exponent 4 is SUMO's default (the route files do not set it); the experts use the same
  (`traffic/v15_rule_expert.py:158-165`, `background_response`). The formula here is that function's, with the
  speed step SUMO makes at a 0.1 s step (`--step-length .1`, `environments/highway_merge_v15_env.py:306`): the new
  speed is the old one plus acceleration times the step, never below zero, and the car then moves at the NEW speed
  for the step.
- A car's desired speed is its type's `speedFactor` times the lower of the lane's limit and the type's `maxSpeed`.
  This is from the saved runs, not from a document: free balanced cars on the 29.1 m/s lanes settle at
  0.97 x 26.8224, not at 26.8224.
- That all of this reproduces SUMO's cars is measured: `documentation/evidence/hivemind-planner/predict-check.json`,
  model `idm_type_left_plans` (each human car with its own type, our cars on the track they drove).
- The leader range of 200 m is the experts' IDM range (`traffic/v15_rule_expert.py:100`, `idm_range_m`).
- The band's cautious and eager settings are fixed by phase 0 from the saved runs: `BAND` below, with the
  evidence file named there.

**Two things SUMO does beside following,** found in the saved runs by the phase 0 check and built in as options:
- **It does not pass on the right.** Above 60 km/h a SUMO-driven car does not pass a slower car in the lane to
  its left: it follows that car as IDM would, braking no harder than its type's deceleration, and never slower
  than that car. A car with `left` (`left_path`) obeys this; give `left` to the cars SUMO drives, not to ours.
  The rule and the 60 km/h are SUMO 1.27.1's (`COMMON`); the form used here is the one that fits the saved runs.
- **It waits at yield lines.** What a car on a minor link does depends on SUMO's right-of-way rule, which this
  model does not have. A setting with `wait_at_yield` makes a car with `yields` stop at the line and wait: the
  slow end of what can happen. The band's cautious run has it.

**What the model does not have** (each is counted in the phase 0 check): SUMO's lane changes, SUMO's decision at
a yield line, the moment a mainline car starts braking for a car merging in from a ramp (here it is when that
car's front enters the lane; SUMO starts earlier), and what a car of ours will decide. `junction=True` is an
attempt at the third (a car on a junction's internal lane leads the cars about to enter the lane it enters); on
the saved runs it is worse than leaving it out, because a car of ours waiting on the ramp's junction lane is then
taken for a leader, so it is off.
"""
from __future__ import annotations

import math

SCHEMA = 'hivemind_predict_v01'

# traffic/highway_v05_demand.py:23-27 (PROFILES), in this module's names
PROFILES = {
    'native_cautious': dict(accel=1.6, decel=4.5, tau=2.0, speed_factor=.94),
    'native_balanced': dict(accel=2.0, decel=4.5, tau=1.75, speed_factor=.97),
    'native_attentive': dict(accel=2.2, decel=4.5, tau=1.5, speed_factor=1.0),
}
LENGTH = 4.8                    # traffic/highway_v05_demand.py:21
# min_gap, max_speed, emergency: traffic/highway_v05_demand.py:22, :17, :344. delta: SUMO's IDM default
# (traffic/v15_rule_expert.py:158-165). range_m: traffic/v15_rule_expert.py:100 (idm_range_m).
# no_pass_right_m_s: SUMO 1.27.1 does not let a car pass a slower car in the lane to its left above 60 km/h
# (MSAbstractLaneChangeModel::avoidOvertakeRight; recorded on branch 2026-11-17-policy-candidate,
# experiments/v15_pool.py:47-51 and documentation/highway-merge-training-plan-v17.md:346-347). None switches it off.
# wait_at_yield: the car takes every yield line ahead of it (`yields`) for a standing car, so it stops there and
# waits: the slow end of what SUMO's rule at a minor link can make it do. No number of its own.
COMMON = dict(min_gap=2.5, max_speed=26.8224, emergency=9., delta=4., range_m=200., junction=False,
              no_pass_right_m_s=60. / 3.6, wait_at_yield=False)
INNER_S = .1                    # the simulator's step (environments/highway_merge_v15_env.py:306)
GAP_FLOOR_M = 1e-3              # keeps the division finite; the emergency bound binds long before this
_EPS = 1e-9


def settings(profile='native_balanced', **changes):
    """One driver setting for `rollout`: a SUMO profile's numbers with the common ones, and any changes."""
    return dict(COMMON, **PROFILES[profile], **changes)


NOMINAL = settings()


def widened(k, wait_at_yield=True):
    """The band's family: (cautious, eager) settings `k` times as far from the balanced profile as SUMO's own
    cautious and attentive profiles are (k = 1 is those two profiles). Each side scales its own profile's
    differences in tau, accel and speedFactor; decel is the same in all three and stays. The cautious side also
    waits at yield lines (`wait_at_yield`), which no driver setting can stand in for."""
    out = []
    for name in ('native_cautious', 'native_attentive'):
        side = {key: round(NOMINAL[key] + k * (PROFILES[name][key] - NOMINAL[key]), 6)
                for key in ('accel', 'tau', 'speed_factor')}
        if side['accel'] <= 0. or side['tau'] <= 0. or side['speed_factor'] <= 0.:
            raise ValueError(f'k = {k} leaves no driver: {side}')
        out.append(dict(NOMINAL, **side))
    out[0]['wait_at_yield'] = bool(wait_at_yield)
    return tuple(out)


# The band's three settings. Cautious and eager are fixed by phase 0 on the even-seed episodes of step p0-01
# (documentation/evidence/hivemind-planner/predict-check.json, "band"): k = 1.5 is the smallest of the family
# `widened` whose band held at least 90% of human cars' travelled metres at 3 s there (324 of 337; with SUMO's own
# two outer profiles, k = 1, 299 of 337). tests/test_hivemind_predict.py checks this against the evidence file.
BAND_K = 1.5
BAND = dict(zip(('cautious', 'eager'), widened(BAND_K)), nominal=dict(NOMINAL))


def reach_m(horizon_s=10., s=NOMINAL):
    """How far ahead a path has to go: the farthest a car travels in the horizon plus the leader range."""
    return s['max_speed'] * horizon_s + s['range_m']


# --------------------------------------------------------------------------- lane paths

class Lanes:
    """One network's lanes: `length` and `limit` (m, m/s) by lane id, `next` (the lanes that follow: a connection's
    internal lane where it has one, else its target), `edge` and `index`, `left` (the lane to the left on the same
    edge, or None), `internal` (the set of internal lanes) and `minor` (the pairs (lane, next lane) of connections
    that have to yield, SUMO's state 'm')."""

    def __init__(self, length, limit, following, edge, index, internal=(), minor=()):
        self.length, self.limit, self.edge, self.index = dict(length), dict(limit), dict(edge), dict(index)
        self.next = {lane: list(following.get(lane, ())) for lane in self.length}
        beside = {(self.edge[lane], self.index[lane]): lane for lane in self.length}
        self.left = {lane: beside.get((self.edge[lane], self.index[lane] + 1)) for lane in self.length}
        self.internal, self.minor = set(internal), set(minor)
        self.edges = set(self.edge.values())
        self.internal_edges = {self.edge[lane] for lane in self.internal}
        self.yield_lanes = set()            # a lane a car yields from, and the internal lane(s) of that connection
        for lane, after in self.minor:
            self.yield_lanes.add(lane)
            while after in self.internal:
                self.yield_lanes.add(after)
                after = self.next[after][0] if self.next[after] else None

    def out_of(self, lane):
        """`lane` itself, or for an internal lane the first lane after it that is not internal (None at a dead
        end), following first choices."""
        for _ in range(16):
            if lane is None or lane not in self.internal:
                return lane
            lane = self.next[lane][0] if self.next[lane] else None
        return None


def paths_from_net(net_file):
    """The `Lanes` of a SUMO network file (sumolib, internal lanes included)."""
    import sumolib                      # here, so the forward model itself needs nothing but Python
    net = sumolib.net.readNet(str(net_file), withInternal=True)
    length, limit, following, edge, index, internal, minor = {}, {}, {}, {}, {}, set(), set()
    for road in net.getEdges(withInternal=True):
        for lane in road.getLanes():
            name = lane.getID()
            length[name], limit[name] = float(lane.getLength()), float(lane.getSpeed())
            edge[name], index[name] = road.getID(), int(lane.getIndex())
            if road.getFunction() == 'internal':
                internal.add(name)
            following[name] = []
            for link in lane.getOutgoing():
                after = link.getViaLaneID() or link.getToLane().getID()
                if after not in following[name]:
                    following[name].append(after)
                if link.getState() == 'm':
                    minor.add((name, after))
    return Lanes(length, limit, following, edge, index, internal, minor)


def _route(net, lane, lanes_ahead):
    """The edges (not internal) a car on `lane` drives, from a given order of lanes or edges; the edge the car is
    on (or, on a junction, is about to enter) is put first if the order does not have it."""
    edges = []
    for item in lanes_ahead or ():
        road = net.edge.get(item, item)
        if road not in net.edges:
            raise ValueError(f'{item!r} is neither a lane nor an edge of this network')
        if road not in net.internal_edges and (not edges or edges[-1] != road):
            edges.append(road)
    first = net.out_of(lane)
    if first is not None and net.edge[first] not in edges:
        edges.insert(0, net.edge[first])
    return edges


def path_info(net, lane, pos, lanes_ahead, reach_m=math.inf):
    """`path_for` with what ended the walk and where the car has to yield.

    Returns dict(path, end, yields): `end` is 'reach' (far enough), 'route' (the route's last edge) or 'dead_end'
    (the car's lane does not connect to the next edge of its route: it would have to change lane, which the walk
    never does for it); `yields` is the distance from the car's front to each yield line on the path."""
    if lane not in net.length:
        raise ValueError(f'unknown lane {lane!r}')
    edges = _route(net, lane, lanes_ahead)
    first = net.out_of(lane)
    at = edges.index(net.edge[first]) if first is not None else len(edges) - 1
    if lane in net.internal:
        at -= 1                                         # the edge it leads to is still ahead
    path, yields, start, current, end = [], [], -float(pos), lane, 'route'
    for _ in range(len(net.length) + 1):
        path.append((current, start, net.length[current], net.limit[current]))
        start += net.length[current]
        if start > reach_m:
            end = 'reach'
            break
        if at + 1 >= len(edges):
            break                                       # on the route's last edge
        options = [(after, net.out_of(after)) for after in net.next[current]]
        options = [(after, out) for after, out in options if out is not None and net.edge[out] == edges[at + 1]]
        if not options:
            end = 'dead_end'
            break
        mine = None if current in net.internal else net.index[current]
        after = min(options, key=lambda o: (net.index[o[1]] != mine, net.index[o[1]], o[0]))[0]
        if (current, after) in net.minor:
            yields.append(start)
        if after not in net.internal:
            at += 1
        current = after
    return dict(path=path, end=end, yields=yields)


def path_for(net, lane, pos, lanes_ahead, reach_m=math.inf):
    """A car's `path` from the lane it is on (`pos` metres along it): `[(lane_id, start_m, length_m, limit_m_s)]`.

    `net` is what `paths_from_net` returned. `lanes_ahead` is the order of lanes (or edges) the car meets:
    offline the lanes of its own later track or its route's edges, in the watch driver the lanes of the driver's
    `_distances(env, vid)` sorted by distance. Only their EDGES are used: the walk keeps the car's own lane
    where the network connects it."""
    return path_info(net, lane, pos, lanes_ahead, reach_m)['path']


def left_path(net, path):
    """The lanes to the left of a car's path, in the path's own form and distances: what a car needs as `left`
    for the rule that it does not pass a slower car there. Lanes with nothing to their left are left out."""
    return [(net.left[lane], start, net.length[net.left[lane]], net.limit[net.left[lane]])
            for lane, start, _, _ in path if net.left.get(lane) is not None]


# --------------------------------------------------------------------------- the forward model

def idm(speed, desired, gap, leader_speed, s=NOMINAL):
    """SUMO's IDM acceleration: accel (1 - (v / v0)^delta - (s* / gap)^2) with s* = minGap + max(0, v tau +
    v (v - vL) / (2 sqrt(accel decel))); `gap` None for a free road. Never below the emergency deceleration."""
    acceleration = 1. - (speed / max(desired, .1)) ** s['delta']
    if gap is not None:
        wanted = s['min_gap'] + max(0., speed * s['tau']
                                    + speed * (speed - leader_speed) / (2. * math.sqrt(s['accel'] * s['decel'])))
        acceleration -= (wanted / max(gap, GAP_FLOOR_M)) ** 2
    return max(-s['emergency'], s['accel'] * acceleration)


def desired_speed(limit, s=NOMINAL):
    """The driver's factor times the lower of the lane's limit and the type's top speed."""
    return s['speed_factor'] * min(limit, s['max_speed'])


class _Car:
    __slots__ = ('id', 'length', 'lanes', 'starts', 'lengths', 'limits', 'where', 'i', 'd', 'v', 'enter', 'plan',
                 's', 'lane', 'pos', 'here', 'a', 'leader', 'shift', 'exits', 'gone', 'last', 'low', 'left', 'cap',
                 'yields')

    def __init__(self, car, enter, plan, model):
        path = car.get('path')
        if not path:
            raise ValueError(f'{car.get("id")}: a car needs a path')
        if 'lane' in car and path[0][0] != car['lane']:
            raise ValueError(f'{car["id"]}: the path starts on {path[0][0]}, the car is on {car["lane"]}')
        if path[0][1] > _EPS:
            raise ValueError(f'{car["id"]}: the first lane of a path starts at or behind the car\'s front')
        self.id, self.length = car['id'], float(car.get('length', LENGTH))
        self.lanes = [p[0] for p in path]
        self.starts, self.lengths, self.limits = ([float(p[k]) for p in path] for k in (1, 2, 3))
        self.where = {}
        for lane, start in zip(self.lanes, self.starts):
            self.where.setdefault(lane, start)
        self.i, self.d, self.v, self.enter = 0, 0., float(car['speed']), float(enter)
        self.plan = None if plan is None else _plan(plan, self.enter, self.v)
        self.s = None if model == 'constant' else dict(model, **(car.get('idm') or {}))
        self.exits, self.gone, self.here = bool(car.get('exits')), False, False
        self.last = self.starts[-1] + self.lengths[-1]
        self.a, self.leader, self.shift, self.low, self.cap = 0., None, 0., 0., math.inf
        self.yields = sorted(float(line) for line in car.get('yields') or ())
        self.left = {}
        for lane, start, _, _ in car.get('left') or ():
            self.left.setdefault(lane, float(start))
        self.lane, self.pos = self.lanes[0], -self.starts[0]

    def place(self):
        while self.i < len(self.lanes) - 1 and self.d >= self.starts[self.i] + self.lengths[self.i] - _EPS:
            self.i += 1
        self.lane, self.pos = self.lanes[self.i], self.d - self.starts[self.i]


def _plan(points, enter, speed):
    """A plan's points (t, travelled m, speed or None) in time order from the car's first moment, and the speed
    it keeps after the last one: that point's own speed, else the plan's last slope, else the car's present
    speed (a plan of one point)."""
    points = sorted(((float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 and p[2] is not None else None)
                     for p in points), key=lambda point: point[0])
    if not points:
        raise ValueError('an empty plan')
    if points[0][0] > enter + _EPS:
        points.insert(0, (enter, 0., speed))
    if points[-1][2] is not None:
        speed = points[-1][2]
    elif len(points) > 1 and points[-1][0] > points[-2][0]:
        speed = (points[-1][1] - points[-2][1]) / (points[-1][0] - points[-2][0])
    return points, speed


def _along(plan, t):
    """(travelled metres, speed) of a plan at time t: straight between its points; the speed is the points' own
    where both ends give one, else the slope; its last speed after the last point."""
    points, after = plan
    if t <= points[0][0]:
        return points[0][1], points[0][2] if points[0][2] is not None else after
    for (t0, m0, v0), (t1, m1, v1) in zip(points, points[1:]):
        if t <= t1:
            if t1 <= t0:
                return m1, v1 if v1 is not None else after
            share = (t - t0) / (t1 - t0)
            slope = (m1 - m0) / (t1 - t0)
            return m0 + (m1 - m0) * share, slope if v0 is None or v1 is None else v0 + (v1 - v0) * share
    return points[-1][1] + after * (t - points[-1][0]), after


def _find_leader(car, present, where=None):
    """(leader, shift, gap): the nearest car ahead on `car`'s own path (or on the lanes `where`, its left); the
    leader's front is at shift + its travelled metres in `car`'s frame. With `junction`, a car on an internal
    lane about to enter a lane of the path counts, placed by its distance to that lane."""
    best, s = (None, 0., None), car.s
    nearest, own = math.inf, where is None
    where = car.where if own else where
    for other in present:
        if other is car or other.gone:
            continue
        shared = other.lane if other.lane in where else None
        if shared is None and own and s['junction'] and other.lane.startswith(':'):
            k = other.i + 1
            while k < len(other.lanes) and other.lanes[k].startswith(':'):
                k += 1
            if k < len(other.lanes) and other.lanes[k] in where:
                shared = other.lanes[k]
        if shared is None:
            continue
        shift = where[shared] - other.where[shared]
        front = shift + other.d
        if front <= car.d + _EPS or front >= nearest:
            continue
        gap = front - other.length - car.d
        if gap > s['range_m']:
            continue
        nearest, best = front, (other, shift, gap)
    return best


def _left_cap(car, present, inner_s):
    """The speed SUMO's rule against passing on the right allows next: follow the nearest car ahead in the lane
    to the left as IDM would, braking no harder than the type's deceleration, and never slower than that car."""
    s = car.s
    if s['no_pass_right_m_s'] is None or not car.left or car.v < s['no_pass_right_m_s']:
        return math.inf
    desired = desired_speed(car.limits[car.i], s)
    beside, _, gap = _find_leader(car, present, car.left)
    if beside is None or beside.v >= desired:
        return math.inf
    follow = car.v + idm(car.v, desired, gap, beside.v, s) * inner_s
    return max(follow, car.v - s['decel'] * inner_s, beside.v)


def _whole(value, what):
    count = int(round(value))
    if count < 1 or abs(count - value) > 1e-6:
        raise ValueError(f'{what} must divide evenly')
    return count


def rollout(cars, model, horizon_s=10., step_s=.5, plans=None, extra=None, inner_s=INNER_S, info=None):
    """Every car's travelled metres and speed at each step, from now to `horizon_s`.

    `cars`: [dict(id, ours, lane, pos, speed, length, path)]; optional `left` (`left_path`: the lanes to its left,
    for SUMO's rule that a car above 60 km/h does not pass a slower car there; without it the rule is not
    applied), `yields` (`path_info`'s: the distance to each yield line on its path, where a setting with
    `wait_at_yield` makes it stop), `idm` (a dict of this car's own settings over the model's, e.g. its SUMO
    type) and `exits` (the car leaves the road at the end of its path, as at the end of a route: it is then
    nobody's leader).
    `model`: 'constant' (every car keeps its speed) or an IDM settings dict (`settings()`, `NOMINAL`).
    `plans`: {id: [(t, travelled_m)] or [(t, travelled_m, speed)]}: the car follows its plan (straight between
    the points, its last speed afterwards) instead of the model; the others see it where the plan puts it, at
    the plan's speed (the points' own speeds where given, else the slope between points).
    `extra`: [dict(id, t, lane, pos, speed, length, path, [plan])]: a car that is on `lane` at `pos` from time
    `t` on (its path and its travelled metres start there); driven by its plan if it has one, else by the model.
    `info`: a dict to fill with `held` {id: inner steps a car was held behind its leader's rear} (the model's last
    guard against driving through a car: zero in ordinary following).

    Returns {id: dict(m=[...], v=[...], a_min=[...])}: travelled metres, speed, and the lowest acceleration
    inside the step before, one value per step from 0 to the horizon (21 for 10 s at 0.5 s). An `extra` car has
    None before it enters. Integration is at `inner_s` (0.1 s): SUMO's update, speed first, then position."""
    steps, inner = _whole(horizon_s / step_s, 'horizon_s / step_s'), _whole(step_s / inner_s, 'step_s / inner_s')
    if model != 'constant':
        model = dict(COMMON, **model)
        missing = [key for key in ('accel', 'decel', 'tau', 'speed_factor') if key not in model]
        if missing:
            raise ValueError(f'an IDM model needs {missing}')
    plans = plans or {}
    fleet = [_Car(car, 0., plans.get(car['id']), model) for car in cars]
    fleet += [_Car(car, car['t'], plans.get(car['id'], car.get('plan')), model) for car in extra or ()]
    if len({car.id for car in fleet}) != len(fleet):
        raise ValueError('two cars with one id')
    held = {car.id: 0 for car in fleet}
    out = {car.id: dict(m=[], v=[], a_min=[]) for car in fleet}

    def record():
        for car in fleet:
            row = out[car.id]
            row['m'].append(car.d if car.here else None)
            row['v'].append(car.v if car.here else None)
            row['a_min'].append(car.low if car.here else None)
            car.low = math.inf

    for car in fleet:
        car.here, car.low = car.enter <= _EPS, 0.
    record()
    for n in range(steps * inner):
        now = n * inner_s
        present = []
        for car in fleet:
            car.here = car.enter <= now + _EPS
            if car.here:
                car.place()
                present.append(car)
        for car in present:
            car.leader, car.a, car.cap = None, 0., math.inf
            if car.plan is not None or car.s is None:
                continue
            car.leader, car.shift, gap = _find_leader(car, present)
            desired = desired_speed(car.limits[car.i], car.s)
            car.a = idm(car.v, desired, gap, car.leader.v if car.leader is not None else 0., car.s)
            if car.s['wait_at_yield']:
                line = next((line for line in car.yields if line > car.d + _EPS), None)
                if line is not None and line - car.d <= car.s['range_m']:
                    car.a = min(car.a, idm(car.v, desired, line - car.d, 0., car.s))
            car.cap = _left_cap(car, present, inner_s)
        before = {car.id: (car.d, car.v) for car in present}
        for car in present:
            if car.plan is not None:
                car.d, car.v = _along(car.plan, now + inner_s)
            else:
                car.v = max(0., min(car.v + car.a * inner_s, car.cap))
                car.d += car.v * inner_s
        stopped = set()
        for _ in range(len(present)):                   # the guard: nobody ends a step inside the car ahead
            moved = False
            for car in present:
                if car.leader is None:
                    continue
                room = max(before[car.id][0], car.shift + car.leader.d - car.leader.length)
                if car.d > room + _EPS:
                    car.d, car.v, moved = room, (room - before[car.id][0]) / inner_s, True
                    stopped.add(car.id)
            if not moved:
                break
        for name in stopped:
            held[name] += 1
        for car in present:
            car.low = min(car.low, (car.v - before[car.id][1]) / inner_s)
            if car.exits and car.d > car.last:
                car.gone = True
        if (n + 1) % inner == 0:
            for car in fleet:
                car.here = car.enter <= now + inner_s + _EPS
                if car.low == math.inf:
                    car.low = 0.
            record()
    if info is not None:
        info['held'] = held
    return out


def band(cars, settings=None, horizon_s=10., step_s=.5, plans=None, extra=None, inner_s=INNER_S):
    """Three runs of the model (settings: dict(cautious, nominal, eager), default `BAND`) and, per car and step,
    the lowest (`lo`), the nominal (`mid`) and the highest (`hi`) travelled metres: {id: dict(lo, mid, hi)}."""
    chosen = BAND if settings is None else settings
    runs = [rollout(cars, chosen[name], horizon_s, step_s, plans, extra, inner_s)
            for name in ('cautious', 'nominal', 'eager')]
    out = {}
    for car, mid in runs[1].items():
        series = [run[car]['m'] for run in runs]
        low, high = [], []
        for values in zip(*series):
            there = [value for value in values if value is not None]
            low.append(min(there) if there else None)
            high.append(max(there) if there else None)
        out[car] = dict(lo=low, mid=list(mid['m']), hi=high)
    return out
