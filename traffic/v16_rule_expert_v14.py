"""The v16 rule expert v14: expert v11 with a lane mode for acceleration lanes.

Plan v16's acceleration-lane plan (documentation/highway-merge-accel-lane-plan.md), step A2b: decision v16-15, "Yes,
make it fair" (November 30, 2026). v14 is a new driver id that imports experts v3 and v11 and changes neither.

Why (step A2, documentation/evidence/v16-accel-lane/a2-code-check.md). On the acceleration-lane roads v11 follows the
environment's merge-speed plan, which on the lane mostly plans to fall in behind the next car in the left lane: v11
slowed to a median 3.3 m/s before it changed lanes while that lane ran at 12-27 m/s. On the ramp the same plan, made
for a merge the road no longer has, brought the cars into the lane at 10-17 m/s. The lane is short (145.7 m southbound,
166.1 m northbound), and v3's lane-end rule, which v14 keeps, starts braking once stopping 6 m before the end would
need 2.0 m/s^2, so the speed a car can still carry falls along the lane (24.8 m/s at 160 m from the end, 13.3 m/s at
50 m).

The lane mode acts only on plan v16's acceleration-lane roads, recognised by the network file's checksum
(traffic/v16_accel_lane.CORRIDORS). Everywhere else v14 runs v11's decide and returns its request, lane and record
unchanged, so on today's roads it drives exactly as v11 (checked by the episodes' trace checksums).

On an acceleration-lane road, for a car not in a lane change:
1. **On a ramp that runs into the acceleration lane** the speed target is the free road (v3's: the ramp's limit less
   0.3 m/s), not the merge plan.
2. **On the acceleration lane** the speed target comes from a merge planner. It reads the left lane's cars along the
   through route (the stream), 250 m ahead and behind, and the gaps between them. For each merge speed u (0.5 m/s
   steps up to the free road, and the car's own speed) it follows the car every 0.1 s for 15 s: speed changing toward
   u at 1.5 m/s^2 up or 2.0 m/s^2 down (the environment's own preparation rates), braked by v3's lane-end rule as
   v11's request is, so a profile can end waiting 6 m before the lane's end. At each step it checks every gap with
   the tests a lane change must pass: the environment's projected lane-change mask (v04: current and 3.1 s
   constant-speed gaps of at least `required_gap`) and v3's lane-change test (MOBIL's new rear car braking at most
   1.5 m/s^2, following headroom to the new front car), each neighbour checked only within the environment's 120 m
   range, with the stream at constant speeds. The car must also stay behind the car ahead in its own lane (4 m +
   1.0 s) all the way. A profile merges at its first accepted step, at the speed it has there. For each gap the
   planner takes the profile whose merge speed is closest to the gap's speed (its front car's, else its rear car's,
   else the free road), the earliest of those within 0.5 m/s of the closest; across gaps the same rule; it keeps the
   gap it chose last unless another's merge speed is more than 1.0 m/s closer. The target is that profile's u, at
   most 0.75 m/s above or 1.0 m/s below the car's speed, so v3's free term (gain 2.0 /s) asks for at most 1.5 m/s^2
   up and 2.0 m/s^2 down. With no gap in reach the target is the left lane's speed (its front car's speed at the
   car's position, else its rear car's, else the free road). Every other term of v11's request stays: IDM and the
   following bound behind the car ahead, the curve cap and the lane-end brake.
   In steps 1 and 2 IDM keeps v3's spacing behind the car ahead (1.8 s and 4.0 m), not the shorter spacing v10 gave
   a merging car (1.2 s and 3.0 m), because on the lane the car runs at speed behind other ramp cars.
3. **The lane change** is v11's: requested once the environment's mask and v3's test accept the left lane's front and
   rear cars, and in lane mode only if the same tests also accept the cars v14's stream finds there (same 120 m
   range). That second check was written for a gap in the environment's neighbour search that does not exist: its
   rear search follows the other car's route as well as ours (environments/i110_merge_env.MergeLaneGraph.neighbor),
   so it sees a through-lane car upstream of the lane's start. In step A2b's runs the two agreed on every lane
   decision (3,453 lane-change tests, the same gaps each time); the check is kept as run and changes nothing.

Every decision is recorded as v11's are (expert.jsonl). On an acceleration-lane road the record adds `lane_mode`: the
phase ('ramp' or 'lane', None elsewhere), the left lane's speed, the chosen gap, merge speed and time, and the check of
the actual neighbours.

Changed during step A2b's code check, before v14 graded anything (the first draft's runs are kept in its evidence):
the first draft took each gap's earliest accepted step, which behind a faster car is always the slowest profile (the
sooner the car slows, the sooner that car passes), and on study row 10 it slowed a car to 2 m/s; it now takes the
merge speed closest to the gap's speed. The first draft also kept v10's merge spacing, and on row 24 a car following a
SUMO ramp car at the environment's following bound asked for a 25.5 m/s^3 jerk when that car braked; lane mode now
keeps v3's spacing.

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

import hashlib
import math
import types
from pathlib import Path

import numpy as np

from traffic import v15_rule_expert as v3
from traffic import v16_accel_lane
from traffic import v16_rule_expert_v11 as v11
from traffic.highway_flow_rl_v04_rewards import TARGET_SETTINGS as V04_TARGETS, maneuver_gap_evidence
from traffic.highway_v05_demand import MAIN_ROUTE

DRIVER = 'rule:expert-v14'
SETTINGS = dict(v11.SETTINGS,
                lane_up_m_s2=V04_TARGETS['preparation_accel_m_s2'],     # 1.5: the planner's speed-up rate
                lane_down_m_s2=V04_TARGETS['preparation_decel_m_s2'],   # 2.0: the planner's slow-down rate
                lane_speed_step_m_s=.5,      # merge speeds tried
                lane_min_speed_m_s=1.,       # the lowest merge speed tried (besides the car's own)
                lane_view_m=250.,            # the stream read ahead and behind
                lane_visible_m=120.,         # the environment's neighbour range (bumper gap)
                lane_horizon_s=15.,          # how far ahead each profile is followed
                lane_follow_gap_m=4.,        # behind the car ahead in the own lane: this gap
                lane_follow_time_s=1.,       # plus this time gap
                lane_match_tie_m_s=.5,       # merge speeds this close to the closest count as equal: the earliest
                lane_keep_m_s=1.,            # keep the last gap unless another's merge speed is this much closer
                maneuver_s=V04_TARGETS['maneuver_horizon_s'])          # 3.1: the mask's projection
NEW_SETTINGS = v11.NEW_SETTINGS + ('lane_up_m_s2', 'lane_down_m_s2', 'lane_speed_step_m_s', 'lane_min_speed_m_s',
                                   'lane_view_m', 'lane_visible_m', 'lane_horizon_s', 'lane_follow_gap_m',
                                   'lane_follow_time_s', 'lane_match_tie_m_s', 'lane_keep_m_s', 'maneuver_s')
CHANGED_SETTINGS = v11.CHANGED_SETTINGS
ACCEL_NETWORKS = frozenset(site['network_sha256'] for site in v16_accel_lane.CORRIDORS.values())
_ROADS = {}


def accel_road(env):
    """Whether the environment's network is one of plan v16's acceleration-lane roads (by checksum, cached per path)."""
    path = getattr(env, 'network', None)
    if path is None:
        return False
    key = str(path)
    if key not in _ROADS:
        _ROADS[key] = hashlib.sha256(Path(path).read_bytes()).hexdigest() in ACCEL_NETWORKS
    return _ROADS[key]


# --------------------------------------------------------------------------- the gaps the safety tests accept

def required(follower, leader):
    """traffic/highway_flow_rl_v03_rewards.required_gap, for numbers or arrays."""
    return np.maximum(2.5 + 1.5 * follower, 2.5 + .3 * follower + follower * follower / 9. - leader * leader / 18.)


def front_need(u, front_speed, s=SETTINGS):
    """The smallest bumper gap to a new front car at `front_speed` that the environment's projected mask (v04) and v3's
    new-front test (lane_change_ok) accept with us at `u` (a number or an array)."""
    t = v3.SETTINGS
    u = np.asarray(u, dtype=float)
    mask = required(u, front_speed) + np.maximum(0., (u - front_speed) * s['maneuver_s'])
    headroom = 2.5 + 1.5 * u + 2. * (u + t['new_front_margin_m_s'] - front_speed)
    desired = t['idm_min_gap_m'] + np.maximum(0., u * t['idm_time_gap_s'] + u * (u - front_speed)
                                              / (2. * math.sqrt(t['idm_max_m_s2'] * t['idm_comfort_m_s2'])))
    idm = desired / math.sqrt(1. - t['new_front_idm_m_s2'] / t['idm_max_m_s2'])
    return np.maximum(np.maximum(mask, headroom), idm)


def rear_need(u, rear_speed, s=SETTINGS):
    """The smallest bumper gap to a new rear car at `rear_speed` that the environment's projected mask (v04) and v3's
    MOBIL safety test (lane_change_ok) accept with us at `u` (a number or an array)."""
    t = v3.SETTINGS
    u = np.asarray(u, dtype=float)
    mask = required(rear_speed, u) + np.maximum(0., (rear_speed - u) * s['maneuver_s'])
    a, b = t['background_accel_m_s2'], t['background_decel_m_s2']
    desired = t['background_min_gap_m'] + np.maximum(0., rear_speed * t['background_tau_s']
                                                     + rear_speed * (rear_speed - u) / (2. * math.sqrt(a * b)))
    free = 1. - (rear_speed / np.maximum(np.maximum(rear_speed, u), 1.)) ** 4
    mobil = desired / np.sqrt(free + t['mobil_safe_m_s2'] / a)
    return np.maximum(mask, mobil)


def neighbours(stream, length):
    """The nearest front and rear car of the stream as the environment's neighbour records (None beyond its range).
    `stream`: [dict(id, d, speed, length)], d = the car's front bumper ahead of ours (negative behind)."""
    front = min((c for c in stream if c['d'] >= 0.), key=lambda c: c['d'], default=None)
    rear = max((c for c in stream if c['d'] < 0.), key=lambda c: c['d'], default=None)
    out = {}
    for name, car, gap in (('front', front, None if front is None else max(0., front['d'] - front['length'])),
                           ('rear', rear, None if rear is None else max(0., -rear['d'] - length))):
        out[name] = None if car is None or gap > SETTINGS['lane_visible_m'] else dict(car, bumper_gap_m=gap)
    return out


def accepted(speed, length, stream):
    """Whether the environment's projected mask and v3's lane-change test accept the stream's nearest front and rear
    cars now (the change the car could ask for now), and the record."""
    near = neighbours(stream, length)
    records = {name: None if car is None else dict(bumper_gap_m=car['bumper_gap_m'],
                                                   relative_speed_m_s=car['speed'] - speed)
               for name, car in near.items()}
    mask = maneuver_gap_evidence(speed, records)['permitted']
    safe, _ = v3.lane_change_ok(speed, records['front'], records['rear'])
    return bool(mask and safe), dict(
        ok=bool(mask and safe), mask=bool(mask), safe=bool(safe),
        front=None if near['front'] is None else near['front']['id'],
        rear=None if near['rear'] is None else near['rear']['id'],
        front_gap=None if near['front'] is None else round(near['front']['bumper_gap_m'], 2),
        rear_gap=None if near['rear'] is None else round(near['rear']['bumper_gap_m'], 2))


# --------------------------------------------------------------------------- the merge planner

def profiles(speed, distance, free, s=SETTINGS):
    """The planner's speed profiles: (u, v, x) with u the merge speeds tried and v, x [u, step] the car's speed and
    distance travelled every 0.1 s for lane_horizon_s: speed changing toward u at lane_up/lane_down (v3's free term
    with v14's target), braked by v3's lane-end rule once stopping lane_end_margin_m before the end needs
    lane_end_start_m_s2 (the constant deceleration that stops there, at most 4.5 m/s^2), never below 0."""
    t = v3.SETTINGS
    step = s['lane_speed_step_m_s']
    tried = {round(speed, 6)} | {k * step for k in range(int(round(s['lane_min_speed_m_s'] / step)),
                                                         int(free / step) + 1)}
    u = np.array(sorted(value for value in tried if value <= free + 1e-9) or [speed], dtype=float)
    n = int(round(s['lane_horizon_s'] / v3.DT)) + 1
    v, x = np.empty((len(u), n)), np.zeros((len(u), n))
    v[:, 0] = speed
    for k in range(1, n):
        vk, xk = v[:, k - 1], x[:, k - 1]
        a = np.clip(s['free_gain_per_s'] * (u - vk), -s['lane_down_m_s2'], s['lane_up_m_s2'])
        room = distance - t['lane_end_margin_m'] - xk
        needed = np.where(room > .1, vk * vk / (2. * np.maximum(room, .1)), np.inf)
        a = np.where(needed >= t['lane_end_start_m_s2'], np.minimum(a, -np.minimum(needed, 4.5)), a)
        v[:, k] = np.maximum(0., vk + a * v3.DT)
        x[:, k] = xk + (vk + v[:, k]) / 2. * v3.DT
    return u, v, x


def plan_merge(speed, length, distance, stream, own=None, free=v3.SETTINGS['free_road_m_s'], keep=None,
               s=SETTINGS):
    """The merge into a gap of the stream at the speed closest to the gap's: (plan or None, the number of gaps with
    an accepted step).

    speed, length: the car's; distance: to the end of its lane (front bumper; math.inf without one); stream:
    [dict(id, d, speed, length)]; own: the car ahead in its own lane as dict(gap, speed) or None; free: the highest
    merge speed; keep: the last chosen gap's key (front id, rear id) or None.
    plan: dict(key, u, T, x, v (the speed at the merge), gap_speed)."""
    u, v, x = profiles(speed, distance, free, s)
    times = np.arange(v.shape[1]) * v3.DT
    behind = np.ones(v.shape, dtype=bool)
    if own is not None:
        behind = np.logical_and.accumulate(
            own['gap'] + own['speed'] * times - x >= s['lane_follow_gap_m'] + s['lane_follow_time_s'] * v, axis=1)
    cars = sorted(stream, key=lambda c: c['d'])
    gaps = [(cars[i + 1] if i + 1 < len(cars) else None, cars[i] if i >= 0 else None) for i in range(-1, len(cars))]
    reach = s['lane_visible_m'] + 1e-6
    choices = {}
    for front, rear in gaps:
        ok = behind.copy()
        if front is not None:
            ok &= front['d'] - front['length'] + front['speed'] * times - x >= np.minimum(
                front_need(v, front['speed'], s), reach)
        if rear is not None:
            ok &= x - length - rear['d'] - rear['speed'] * times >= np.minimum(rear_need(v, rear['speed'], s), reach)
        rows = np.flatnonzero(ok.any(axis=1))
        if not len(rows):
            continue
        first = ok[rows].argmax(axis=1)
        key = (None if front is None else front['id'], None if rear is None else rear['id'])
        gap_speed = front['speed'] if front is not None else rear['speed'] if rear is not None else free
        options = [dict(key=key, u=float(u[i]), T=float(times[k]), x=float(x[i, k]), v=float(v[i, k]),
                        gap_speed=gap_speed, miss=abs(float(v[i, k]) - gap_speed)) for i, k in zip(rows, first)]
        choices[key] = closest(options, s)
    if not choices:
        return None, 0
    chosen = closest(list(choices.values()), s)
    if keep in choices and choices[keep]['miss'] <= chosen['miss'] + s['lane_keep_m_s'] + 1e-9:
        chosen = choices[keep]
    return chosen, len(choices)


def closest(options, s=SETTINGS):
    """The option whose merge speed is closest to its gap's speed; of those within lane_match_tie_m_s of the closest,
    the earliest, then the one whose u is closest to the gap's speed."""
    best = min(o['miss'] for o in options)
    return min((o for o in options if o['miss'] <= best + s['lane_match_tie_m_s'] + 1e-9),
               key=lambda o: (o['T'], o['miss'], abs(o['u'] - o['gap_speed'])))


def command(speed, u, s=SETTINGS):
    """The speed target that makes v3's free term ask for the planner's rates toward u."""
    gain = s['free_gain_per_s']
    return min(speed + s['lane_up_m_s2'] / gain, max(speed - s['lane_down_m_s2'] / gain, u))


# --------------------------------------------------------------------------- the driver

class RuleExpert(v11.RuleExpert):
    """Expert v14: v11's driver with a lane mode on plan v16's acceleration-lane roads."""

    def __init__(self, env_source, *, record=True):
        super().__init__(env_source, record=record)
        self._plans, self._check, self._lane = {}, None, None
        function = v11.RuleExpert.decide                     # v8's code object with v11's names
        names = dict(function.__globals__, lane_change_ok=self._lane_change_ok, compose=self._compose)
        copy = types.FunctionType(function.__code__, names, function.__name__, function.__defaults__,
                                  function.__closure__)
        copy.__doc__, copy.__qualname__ = function.__doc__, 'RuleExpert.v11_decide'
        self._v11_decide = types.MethodType(copy, self)

    def _new_episode(self, env):
        if str(getattr(env, 'directory', id(env))) != self._episode:
            self._plans = {}
        super()._new_episode(env)

    def _lane_change_ok(self, speed, front, rear, s=v3.SETTINGS):
        """v3's lane_change_ok; in lane mode also the check of the cars actually there (step 3)."""
        ok, detail = v3.lane_change_ok(speed, front, rear, s)
        if self._check is None:
            return ok, detail
        return ok and self._check['ok'], dict(detail, actual=self._check)

    def _compose(self, *args, merge=False, **kwargs):
        """v11's compose; in lane mode (steps 1 and 2) with v3's IDM spacing instead of the merge spacing."""
        if self._lane is not None and self._lane.get('phase') is not None:
            merge = False
        return v11.compose(*args, merge=merge, **kwargs)

    def _phase(self, env, agent, state):
        """'lane' on an acceleration lane, 'ramp' on a lane that runs into one, else None (lane changes included)."""
        if agent in env.maneuvers or not accel_road(env):
            return None
        graph = env.graph
        if graph.identity(state['lane_id']).get('kind') == 'auxiliary':
            return 'lane'
        if any(graph.identity(lane).get('kind') == 'auxiliary' for lane in self._distances(env, agent)):
            return 'ramp'
        return None

    def stream(self, env, agent, state, left):
        """The left lane's cars along the through route within lane_view_m: [dict(id, d, speed, length)], d = the
        car's front bumper ahead of ours (negative behind), ours projected onto the left lane as the environment's
        flow context does. Cars changing lanes count in both lanes they occupy."""
        graph, s = env.graph, SETTINGS
        position = state['lane_position'] / graph.lanes[state['lane_id']]['length'] * graph.lanes[left]['length']
        identity = graph.identity(left)
        ahead = graph.distances(left, position, MAIN_ROUTE, forward=True, limit=s['lane_view_m'])
        behind = graph.distances(left, position, MAIN_ROUTE, forward=False, limit=s['lane_view_m'])
        expanded, aliases = graph.occupancy_states(env.states, agent)
        cars = {}
        for vid, other in expanded.items():
            lane = other['lane_id']
            if vid == agent or (lane not in ahead and lane not in behind) or graph.identity(lane) != identity:
                continue
            if lane in ahead and ahead[lane] + other['lane_position'] >= 0.:
                d = ahead[lane] + other['lane_position']
            elif lane in behind:
                d = -(behind[lane] + graph.lanes[lane]['length'] - other['lane_position'])
            else:
                continue
            real = aliases.get(vid, vid)
            if abs(d) <= s['lane_view_m'] and (real not in cars or abs(d) < abs(cars[real]['d'])):
                cars[real] = dict(id=real, d=d, speed=other['speed'], length=other.get('length', 5.))
        return sorted(cars.values(), key=lambda c: c['d'])

    @staticmethod
    def lane_speed(cars, free):
        """The left lane's speed at the car's position: its front car's, else its rear car's, else the free road."""
        front = min((c for c in cars if c['d'] >= 0.), key=lambda c: c['d'], default=None)
        rear = max((c for c in cars if c['d'] < 0.), key=lambda c: c['d'], default=None)
        return front['speed'] if front is not None else rear['speed'] if rear is not None else free

    def _target(self, env, agent, state):
        """v11's target (the merge plan or the free road); in lane mode steps 1 and 2."""
        phase = self._phase(env, agent, state)
        if phase is None:
            self._lane = dict(phase=None) if accel_road(env) else None
            return super()._target(env, agent, state)
        free = self._free_road(state)
        if phase == 'ramp':
            self._lane = dict(phase='ramp', target=round(free, 4))
            return free, 'lane_mode'
        left, _ = env.graph.adjacent(state['lane_id'], 1)
        previous = self._plans.get(agent) or {}
        if left is None:
            target = previous.get('target', free)
            self._lane = dict(phase='lane', left=None, target=round(target, 4))
            return target, 'lane_mode'
        speed, length = state['speed'], state.get('length', 5.)
        cars = self.stream(env, agent, state, left)
        lane_speed = self.lane_speed(cars, free)
        _, self._check = accepted(speed, length, cars)
        own = env._context(agent)['neighbors']['own']['front']
        own = None if not own else dict(gap=own['bumper_gap_m'], speed=max(0., speed + own['relative_speed_m_s']))
        distance = env.merge_distance(state)
        plan, feasible = plan_merge(speed, length, math.inf if distance is None else distance, cars, own, free,
                                    previous.get('key'))
        target = command(speed, plan['u'] if plan is not None else lane_speed)
        self._plans[agent] = dict(key=None if plan is None else plan['key'], target=target)
        self._lane = dict(phase='lane', left=left, lane_speed=round(lane_speed, 3), target=round(target, 4),
                          gaps=feasible, check=self._check, plan=None if plan is None else dict(
                              front=plan['key'][0], rear=plan['key'][1], u=round(plan['u'], 3),
                              T=round(plan['T'], 2), x=round(plan['x'], 2), v=round(plan['v'], 3),
                              gap_speed=round(plan['gap_speed'], 3)))
        return target, 'lane_mode'

    def decide(self, env, agent, ceiling):
        """One car's (request m/s^2, lane delta, record): v11's, with the lane mode on acceleration-lane roads."""
        self._check, self._lane = None, None
        try:
            request, lane, record = self._v11_decide(env, agent, ceiling)
            if self._lane is None:
                return request, lane, record                     # not an acceleration-lane road: v11's, unchanged
            return request, lane, dict(record, lane_mode=self._lane)
        finally:
            self._check, self._lane = None, None
