"""Option 1 of December 3, 2026: after a lane change, the 1.5 s following rule is relaxed for a few seconds.

The user, after step gw-01 (documentation/hivemind-planner-phase1-results-v01.md): "ok suggest some solutions",
then "do 1 4 5". This is option 1, a labelled test of an environment option, not adopted.

gw-01 found that with the 1.0 s lane-change rule a car enters about 1.2 s behind its new leader and the
environment's following guard (environments/highway_stage1_env.acceleration_constraints: speed <= vL + 0.5 (gap -
2.5 - 1.5 v)) at once caps the request at -4.5 m/s^2; that cap skips v12's 0.3 m/s^2-per-decision rate limit
(traffic/v16_rule_expert_v5.compose), so the request jumps and three gates fail together.

Here, for `ramp_s` seconds after a car's lane change, the 1.5 in two places is replaced by a headway h that starts
at the car's own time gap to its new leader when the environment's lane-change maneuver starts (never
under `floor_s`) and rises in a straight line to 1.5:

1. the environment's following guard (both module copies the step and the observations read, as
   environments/hivemind_env.HivemindEnv._drive_limited swaps them), so the guard's ceiling follows h;
2. expert v12's own following term (traffic/v15_rule_expert.bound_term, as traffic/v16_rule_expert_v5.compose reads
   it): the same bound with h, and its rate 1 + 0.5 h in place of 1.75.

The relaxation ends for that change, back to 1.5 s at once, if the leader changes or is slower than the car by more
than `slower_m_s`. Everything else is untouched: the lane-change rules are those of driver
`rule:hivemind-v07-watch-gap10` (experiments/hivemind_gap_rule.py, 1.0 s), the environment's speed target and every
grade (the merge gate's speed reference included) keep 1.5 s, and so do the human cars in SUMO. Our cars run SUMO
speed mode 96 (traffic/highway_flow_rl_v14_rewards.CONTROL), so SUMO's own Krauss spacing does not act on them.

Driver: `rule:hivemind-v07-watch-gap10-relax`. With `floor_s` 1.5 nothing changes (tests check this).
"""
from __future__ import annotations

import math
import types
from contextlib import contextmanager

import numpy as np

from environments import highway_environment_v05 as _v05_module
from environments import highway_flow_env as _flow_module
from experiments.hivemind_gap_rule import GapWatch
from experiments.hivemind_planner_watch import Watch
from traffic import v16_rule_expert_v5 as _v5

RELAX = 'rule:hivemind-v07-watch-gap10-relax'
SETTINGS = dict(floor_s=1.0, ramp_s=6.0, slower_m_s=1.0, base_s=1.5)
_MODULES = (_v05_module, _flow_module)
_ORIGINAL_BOUND_TERM = _v5.bound_term


def ramp(h0, elapsed, s=SETTINGS):
    """The headway `elapsed` seconds after a change that entered at h0: a straight line from h0 to 1.5 s."""
    return h0 + (s['base_s'] - h0) * min(1., max(0., elapsed / s['ramp_s']))


class Relaxation:
    """One episode's relaxations, by car: dict(since=time of the change, h0, leader id, ended)."""

    def __init__(self, env, s=SETTINGS):
        self.env, self.s, self.cars = env, dict(s), {}
        self.log = dict(changes=0, entered=0, relaxed_decisions=0, ended_slower=0, ended_leader=0, min_headway_s=None,
                        entry_headways_s=[])

    def headway(self, car, speed, front):
        """The headway the following rule uses for `car` now (1.5 s outside a relaxation).

        A relaxation starts with the environment's lane-change maneuver (`env.maneuvers[car]['started_at']`,
        environments/highway_environment_v05.py): from that decision on the environment takes the target lane's
        leader as the car's leader (code check relax-check-04, row 181: agent_0's maneuver began at 13.7 s, its
        guard asked -18 m/s^2 at 13.8 s, its lane id changed only at 15.2 s and the maneuver ended at 16.7 s). The
        entry headway is read at the first look with a leader after the start."""
        s, env = self.s, self.env
        if car is None:
            return s['base_s']
        maneuver = (getattr(env, 'maneuvers', None) or {}).get(car)
        started = None if maneuver is None else maneuver.get('started_at')
        rec = self.cars.get(car)
        if started is not None and (rec is None or rec['since'] != started):
            self.log['changes'] += 1
            rec = self.cars[car] = dict(since=started, entered=None, h0=None, leader=None, ended=False)
        if rec is None or rec['ended']:
            return s['base_s']
        if rec['entered'] is None:
            if not front:
                if env.time - rec['since'] > s['ramp_s'] + 1e-9:
                    rec['ended'] = True
                return s['base_s']
            entry = (front['bumper_gap_m'] - 2.5) / max(speed, 1.)
            rec.update(entered=env.time, h0=min(s['base_s'], max(s['floor_s'], entry)), leader=front.get('id'))
            self.log['entered'] += 1
            self.log['entry_headways_s'].append(round(entry, 3))
        elapsed = env.time - rec['entered']
        if elapsed > s['ramp_s'] + 1e-9:
            return s['base_s']
        if not front or front.get('id') != rec['leader']:
            rec['ended'] = True
            self.log['ended_leader'] += 1
            return s['base_s']
        if front['relative_speed_m_s'] < -s['slower_m_s']:
            rec['ended'] = True
            self.log['ended_slower'] += 1
            return s['base_s']
        h = ramp(rec['h0'], elapsed, s)
        if h < s['base_s'] - 1e-9:
            self.log['relaxed_decisions'] += 1
            low = self.log['min_headway_s']
            self.log['min_headway_s'] = h if low is None else min(low, h)
        return h

    def car_of(self, state):
        car = state.get('id')
        if car is None:
            car = next((name for name, other in self.env.states.items() if other is state), None)
        return car


def following(speed, front, h):
    """The environment's following bound (m/s^2, before the clip) at headway h."""
    leader = max(0., speed + front['relative_speed_m_s'])
    safe = max(0., leader + .5 * (front['bumper_gap_m'] - 2.5 - h * speed))
    return (safe - speed) / .1


def relaxed_constraints(current, relaxation):
    """`current` (an acceleration_constraints function) with its following bound at the car's headway."""
    def constraints(state, front, merge_distance):
        bounds, ceiling = current(state, front, merge_distance)
        if not front or bounds.get('following') is None:
            return bounds, ceiling
        h = relaxation.headway(relaxation.car_of(state), state['speed'], front)
        if h >= relaxation.s['base_s'] - 1e-9:
            return bounds, ceiling
        # only ever loosens: a bound already looser (the gap table's, between two of our cars) is kept
        bounds = dict(bounds, following=max(bounds['following'], following(state['speed'], front, h)))
        return bounds, float(np.clip(min(2., *(v for v in bounds.values() if v is not None)), -4.5, 2.))
    return constraints


def bound_term(h):
    """traffic/v15_rule_expert.bound_term with the 1.5 s headway at h (its rate 1 + 0.5 h)."""
    def term(speed, leader_speed, leader_acceleration, gap, s=_v5.SETTINGS):
        headroom = max(0., leader_speed + .5 * (gap - 2.5 - h * speed)) - speed
        wanted = (leader_acceleration + .5 * (leader_speed - speed)
                  + s['bound_gain_per_s'] * (headroom - s['bound_margin_m_s'])) / (1. + .5 * h)
        return max(s['bound_floor_m_s2'], wanted), headroom
    return term


@contextmanager
def driver_bound(h):
    """v12's following term at h for the length of the block (the module v12's compose reads it from)."""
    original = _v5.bound_term
    if h < SETTINGS['base_s'] - 1e-9:
        _v5.bound_term = bound_term(h)
    try:
        yield
    finally:
        _v5.bound_term = original


def wrap(env, s=SETTINGS):
    """This episode's environment only: its guard runs with the relaxation (inside its own `_drive_limited`)."""
    relaxation = env._relaxation = Relaxation(env, s)
    parent = type(env)._drive_limited
    depth = [0]

    @contextmanager
    def limited(this):
        with parent(this):
            if depth[0]:
                depth[0] += 1
                try:
                    yield
                finally:
                    depth[0] -= 1
                return
            before = tuple(module.acceleration_constraints for module in _MODULES)
            for module, function in zip(_MODULES, before):
                module.acceleration_constraints = relaxed_constraints(function, relaxation)
            depth[0] += 1
            try:
                yield
            finally:
                depth[0] -= 1
                for module, function in zip(_MODULES, before):
                    module.acceleration_constraints = function
    env._drive_limited = types.MethodType(limited, env)

    report = type(env).report

    def with_log(this):
        result = report(this)
        result['spacing_relaxation'] = dict(settings=dict(relaxation.s), **relaxation.log)
        return result
    env.report = types.MethodType(with_log, env)
    return relaxation


class RelaxWatch(GapWatch):
    """The 1.0 s lane-change rule (GapWatch) with the following rule relaxed after a change. See the module text."""

    def __init__(self, *args, name=RELAX, **kwargs):
        Watch.__init__(self, *args, name=name, **kwargs)
        self.headway_s = 1.0

    def _new_episode(self, env):
        super()._new_episode(env)
        if getattr(env, '_relaxation', None) is None or env._relaxation.env is not env:
            wrap(env)

    def decide(self, env, agent, ceiling):
        relaxation = getattr(env, '_relaxation', None)
        h = SETTINGS['base_s']
        if relaxation is not None:
            state = env.states[agent]
            front = env._context(agent)['neighbors']['own']['front']
            h = relaxation.headway(agent, state['speed'], front)
        with driver_bound(h):
            return super().decide(env, agent, ceiling)
