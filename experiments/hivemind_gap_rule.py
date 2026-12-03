"""The lane-change gap rule at another headway: the watch driver with the three 1.5 s checks set to `h` seconds.

The user, December 3, 2026: "make the "safe" limit in a merge a bit tighter so the cars can merge more freely",
then "Yes, measure it" (offline: experiments/hivemind_gap_rule_whatif.py) and "Yes, test 1.0 s" (this: SUMO).

Three checks ask a lane change for 1.5 s of headway; each is replaced here by the same code with `h` in place of 1.5,
and nothing else:

1. the environment's lane mask, environments/i110_merge_env.I110MergeEnv._mask: 2.5 + max(h f, 0.1 f + f^2/9 - l^2/18);
2. the environment's projected check, traffic/highway_flow_rl_v04_rewards.maneuver_gap_evidence (as bound in
   environments/highway_flow_rl_v04_env): the smaller gap of now and 3.1 s on against
   max(2.5 + h f, 2.5 + 0.3 f + f^2/9 - l^2/18);
3. expert v12's own test, traffic/v15_rule_expert.lane_change_ok as v12's decision code binds it: the new leader's
   headroom under l + 0.5 (gap - 2.5 - h v). MOBIL's brake limit for the new follower (1.5 m/s^2) is kept, and so is
   its IDM check behind the new leader (time gap 1.8 s, no harder than -1.5 m/s^2), which at equal speeds lets a car
   in about 1.2 s behind its new leader: the floor under h = 1.0.

Every other layer of the mask (cool-down, internal lanes, runway, the merge-speed gate, a running maneuver) and every
other use of 1.5 s (car following, SUMO's own vehicle types, the merge gate's grading) is untouched.

The replacement is made only for the length of one call (the environment's `_mask`, the driver's `decide`) and
undone after it, so another driver in the same worker process (the benchmark's parity car) never sees it. Drivers:
`rule:hivemind-v07-watch-gap15` (h = 1.5: must drive exactly as v05, a check of the machinery) and
`rule:hivemind-v07-watch-gap10` (h = 1.0).
"""
from __future__ import annotations

import math
import types
from contextlib import contextmanager

import environments.highway_flow_rl_v04_env as V04ENV
from environments.i110_merge_env import I110MergeEnv
from experiments.hivemind_planner_watch import Watch
from traffic import v15_rule_expert as v3
from traffic.highway_flow_rl_v04_rewards import finite

GAP15, GAP10 = 'rule:hivemind-v07-watch-gap15', 'rule:hivemind-v07-watch-gap10'
HEADWAY = {GAP15: 1.5, GAP10: 1.0}
_ORIGINAL_MASK = I110MergeEnv._mask
_ORIGINAL_EVIDENCE = V04ENV.maneuver_gap_evidence


def required_gap(follower, leader, h):
    """traffic/highway_flow_rl_v03_rewards.required_gap with h for 1.5."""
    return max(2.5 + h * follower, 2.5 + .3 * follower + follower * follower / 9. - leader * leader / 18.)


def evidence(h):
    """maneuver_gap_evidence (traffic/highway_flow_rl_v04_rewards.py:27-51) with required_gap at h."""
    def maneuver_gap_evidence(speed, neighbors, duration=3.1):
        result = dict(permitted=True, horizon_s=duration, checks={})
        if not finite(speed) or speed < 0:
            return dict(result, permitted=False, reason='invalid_speed')
        for direction in ('front', 'rear'):
            other = neighbors.get(direction)
            if other is None:
                continue
            gap, relative = other.get('bumper_gap_m'), other.get('relative_speed_m_s')
            if not finite(gap) or not finite(relative) or gap < 0 or speed + relative < -1e-6:
                return dict(result, permitted=False, reason='invalid_neighbor')
            other_speed = max(0., speed + relative)
            follower, leader = (speed, other_speed) if direction == 'front' else (other_speed, speed)
            end_gap = gap + (relative if direction == 'front' else -relative) * duration
            need = required_gap(follower, leader, h)
            permitted = min(gap, end_gap) >= need
            result['checks'][direction] = dict(current_gap_m=gap, projected_gap_m=end_gap,
                                               required_gap_m=need, permitted=permitted)
            result['permitted'] &= permitted
        return result
    return maneuver_gap_evidence


def base_mask(h):
    """I110MergeEnv._mask (environments/i110_merge_env.py:223-238) with h for 1.5."""
    def _mask(self, a, context):
        s = self.states[a]; mask = [0., 1., 0.]
        if self.graph.lanes[s['lane_id']]['internal'] or self.time - self.last_change[a] < 5: return mask
        for label, idx in [('right', 0), ('left', 2)]:
            if not context['lane_exists'][label] or not context['adjacent_context_known']: continue
            neighbors = context['neighbors'][label]
            safe = True
            for direction in ('front', 'rear'):
                n = neighbors[direction]
                if n:
                    follower = s['speed'] if direction == 'front' else max(0., s['speed'] + n['relative_speed_m_s'])
                    leader = max(0., s['speed'] + n['relative_speed_m_s']) if direction == 'front' else s['speed']
                    required = 2.5 + max(h * follower, follower * .1 + follower * follower / 9 - leader * leader / 18)
                    safe &= n['bumper_gap_m'] >= required
            if safe: mask[idx] = 1.
        return mask
    return _mask


def lane_change_ok(h):
    """v3.lane_change_ok (traffic/v15_rule_expert.py:357-367) with bound_speed's 1.5 at h; MOBIL unchanged."""
    def ok(speed, front, rear, s=v3.SETTINGS):
        safe, response = v3.mobil_safe(speed, rear, s)
        headroom = None
        if front:
            leader = v3._speed(dict(speed=speed), front)
            headroom = max(0., leader + .5 * (front['bumper_gap_m'] - 2.5 - h * speed)) - speed
            safe = safe and headroom >= s['new_front_margin_m_s'] \
                and v3.idm_interaction(speed, leader, front['bumper_gap_m']) >= s['new_front_idm_m_s2']
        return safe, dict(follower_response=response, front_headroom=headroom)
    return ok


_DEPTH = [0]                        # environment_rules nests (the step calls the wrapped refusal check)


@contextmanager
def environment_rules(h):
    """The environment's two checks at h, for the length of the outermost block."""
    if _DEPTH[0] == 0:
        I110MergeEnv._mask, V04ENV.maneuver_gap_evidence = base_mask(h), evidence(h)
    _DEPTH[0] += 1
    try:
        yield
    finally:
        _DEPTH[0] -= 1
        if _DEPTH[0] == 0:
            I110MergeEnv._mask, V04ENV.maneuver_gap_evidence = _ORIGINAL_MASK, _ORIGINAL_EVIDENCE


@contextmanager
def driver_rule(names, h):
    """v12's lane_change_ok at h in the globals its decision code reads (`names`), for the length of the block."""
    original = names['lane_change_ok']
    names['lane_change_ok'] = lane_change_ok(h)
    try:
        yield
    finally:
        names['lane_change_ok'] = original


# The environment's methods that read the two checks: the mask (observations, the driver), the refusal of a lane
# request (`_lane_rejection_causes`, which calls the projected check again by itself: code check gap-check-01 found
# agent_0's request on row 181 refused there for 5.6 s) and the step that calls both
WRAPPED = ('_mask', '_lane_rejection_causes', 'step')


def wrap(env, h):
    """This episode's environment only: each of `WRAPPED` runs with the environment's two checks at h."""
    for name in WRAPPED:
        parent = getattr(type(env), name)

        def method(this, *args, _parent=parent, **kwargs):
            with environment_rules(h):
                return _parent(this, *args, **kwargs)
        setattr(env, name, types.MethodType(method, env))
    env._gap_rule_s = h


class GapWatch(Watch):
    """The watch driver with the lane-change gap rule at `HEADWAY[name]` seconds. See the module text."""

    def __init__(self, *args, name=GAP10, **kwargs):
        super().__init__(*args, name=name, **kwargs)
        self.headway_s = HEADWAY[name]

    def _new_episode(self, env):
        super()._new_episode(env)
        if getattr(env, '_gap_rule_s', None) != self.headway_s:
            wrap(env, self.headway_s)

    def decide(self, env, agent, ceiling):
        with driver_rule(type(self).v11_decide.__globals__, self.headway_s):
            return super().decide(env, agent, ceiling)
