"""Options 4 and 5 of December 3, 2026: the planner steers a merging car at a lane end, and names the helper.

The user, after step gw-01: "ok suggest some solutions", then "do 1 4 5". Cooperative planner plan v01's phase 2
(merging-car mode) at the I-110 lane end only. A labelled test, not adopted.

`Steer` is the watch driver (experiments/hivemind_planner_watch.Watch: driver v05 with the planner beside it) with
two changes, both at a lane end a car of ours must leave (v12's record has `mandatory` and no maneuver yet):

4. **The plan's speed becomes a target that can only slow the car.** The last `chosen` plan for the car (made every
   0.5 s, `planner.jsonl`) gives a speed at each moment; the decision adds the term
   (v_plan(t + `lead_s`) - v) / `lead_s`, never under -`brake_m_s2`, to v12's own terms. v12's compose takes the
   smallest term (traffic/v16_rule_expert_v5.compose), so the plan can hold the car back to line it up with the
   gap it chose but never asks more than v12 would. It aims no lower than the environment's acceptance target less
   `band_margin_m_s` (the merge gate grades |speed - that target| <= 2 m/s: code check steer-check-01 found the
   plan holding cars back to a speed match of 0.64-0.69 against the gate's 0.90), and a car already at or under
   that floor is not steered at all (check steer-check-02: a positive plan term still capped the car's climb under
   v12's own, so it trailed a rising target by more than 2 m/s). The lane change itself is still v12's: its own test and the
   environment's mask at their 1.5 s rules decide when the car moves. A plan older than `stale_s`, a decision with
   no chosen plan, or a maneuver under way ends the steering.
5. **The car behind the planned gap makes room, when it is ours.** v05's call to a helper at a lane end
   (traffic/hivemind_driver._beside_need, _ahead_need) asks a group of nearby cars and confirms the best `rear`
   offer. Here, when the plan's gap has a car of ours behind it, the need names that car (`helper`): v05's own
   hook (traffic/hivemind_driver._ask) then asks it alone. The helper's behaviour is v05's (traffic/hivemind_ghost:
   aim for the gap the environment requires, brake at most 1.0 m/s^2, 0.5 with a human close behind). A human car
   behind the gap is never asked; v05's group call is left as it is then.

Everything else is driver v05's. The steering is counted in the episode's `hivemind` report under `steer`.
Driver: `rule:hivemind-v08-steer`.
"""
from __future__ import annotations

import bisect

from experiments.hivemind_planner_watch import Watch

STEER = 'rule:hivemind-v08-steer'
SETTINGS = dict(lead_s=1.0, brake_m_s2=2.0, stale_s=1.0, band_margin_m_s=1.0)


def planned_speed(profile, elapsed):
    """The plan's speed `elapsed` seconds after it was made ([[t, x, v], ...], straight lines between points; the
    last point's speed after the end)."""
    times = [p[0] for p in profile]
    i = bisect.bisect_right(times, elapsed)
    if i <= 0:
        return profile[0][2]
    if i >= len(profile):
        return profile[-1][2]
    (t0, _, v0), (t1, _, v1) = profile[i - 1], profile[i]
    return v0 + (v1 - v0) * (elapsed - t0) / max(t1 - t0, 1e-9)


def plan_term(profile, elapsed, speed, floor=None, s=SETTINGS):
    """The steering term (m/s^2) of option 4: toward the plan's speed `lead_s` ahead, never under -brake_m_s2.
    `floor`: the lowest speed the term may aim for (the merge gate's band, see `Steer._band_floor`)."""
    target = planned_speed(profile, elapsed + s['lead_s'])
    if floor is not None:
        target = max(target, floor)
    return max(-s['brake_m_s2'], (target - speed) / s['lead_s'])


class Steer(Watch):
    """The watch driver with the plan steering the merging car and naming its helper. See the module text."""

    def __init__(self, *args, name=STEER, **kwargs):
        super().__init__(*args, name=name, **kwargs)

    def _start(self):
        super()._start()
        self._steer, self._last_named = {}, {}
        self._steer_log = dict(plans=0, steered=0, binding=0, slowest_m_s2=None, ended_stale=0, ended_maneuver=0,
                               ended_no_plan=0, floored=0, under_floor=0, helpers_named=0,
                               named=[])

    # option 4 ---------------------------------------------------------------------------------------------
    def decide(self, env, agent, ceiling):
        term = self._steer_term(env, agent)
        names = type(self).v11_decide.__globals__
        original = names['compose']
        seen = {}
        if term is not None:
            def compose(*args, extra=None, **kwargs):
                request, terms = original(*args, extra=dict(extra or {}, plan=term), **kwargs)
                seen['binding'] = terms.get('plan') is not None and terms['plan'] <= min(terms.values()) + 1e-9
                return request, terms
            names['compose'] = compose
        try:
            result = super().decide(env, agent, ceiling)
        finally:
            names['compose'] = original
        if term is not None:
            log = self._steer_log
            log['steered'] += 1
            log['binding'] += int(bool(seen.get('binding')))
            log['slowest_m_s2'] = term if log['slowest_m_s2'] is None else min(log['slowest_m_s2'], term)
        return result

    def _steer_term(self, env, agent):
        plan = self._steer.get(agent)
        if plan is None:
            return None
        if agent in (getattr(env, 'maneuvers', None) or {}):
            self._steer.pop(agent)
            self._steer_log['ended_maneuver'] += 1
            return None
        elapsed = env.time - plan['t']
        if elapsed > SETTINGS['stale_s'] + 1e-9:
            self._steer.pop(agent)
            self._steer_log['ended_stale'] += 1
            return None
        floor = self._band_floor(env, agent)
        speed = env.states[agent]['speed']
        if floor is not None and speed <= floor:
            self._steer_log['under_floor'] += 1        # at the band's edge already: v12 drives (code check 02)
            return None
        if floor is not None and planned_speed(plan['profile'], elapsed + SETTINGS['lead_s']) < floor:
            self._steer_log['floored'] += 1
        return plan_term(plan['profile'], elapsed, speed, floor)

    @staticmethod
    def _band_floor(env, agent):
        """The merge gate grades a car's speed against the environment's acceptance target (within 2 m/s,
        environments/highway_flow_rl_v04_env.py:97, the reference of environments/highway_flow_rl_v14_env.py:370):
        the plan may hold the car back no further than `band_margin_m_s` under the last one. None if not eligible."""
        reference = (getattr(env, '_reference_targets', None) or {}).get(agent)
        if not reference or not reference.get('eligible') or reference.get('target_m_s') is None:
            return None
        return reference['target_m_s'] - SETTINGS['band_margin_m_s']

    def _watch_plan(self, env, agent, ceiling, record):
        lines = super()._watch_plan(env, agent, ceiling, record)
        for line in lines:
            if line.get('kind') != 'plan' or line.get('task') != 'lane_end':
                continue
            chosen = line.get('chosen')
            if chosen is None or not chosen.get('profile'):
                if self._steer.pop(agent, None) is not None:
                    self._steer_log['ended_no_plan'] += 1
                continue
            self._steer[agent] = dict(t=env.time, profile=chosen['profile'], front=chosen.get('front'),
                                      rear=chosen.get('rear'))
            self._steer_log['plans'] += 1
        return lines

    # option 5 ---------------------------------------------------------------------------------------------
    def _named(self, env, agent, need):
        if need is None:
            return need
        plan = self._steer.get(agent)
        rear = None if plan is None else plan.get('rear')
        if rear is None or rear not in env.agents or rear == agent:
            return need
        if self._last_named.get(agent) != rear:
            self._last_named[agent] = rear
            log = self._steer_log
            log['helpers_named'] += 1
            if len(log['named']) < 40:
                log['named'].append([round(env.time, 2), agent, rear])
        return dict(need, helper=rear)

    def _beside_need(self, env, agent, state, side, changing=False):
        return self._named(env, agent, super()._beside_need(env, agent, state, side, changing))

    def _ahead_need(self, env, agent, state, m):
        return self._named(env, agent, super()._ahead_need(env, agent, state, m))

    def hive_report(self):
        result = super().hive_report()
        result['steer'] = dict(settings=dict(SETTINGS), **self._steer_log)
        return result
