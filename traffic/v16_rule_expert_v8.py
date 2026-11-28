"""The v16 rule expert v8: expert v5 with a run-up toward its planned arrival while it waits at a yield entry.

Plan v16; the user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going
until the vehicle can pass atleast 90%". Experts v3 (traffic/v15_rule_expert.py), v5 (traffic/v16_rule_expert_v5.py),
v6 and v7 are unchanged: v8 is a new driver id built on v5, which it imports and does not modify. Everything v8 doesn't
name below is v5's: the gap it waits for, the arrival time, when it commits, the dilemma rule and every other term.
Expert v9 (traffic/v16_rule_expert_v9.py) uses this decide with v7's gap selection.

Why (v5's SUMO records on the 154 development rows, re-graded with experiments/v15_regrade.py). The gate grades a
merging car's speed against a band around its follow reference, which restarts at the car's own speed whenever the gap
planner's road target comes back above it, then rises at the drive ceiling (about 1.3 m/s^2). Once v5 commits, its
run-up is held to about the same rate (the same drive ceiling, after a jerk-limited start), so a car that is more than
2 m/s behind the reference when it commits stays behind until it crosses the line: of v5's 13 merge-quality failures,
9 miss most of their samples between the commit and the line. On held-out row 11 (now development-c row 11) v5 held
about 6 m/s toward its planned arrival, and IDM behind the virtual stopped car at the line slowed it to 5.1 m/s while
the restarted reference rose to 7.0; the jerk-limited start of the run-up then left it 2.2 m/s behind (22 of 160
samples missed, 16 allowed).

The change, only while the car waits at a yield entry (v3's junction record says not committed):
1. **A run-up toward the planned arrival.** In the last `wait_run_up_s` (3.0 s) before v5's planned arrival at the
   stop line, the car asks for the constant acceleration that reaches the line exactly at that arrival (recomputed
   every decision), without v3's stop-line IDM term, as long as that acceleration is at least `wait_on_time_m_s2`
   (-0.5 m/s^2); a car further ahead of schedule, or further from its arrival, holds as v5 does. The planned arrival
   never moves earlier, and v5's own commit (its run-up from where the car is would not arrive before the planned
   time) takes over as before.
Two drafts were tried in uncharged two-row checks and dropped before any charged run (their code is not kept):
- a gentler waiting brake (-2.0 m/s^2): on development-c row 39 the faster car committed ahead of main_6 (IDM response
  -1.94 m/s^2 at the line) and main_6 braked at -4.27 m/s^2 9.6 s later (a cut-in event v5 does not have there);
- a slower hold that left room for a 3 s run-up at 1.2 m/s^2 (at least 0.3 m/s): on development-b rows 36 and 38 and
  development-c row 39 the later arrival added a mainline car to wait for (0.671, 0.689 and 0.82 of samples; v5 0.888,
  0.894 and 0.851); it passed development-c row 11 (0.994).

Every decision is recorded as v5's are (expert.jsonl), plus `wait` (the phase, hold speed or run-up acceleration).

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

import math

from traffic import v16_rule_expert_v5 as v5
from traffic.v15_rule_expert import (_speed, curve_cap, idm_interaction, lane_change_ok, lane_end_term,
                                     mobil_incentive)
from traffic.v16_rule_expert_v5 import compose, merging

DRIVER = 'rule:expert-v8'
SETTINGS = dict(v5.SETTINGS,
                wait_run_up_s=3.0,          # v8 change 1: how long before the planned arrival the run-up starts
                wait_on_time_m_s2=-0.5)     # v8 change 1: the run-up holds while its acceleration is at least this
NEW_SETTINGS = ('wait_run_up_s', 'wait_on_time_m_s2')


def wait_profile(speed, stop, arrive, hold, s=SETTINGS):
    """v8 change 1: how a waiting car moves now, from its speed, the distance `stop` to the stop line, the time `arrive`
    until v5's planned arrival there and v5's hold speed. Returns dict(phase='run_up', a=the constant acceleration that
    reaches the line at the planned arrival) in the last wait_run_up_s while that acceleration is at least
    wait_on_time_m_s2, else dict(phase='hold', hold_m_s=v5's hold)."""
    tau = max(0., arrive)
    if .1 < tau <= s['wait_run_up_s'] + 1e-9:
        a = 2. * (stop - speed * tau) / (tau * tau)
        if a >= s['wait_on_time_m_s2']:
            return dict(phase='run_up', hold_m_s=None, a=a)
    return dict(phase='hold', hold_m_s=hold, a=None)


class RuleExpert(v5.RuleExpert):
    """Expert v8: v5's driver with v8's planned run-up while it waits at a yield entry (change 1)."""

    def decide(self, env, agent, ceiling):
        """One car's (request m/s^2, lane delta, record): v5's decide (traffic/v16_rule_expert_v5.RuleExpert.decide,
        copied) with v8's waiting branch (change 1). The changed lines are marked v8."""
        from traffic.highway_flow_context import flow_context
        s = SETTINGS
        state = env.states[agent]
        speed, measured = state['speed'], state.get('acceleration', 0.)
        context = env._context(agent)
        neighbors = context['neighbors']
        own_front = neighbors['own']['front']
        target, source = self._target(env, agent, state)
        plan_target = target
        cap = curve_cap(self._curve_points(env, agent, state))
        in_maneuver = agent in env.maneuvers
        mask = env._mask(agent, context)
        flow = flow_context(env.graph, state, env.states)
        leaders_ahead, rears = self.projections(env, agent)

        junction = self._junction(env, agent, state, flow['entry'], rears, in_maneuver)
        extra = {}
        waiting = None                                                                                # v8
        if junction is not None:
            if junction['committed'] and junction['rear'] is not None:
                target = max(target, min(self._free_road(state), speed))
            elif not junction['committed']:
                waiting = wait_profile(speed, junction['stop_line'], junction['arrive_s'],            # v8: change 1
                                       junction['hold_m_s'], s)                                       # v8: change 1
                if waiting['phase'] == 'run_up':                                                      # v8: change 1
                    target = speed + waiting['a'] / s['free_gain_per_s']                              # v8: change 1
                else:                                                                                 # v8: change 1
                    target = min(target, waiting['hold_m_s'])                                         # v8: change 1
                    extra['stop_line'] = idm_interaction(
                        speed, 0., junction['stop_line'] + s['idm_min_gap_m'] - s['stop_line_margin_m'])
        target = min(target, cap)

        own_route = flow['corridors']['own']['route']
        mandatory = None
        if own_route.get('known') and not own_route.get('reachable', True):
            for side, delta in (('left', 1), ('right', -1)):
                route = flow['corridors'][side]['route']
                if flow['corridors'][side]['lane_id'] is not None and route.get('reachable'):
                    if mandatory is None or delta == int(flow['entry'].get('lane_delta') or 0):
                        mandatory = delta
        lane, reason, safety = 0, None, None
        if not in_maneuver:
            candidates = []
            if mandatory is not None:
                candidates.append((mandatory, 'mandatory'))
            elif env.task == 'passing' and own_front and own_front['bumper_gap_m'] <= s['pass_range_m'] \
                    and _speed(state, own_front) < plan_target - s['pass_slower_m_s']:
                for side, delta in (('left', 1), ('right', -1)):
                    if not context['lane_exists'][side] or not flow['corridors'][side]['route'].get('reachable'):
                        continue
                    gain = mobil_incentive(speed, plan_target, own_front, neighbors[side]['front'], neighbors[side]['rear'])
                    if gain > s['mobil_threshold_m_s2']:
                        candidates.append((delta, 'passing'))
            for delta, why in candidates:
                side = 'left' if delta > 0 else 'right'
                ok, detail = lane_change_ok(speed, neighbors[side]['front'], neighbors[side]['rear'])
                safety = dict(delta=delta, safe=ok, mask=bool(mask[delta + 1]), **detail)
                if ok and mask[delta + 1]:
                    lane, reason = delta, why
                    break

        def leader(neighbor):
            other = env.states.get(neighbor.get('id')) if neighbor.get('id') else None
            return (_speed(state, neighbor), neighbor['bumper_gap_m'], (other or {}).get('acceleration', 0.))
        leaders, named = [], []
        if own_front and own_front['bumper_gap_m'] <= s['idm_range_m']:
            leaders.append(leader(own_front))
            named.append(('own', own_front.get('id'), round(own_front['bumper_gap_m'], 2)))
        maneuver = env.maneuvers.get(agent) if in_maneuver else None
        if maneuver is not None:
            lanes = {maneuver['source_identity']: 'source', maneuver['target_identity']: 'target'}
            seen = {own_front.get('id')} if own_front else set()
            for side in ('own', 'left', 'right'):
                corridor = flow['corridors'].get(side) or {}
                role = lanes.get(env._lane_identity_key(corridor['lane_id'])) if corridor.get('lane_id') else None
                front = corridor.get('front')
                if role and front and front.get('id') not in seen and front['bumper_gap_m'] <= s['idm_range_m']:
                    seen.add(front.get('id'))
                    leaders.append(leader(front))
                    named.append((role, front.get('id'), round(front['bumper_gap_m'], 2)))
        projected = None
        for gap, vl, al, vid, _, their_distance in leaders_ahead:
            at_shared = gap + (vl - speed) * max(0., their_distance) / max(vl, 1.)
            if 0. < at_shared <= s['idm_range_m'] and (projected is None or at_shared < projected[0]):
                projected = (at_shared, vl, al, vid, gap)
        if projected is not None:
            leaders.append((projected[1], projected[0], projected[2]))
            named.append(('projected', projected[3], round(projected[0], 2)))
        stopping = None
        distance = env.merge_distance(state)
        if mandatory is not None and lane == 0 and not in_maneuver and distance is not None:
            extra['lane_end'], stopping = lane_end_term(speed, distance)
        free_road = not own_front or own_front['bumper_gap_m'] > s['stuck_free_m']
        yielding = junction is not None and not junction['committed']
        stopped = speed < s['stuck_speed_m_s'] and free_road and plan_target >= s['stuck_target_m_s'] and not yielding
        since = self._stopped.get(agent)
        if stopped:
            since = self._stopped.setdefault(agent, env.time)
        elif speed >= s['moving_m_s'] or not free_road or yielding:
            self._stopped.pop(agent, None)
            since = None
        pull_away = since is not None and env.time - since >= s['stuck_after_s'] - 1e-9
        merge = merging(env, agent)
        request, terms = compose(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull_away,
                                 merge=merge)
        record = dict(t=round(env.time, 3), agent=agent, v=round(speed, 4), a=round(measured, 4),
                      target=round(target, 4), source=source, plan=round(plan_target, 4),
                      curve=None if math.isinf(cap) else round(cap, 3), ceiling=round(ceiling, 4),
                      terms={k: round(v, 4) for k, v in terms.items()}, request=round(request, 4),
                      lane=lane, reason=reason, mandatory=mandatory, maneuver=in_maneuver, leaders=named,
                      mask=[int(m) for m in mask], safety=safety,
                      projected=None if projected is None else dict(id=projected[3], gap=round(projected[4], 2),
                                                                     at_shared=round(projected[0], 2),
                                                                     speed=round(projected[1], 3)),
                      junction=junction,
                      lane_end_stop=None if stopping is None or math.isinf(stopping) else round(stopping, 3),
                      dilemma_commit=bool(stopping is not None and stopping > s['dilemma_m_s2']),
                      pull_away=pull_away, task=env.task, merging=merge,
                      wait=None if waiting is None else {k: (round(v, 4) if isinstance(v, float) else v)   # v8
                                                         for k, v in waiting.items()})                    # v8
        return request, lane, record
