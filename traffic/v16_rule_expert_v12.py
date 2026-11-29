"""The v16 rule expert v12: expert v11 with an earlier passing lane change and merge spacing while that change runs.

Plan v16; the user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going
until the vehicle can pass atleast 90%". Decision v16-8 (after held-out-6, 188 of 210): the user answered "just do what
you think", and Claude chose option 1, an Adams passing fix and then one fresh 210-row set. v12 is a new driver id that
imports experts v3, v5, v8 and v11 and changes none of them.

Both changes act only on passing tasks (`env.task == 'passing'`: the Adams passing rows and the v05 validation road's
passing rows). On every other task v12 runs v11's decide (v8's code object with v11's names) and returns its request,
lane and record unchanged; `merging` there is v5's.

Why (v11's SUMO records on the Adams passing rows of the study set and held-out-4, -5 and -6, read uncharged). On an
Adams passing row the passing gate needs at least one controlled car to get 10 m past the slow leader (held at 10 m/s
in lane 0) before the leader leaves the road. The failing rows fall into four groups:
- **Early windows not taken** (held-out-6 row 153, held-out-5 row 97). The environment's lane-change check allows the
  left lane in the first 0.1-6 s, but v11 asks only once the leader is within v3's 100 m `pass_range_m`. v3's test for
  the new rear car (`mobil_safe_m_s2`, braking at most 1.5 m/s^2) then refuses. That test leaves out the rear car's
  free-road acceleration (free speed = its own speed), so at equal speeds and a 35 m gap it predicts -2.0 to -2.5 m/s^2
  where SUMO's IDM car brakes about -1.5.
- **Late changes** (held-out-6 row 139, held-out-4 row 27). The car changes at 11-12 s, 44-47 m behind the leader at
  15-16 m/s. During the change it follows the leader still in its source lane, with v3's spacing (1.8 s, 4 m), and
  slows to about 13 m/s; it misses the pass by about a second.
- **A dense left lane** (study rows 167 and 335, held-out-5 181, held-out-6 111 and 195, held-out-4 167, development-c
  27 and 41). The left-lane car of the car's own starting row runs alongside or 2-33 m behind at the same speed, so the
  lane-change check never allows the change. v12 doesn't change these.
- **Out of reach or nearly so** (held-out-6 rows 13 and 55, held-out-5 27, 125 and 195, study 419). v12 doesn't change
  these.
The study set's failing Adams rows are all in the last two groups, so the study set can show v12's regressions, not
its gains. On the v05 road v11 passes 28 of the study set's 30 passing rows; rows 142 and 324 fail the per-car comfort
gate on request jerk, not the passing gate. That gate (jerk, headway, time to collision) grades every passing row, so
the study check covers both kinds of passing rows.

The changes, on passing tasks only:
1. **An early passing change.** When v11 keeps the lane, with no lane change running and none mandatory, the car is in
   the slow leader's lane (the same lane index), behind the pass point (`pass_margin_m`, 10 m past the leader, as the
   environment counts a pass; the road runs toward -y) and could still reach it before the leader leaves the road at
   `early_pass_cap_m_s` (26.8224 m/s, the cap). In that case the car takes the left lane as soon as the environment's
   lane check allows it and v3's lane-change test passes, with the new rear car braking at most
   `early_pass_safe_m_s2` (2.5 m/s^2) instead of 1.5. v11's 100 m range and MOBIL gain are not required. The leader's
   position, speed and route come from the simulation, as the environment's pass count reads them, beyond the 120 m the
   car's context reaches. The expert is privileged here, as it is with v3's projections.
2. **Merge spacing during a passing change.** While a lane change runs on a passing task, `merging` is True, so compose
   uses v10's merge spacing (1.2 s, 3.0 m) behind every leader. The bound term keeps v3's 1.0 m/s margin (v11).

Every decision is recorded as v11's are (expert.jsonl). On passing tasks only, the record adds `early_pass` (change 1's
check, or None when it doesn't apply); an early change records reason 'passing_early'.

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

import types

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v11 as v11

DRIVER = 'rule:expert-v12'
LEADER = 'slow_leader'                                   # the passing task's leader (environments/highway_merge_v15_env)
SETTINGS = dict(v11.SETTINGS,
                early_pass_safe_m_s2=2.5,                        # v12 change 1: the new rear car's braking allowed
                early_pass_cap_m_s=v3.SETTINGS['free_road_m_s'],  # v12 change 1: the speed the reach check assumes
                pass_margin_m=10.)                               # v12 change 1: the pass point past the leader
NEW_SETTINGS = v11.NEW_SETTINGS + ('early_pass_safe_m_s2', 'early_pass_cap_m_s', 'pass_margin_m')
CHANGED_SETTINGS = v11.CHANGED_SETTINGS


def merging(env, agent):
    """v5's merging, and (v12 change 2) True while a lane change runs on a passing task."""
    return v5.merging(env, agent) or (getattr(env, 'task', None) == 'passing'
                                      and agent in (getattr(env, 'maneuvers', None) or {}))


def lane_index(graph, lane_id):
    """The lane's index on its edge as the car's context counts it (an internal lane's bound normal lane), or None."""
    lane = graph.lanes.get(lane_id)
    if lane is not None and lane['internal']:
        bound = (getattr(graph, 'bindings', None) or {}).get(lane_id)
        lane = graph.lanes.get(bound[0]) if bound else None
    return None if lane is None else lane['index']


def time_left(graph, state):
    """Seconds until a car reaches the end of its route at its current speed (the context's remaining route), or None."""
    try:
        forward = graph.distances(state['lane_id'], state['lane_position'], state['route'])
    except ValueError:
        return None
    ends = [cost + graph.lanes[k]['length'] for k, cost in forward.items()
            if graph.lanes[k]['edge'] == state['route'][-1]]
    return min(ends) / max(state['speed'], .1) if ends else None


def early_pass(env, agent, mask, s=SETTINGS):
    """v12 change 1: whether the car takes the left lane now to pass the slow leader. The caller has checked that the
    task is passing, v11 keeps the lane, no lane change runs and none is mandatory; `mask` is the environment's lane
    mask (index 2: left). Returns (go, record), record None when the car is not behind the leader in its lane."""
    from traffic.highway_flow_context import flow_context
    state, leader = env.states[agent], env.states.get(LEADER)
    if leader is None or agent == LEADER or env.graph.lanes[state['lane_id']]['internal']:
        return False, None
    mine, theirs = lane_index(env.graph, state['lane_id']), lane_index(env.graph, leader['lane_id'])
    behind = state['y'] - (leader['y'] - s['pass_margin_m'])           # > 0: not yet past the pass point
    if mine is None or mine != theirs or behind <= 0.:
        return False, None
    need = behind / max(s['early_pass_cap_m_s'] - leader['speed'], .1)
    left = time_left(env.graph, leader)
    record = dict(behind_m=round(behind, 2), need_s=round(need, 2),
                  leader_left_s=None if left is None else round(left, 2))
    if left is not None and need > left:
        return False, dict(record, reachable=False)
    context = env._context(agent)
    record.update(reachable=True, lane=bool(context['lane_exists'].get('left')), mask=bool(mask[2]))
    record['route'] = record['lane'] and bool(
        flow_context(env.graph, state, env.states)['corridors']['left']['route'].get('reachable'))
    if not record['route']:
        return False, record
    side = context['neighbors']['left']
    ok, detail = v3.lane_change_ok(state['speed'], side['front'], side['rear'],
                                   dict(v3.SETTINGS, mobil_safe_m_s2=s['early_pass_safe_m_s2']))
    record.update(safe=ok, **{k: None if v is None else round(v, 4) for k, v in detail.items()})
    return bool(ok and mask[2]), record


def _with_v12_names(function):
    """The same code object (v11's decide: v8's code with v11's names) with `merging` resolved to v12's."""
    names = dict(function.__globals__, merging=merging)
    copy = types.FunctionType(function.__code__, names, function.__name__, function.__defaults__,
                              function.__closure__)
    copy.__doc__, copy.__qualname__ = function.__doc__, 'RuleExpert.v11_decide'
    return copy


class RuleExpert(v11.RuleExpert):
    """Expert v12: v11's driver with an earlier passing change (change 1) and merge spacing while it runs (change 2)."""

    v11_decide = _with_v12_names(v11.RuleExpert.decide)

    def decide(self, env, agent, ceiling):
        """One car's (request m/s^2, lane delta, record): v11's, and on a passing task v12's early passing change."""
        request, lane, record = self.v11_decide(env, agent, ceiling)
        if env.task != 'passing':
            return request, lane, record                                    # every other task: v11's, unchanged
        early = None
        if lane == 0 and not record['maneuver'] and record['mandatory'] is None:
            go, early = early_pass(env, agent, record['mask'])
            if go:
                lane, record = 1, dict(record, lane=1, reason='passing_early')
        return request, lane, dict(record, early_pass=early)
