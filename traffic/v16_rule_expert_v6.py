"""The v16 rule expert v6: expert v5 with one change at yield entries, toward the re-baselined merge gate.

Plan v16; the user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going
until the vehicle can pass atleast 90%". Experts v3 (traffic/v15_rule_expert.py) and v5 (traffic/v16_rule_expert_v5.py)
are unchanged: v6 is a new driver id built on v5, which it imports and does not modify. Everything v6 doesn't name below
is v5's.

Why (v5's SUMO records from development steps dev-01 and dev-b-01, re-graded with experiments/v15_regrade.py; nothing
simulated for this diagnosis): every ramp car at a stop line that fails or only just passes the gate's speed band (5
failing, 6 passing at 0.90-0.93 of samples, of 112 development rows) misses in the last 1.2-1.7 s before it crosses the
line, at 0.3-2.6 m/s, while the gate's reference (restarted from its crawl when the environment's gap planner says go)
already rises. v3's gap selection, which v5 keeps, crosses only `yield_headway_s` = 1.0 s after the front of the car
ahead of the chosen gap passes our point, and commits to the run-up at the last moment that still arrives then. On
dev-b row 38 that wait for mainline car main_1 held the commit to 18.1 s while the reference restarted at 16.3 s.

The change:
1. **Yield rule from the car's rear.** At a yield entry the car may cross the stop line once the car ahead of its gap
   has cleared our point: its rear `yield_rear_headway_s` = 0.5 s before we cross, where v3 asks its front 1.0 s
   before. For the benchmark's mainline cars at 20-25 m/s (4.8 m long) that is 0.69-0.74 s after the front passes,
   0.26-0.31 s sooner than v3, with that car 10-15 m ahead and moving away; for a car ahead at 5 m/s it is 1.46 s,
   later than v3, whose 1.0 s would have the car's rear just at our point. The car behind the gap is judged exactly as
   before (SUMO's IDM response at least -entry_safe_m_s2 = -2.0 m/s^2 when we cross), and an earlier crossing only
   leaves it more room.

v3's select_gap is copied with the change (marked v6); v3's _junction is copied unchanged, so that it calls v6's
select_gap with v6's settings. Every decision is recorded as v5's are (expert.jsonl).

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

from traffic import v16_rule_expert_v5 as v5
from traffic.v15_rule_expert import background_response, entry_options, run_up

DRIVER = 'rule:expert-v6'
SETTINGS = dict(v5.SETTINGS,
                yield_rear_headway_s=0.5)    # v6 change 1: after the rear of the car ahead (v3, v5: 1.0 s after its front)
NEW_SETTINGS = ('yield_rear_headway_s',)


def select_gap(stop, speed, stream, length=5., cap=20., safe=None, s=SETTINGS):
    """v3's gap selection (traffic/v15_rule_expert.select_gap, copied) with v6's yield rule (change 1): a car ahead of
    the gap must have cleared our point, its rear `yield_rear_headway_s` before T, where v3 asks its front
    `yield_headway_s` before T. A stream car's front passes our point at P = distance / speed (as in v3) and its rear
    `length` / speed later (the stream cars are taken to be our length, as v3's gap behind us is). The changed lines
    are marked v6.

    v3's description: gap selection at a stop line `stop` ahead: the first gap in the approaching `stream`
    [(distance to our stop-line point, speed, id, IDM params or None)] we can enter. Going now, the run-up reaches the
    line at T_go. Arriving at time T with speed u, the stream car next behind (the first that has not passed our point
    by T) is V (P - T) - length behind us. The gap is accepted when that car's IDM response (its own SUMO parameters)
    is at least -entry_safe_m_s2 and every car ahead of it has cleared. Waiting cars (`waited_for`) push T later; u is
    then the run-up speed after crawling. Returns dict(T, u, go_s, rear, gap_at_entry, response, waited_for)."""
    safe = s['entry_safe_m_s2'] if safe is None else safe
    go_time, go_speed = run_up(speed, stop, max(cap, .1))
    passing = sorted((max(0., d) / max(v, 1.), v, vid, params) for d, v, vid, params in stream)
    arrival, waited = go_time, []
    for when, rear_speed, vid, params in passing:
        cleared = when + length / max(rear_speed, 1.) + s['yield_rear_headway_s']      # v6: change 1
        if when < arrival:
            if cleared > arrival:                                                        # v6: change 1
                arrival, waited = cleared, waited + [vid]                                # v6: change 1
            continue
        behind = rear_speed * (when - arrival) - length
        options = [(go_speed, None)] if not waited else entry_options(stop, speed, arrival, cap)
        for u, hold in options:                 # the gentlest way that makes this gap acceptable
            response = background_response(rear_speed, u, max(behind, .1), max(rear_speed, 1.), params)
            if behind > 0. and response >= -safe:
                return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=vid, gap_at_entry=behind,
                            response=response, waited_for=waited)
        arrival, waited = cleared, waited + [vid]                                        # v6: change 1
    u, hold = (go_speed, None) if not waited else entry_options(stop, speed, arrival, cap)[0]
    return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=None, gap_at_entry=None, response=None,
                waited_for=waited)


class RuleExpert(v5.RuleExpert):
    """Expert v6: v5's driver with v6's yield rule at a yield entry (change 1)."""

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        """v3's _junction (traffic/v15_rule_expert.RuleExpert._junction), copied unchanged so that its names
        resolve in this module: SETTINGS is v6's and select_gap is v6's (change 1).

        Gap selection at an active yield entry's stop line, with the dilemma rule.

        SUMO's mainline cars ignore a car on the minor approach until it crosses the stop line onto the
        junction, and then follow it as a leader by distance to the shared lane (the 2-row code check:
        a mainline car braked at 9 m/s^2 the step our ramp car entered the junction lane at 4.4 m/s). So
        the gap is judged at the moment we cross the line, at the speed we would then have, and the car
        waits by crawling back from the line, then runs up to cross it as the gap arrives (select_gap):
        it commits once the run-up from where it is would not reach the line before the planned time.
        A started commit holds while that follower would brake at most entry_abort_m_s2. Returns None away
        from an entry, else dict(committed, dilemma, arrive_s, go_s, entry_m_s, stop_need, rear,
        gap_at_entry, response, waited_for, stop_line)."""
        s = SETTINGS
        lane = entry.get('target_lane')
        if not (entry.get('known') and entry.get('entry_active') and lane) or in_maneuver:
            self._commit.pop(agent, None)
            return None
        shared, stop = self._distances(env, agent).get(lane), entry.get('distance_to_start_m')
        if shared is None or stop is None:
            self._commit.pop(agent, None)
            return None
        junction_lane = max(0., shared - stop)        # the junction's internal lane, stop line to shared lane
        speed = state['speed']
        previous = self._commit.get(agent) or {}
        stream = [(rear_distance - junction_lane, rear_speed, rear_id, self._idm(env, rear_id))
                  for _, rear_speed, rear_distance, rear_id, shared_lane in rears if shared_lane == lane]
        plan = select_gap(stop, speed, stream, state.get('length', 5.), self._free_road(state))
        kept = False
        if plan['waited_for'] and previous.get('committed') and not previous.get('dilemma'):
            keep = select_gap(stop, speed, stream, state.get('length', 5.), self._free_road(state),
                              safe=s['entry_abort_m_s2'])
            if not keep['waited_for']:                     # the run-up has started: it holds
                plan, kept = keep, True
        decision = dict(committed=not plan['waited_for'], dilemma=False, arrive_s=round(plan['T'], 2),
                        go_s=round(plan['go_s'], 2), entry_m_s=round(plan['u'], 2),
                        hold_m_s=None if plan['hold'] is None else round(plan['hold'], 3), stop_need=None, rear=plan['rear'],
                        gap_at_entry=None if plan['gap_at_entry'] is None else round(plan['gap_at_entry'], 2),
                        response=None if plan['response'] is None else round(max(plan['response'], -99.), 3),
                        waited_for=plan['waited_for'], kept=kept, stop_line=round(stop, 2))
        if plan['waited_for']:
            stop_need = speed * speed / (2. * max(stop - s['stop_line_margin_m'], .1))
            decision.update(stop_need=round(stop_need, 3))
            if previous.get('dilemma'):
                decision.update(committed=True, dilemma=True)      # a commit under the dilemma rule holds
            elif stop_need > s['dilemma_m_s2']:
                decision.update(committed=True, dilemma=True)
        self._commit[agent] = decision
        return decision
