"""The v16 rule expert v7: expert v5 with one change at yield entries, toward the re-baselined merge gate.

Plan v16; the user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going
until the vehicle can pass atleast 90%". Experts v3 (traffic/v15_rule_expert.py), v5 (traffic/v16_rule_expert_v5.py)
and v6 (traffic/v16_rule_expert_v6.py) are unchanged: v7 is a new driver id built on v5, which it imports and does not
modify. v6 was rejected after development step dev-02 and is not part of v7. Everything v7 doesn't name below is v5's.

Why (v5's SUMO records from development steps dev-01 and dev-b-01, with uncharged one-row diagnosis re-runs that
reproduced their report and trace hashes and logged v5's gap selection beside the environment's gap plan):
- On dev-b rows 36 and 38 the ramp car fails the gate's speed band by 2 and 1 samples (18 of 161 and 17 of 160
  missed, 16 allowed), 17 of each in the last 1.7 s before it crosses the stop line. Each time it waits for one car
  on the main road (our own agent_2 at 26.8 m/s; main_1 at 20.8 m/s) with no car behind it, and v3's rule, which v5
  keeps, crosses only `yield_headway_s` = 1.0 s after that car's front passes our point. The environment's gap
  planner, which sets the gate's reference, crosses behind the same car 0.5-0.6 s after its front passes, and the
  reference restarts and rises from the planner's go.
- v6 shortened the wait for every car ahead to 0.5 s after its rear, whatever our speed. On dev row 24 the car then
  followed its new leader 15.0 m back at 13.6 m/s (a 1.10 s headway; the per-car route gate needs 1.5 s), and on dev
  row 11 the changed arrival flipped the hold plan into a brake to the crawl about 70 m before the line, so a ramp car
  behind braked to -3.23 m/s^2. v7 keeps v3's wait wherever v3's is the shorter one.
- Dev rows 8, 22 and 38 also fail while waiting, but there the planner, which sees only the entry's nearest front and
  rear car, goes ahead of a mainline car that v3's check (SUMO's IDM response at least -2.0 m/s^2) rejects. v7 does not
  change that check.

The change:
1. **Front gap from the planner's rule.** A car ahead of the gap holds the crossing until its rear is the environment's
   required gap ahead of our front (traffic/highway_flow_rl_v03_rewards.required_gap, at the fastest speed we could
   cross the line with, the run-up from where we are) and never longer than v3's `yield_headway_s` after its front
   passes. Behind a 20-27 m/s car crossing at 2-3 m/s that is 0.38-0.59 s after its front passes (v3: 1.0 s), with that
   car's rear 5.5-7.0 m ahead (a 2.3-2.8 s headway) and moving away; when we would cross fast or the car ahead is slow, the
   required gap takes longer than 1.0 s and v3's 1.0 s holds. The stream cars are taken to be the planner's 4.8 m long
   (traffic/highway_flow_rl_v04_rewards TARGET_SETTINGS). The car behind the gap is judged exactly as before (SUMO's
   IDM response at least -entry_safe_m_s2 = -2.0 m/s^2 when we cross), and an earlier crossing only leaves it more
   room.
   **The same gap only.** The shorter wait is used only when it enters the gap v3's rule would enter (the same first
   car behind us, or none); when it would open an earlier gap, v3's plan is kept. In the uncharged two-row code check
   (dev-b rows 36 and 38) the unrestricted rule passed row 36 (0.969 of samples) but on row 38 took the gap ahead of
   mainline car main_4 that only a crawl and late run-up made acceptable (main_4's IDM response -1.995 m/s^2), and the
   car crawled at 0.5 m/s while the gate's reference rose (0.708); v5 waited for main_4 there (0.894).

v3's select_gap is copied with the change (marked v7) as earliest_gap, and v7's select_gap takes it only for v3's gap;
v3's _junction is copied unchanged, so that it calls v7's select_gap with v7's settings. Every decision is recorded as v5's are (expert.jsonl).

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5
from traffic.highway_flow_rl_v03_rewards import required_gap
from traffic.highway_flow_rl_v04_rewards import TARGET_SETTINGS as PLANNER
from traffic.v15_rule_expert import background_response, entry_options, run_up

DRIVER = 'rule:expert-v7'
SETTINGS = dict(v5.SETTINGS,
                front_length_m=PLANNER['vehicle_length_m'])   # v7 change 1: the planner's car length (4.8 m)
NEW_SETTINGS = ('front_length_m',)


def front_hold(when, ahead_speed, crossing_speed, s=SETTINGS):
    """v7 change 1: the earliest time we may cross behind a car ahead whose front passes our point at `when`: once its
    rear is required_gap(crossing_speed, ahead_speed) ahead of our front, and at the latest v3's yield_headway_s after
    its front passes."""
    need = s['front_length_m'] + required_gap(crossing_speed, ahead_speed)
    return when + min(s['yield_headway_s'], need / max(ahead_speed, 1.))


def select_gap(stop, speed, stream, length=5., cap=20., safe=None, s=SETTINGS):
    """v7's gap selection (change 1): earliest_gap's plan when it enters the gap v3's select_gap enters (the same first
    car behind us, or none), else v3's plan. Both judge the car behind the gap with the same `safe`."""
    v3_plan = v3.select_gap(stop, speed, stream, length, cap, safe, s)
    plan = earliest_gap(stop, speed, stream, length, cap, safe, s)
    return plan if plan['rear'] == v3_plan['rear'] else v3_plan


def earliest_gap(stop, speed, stream, length=5., cap=20., safe=None, s=SETTINGS):
    """v3's gap selection (traffic/v15_rule_expert.select_gap, copied) with v7's front gap (change 1): a car ahead of
    the gap holds T until front_hold, where v3 holds it until yield_headway_s after that car's front passes. The
    crossing speed is the run-up's from where we are (the fastest we could cross with). The changed lines are marked
    v7.

    v3's description: gap selection at a stop line `stop` ahead: the first gap in the approaching `stream`
    [(distance to our stop-line point, speed, id, IDM params or None)] we can enter. Going now, the run-up reaches the
    line at T_go. Arriving at time T with speed u, the stream car next behind (the first that has not passed our point
    by T) is V (P - T) - length behind us, P its passing time. The gap is accepted when that car's IDM response (its
    own SUMO parameters) is at least -entry_safe_m_s2 and every car ahead of it lets us cross by T. Waiting cars
    (`waited_for`) push T later; u is then the run-up speed after crawling. Returns dict(T, u, go_s, rear,
    gap_at_entry, response, waited_for)."""
    safe = s['entry_safe_m_s2'] if safe is None else safe
    go_time, go_speed = run_up(speed, stop, max(cap, .1))
    passing = sorted((max(0., d) / max(v, 1.), v, vid, params) for d, v, vid, params in stream)
    arrival, waited = go_time, []
    for when, rear_speed, vid, params in passing:
        clear_at = front_hold(when, rear_speed, go_speed, s)                             # v7: change 1
        if when < arrival:
            if clear_at > arrival:                                                       # v7: change 1
                arrival, waited = clear_at, waited + [vid]                               # v7: change 1
            continue
        behind = rear_speed * (when - arrival) - length
        options = [(go_speed, None)] if not waited else entry_options(stop, speed, arrival, cap)
        for u, hold in options:                 # the gentlest way that makes this gap acceptable
            response = background_response(rear_speed, u, max(behind, .1), max(rear_speed, 1.), params)
            if behind > 0. and response >= -safe:
                return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=vid, gap_at_entry=behind,
                            response=response, waited_for=waited)
        arrival, waited = clear_at, waited + [vid]                                       # v7: change 1
    u, hold = (go_speed, None) if not waited else entry_options(stop, speed, arrival, cap)[0]
    return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=None, gap_at_entry=None, response=None,
                waited_for=waited)


class RuleExpert(v5.RuleExpert):
    """Expert v7: v5's driver with v7's front gap at a yield entry (change 1)."""

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        """v3's _junction (traffic/v15_rule_expert.RuleExpert._junction), copied unchanged so that its names
        resolve in this module: SETTINGS is v7's and select_gap is v7's (change 1).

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
