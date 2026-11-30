"""The v16 rule expert v13: expert v12 with a timed slow-down and run-up while it waits at a yield entry.

Plan v16. After a 3D view of five held-out-7 runs (kinematic SUMO replays) the user asked "why do some of them seen to
pause before merging even if theres no other cars?", then "how can thi sbe fixed", and answered "Driver fix first"
(November 29, 2026). v13 is a new driver id that imports experts v3, v7, v8, v11 and v12 and changes none of them.
Everything v13 doesn't name below is v12's.

Why (v11's SUMO records on the study set's 150 rows with a yield entry, step study-01, read uncharged; v12 drives
merge rows as v11 does). Their 168 ramp cars spent 1,362 s below 10 mph before the stop line, all of it at the two LA
merges (132 cars; the 36 on I-110 spent none): 59% of it in v3's hold while waiting for a gap, 18% behind a car
ahead, 12% following the environment's reference after committing, 10% in v8's run-up.
- **The steady hold crosses slowly.** To arrive when a gap allows, v3 tries to hold the steady speed (distance over
  time), then to brake to a 0.5 m/s crawl and run up. The steady hold was used for 1,301.5 of the 1,328 s of waiting
  holds, with a median planned speed at the line of 3.3 mph. A gap whose car behind needs a faster crossing is passed
  up, and the car waits for a later one.
- **The crawl is not on the clock.** v3 counts the crawl's run-up room as if the car crawled for the whole wait, and
  leaves out the time of the braking and the run-up. For a short wait the car can reach the line faster than that; for
  a long one it can't make the wait at all.
- **Commits dropped while braking.** 15 of the 37 commit flips (a commit to a gap, then waiting again) began while the
  car braked at 1 m/s^2 or more toward its hold: under compose's rate band (3 m/s^3) the run-up starts late, the car
  reaches the line later and slower, and the car behind the gap would brake harder (held-out-7 row 10's kind, post hoc).
  18 flips had a car ahead holding the car back; v13 doesn't change those.

The changes, at an active yield entry only:
1. **A timed approach as a way to wait.** For a gap the car must wait for (the car ahead of it clears our crossing
   point after a run-up from where we are would arrive), v13 tries, after v3's steady hold and before v3's crawl, the
   timed approach: brake at `approach_brake_m_s2` (2.0 m/s^2, v3's crawl brake) to a turn speed, crawl there at v3's
   0.5 m/s only if the wait needs it, then run up at v3's 1.5 m/s^2, crossing the line exactly at the planned time. Of
   these it takes the latest turn (the fastest crossing). The run-up stops at the free-road cap and at the fastest
   crossing the car ahead of the gap allows (front_cap: the environment's following bound behind that car's rear when
   we cross, less the 1.0 m/s margin compose keeps while merging). Without that cap, 90 m out at 11.6 m/s and crossing
   1 s behind a 20 m/s car, the run-up would reach 18.4 m/s, 5.8 m/s over the bound at the line, and the bound term
   would brake the car there. Above the cap the approach brakes to it, so its crossing is on the clock too. Nor is the
   approach offered while a car ahead on our own lane has not crossed the stop line, since that car crosses first
   (SUMO's ramp car waiting at the yield line, held-out-7 row 11's kind); behind one that has crossed, the run-up
   stops at the following bound behind it in the same way (lane_cap). In the first uncharged code check (study rows
   400 and 403) the approach ran up behind SUMO's ramp car, met that bound and lost its gap. The car behind the gap is
   judged as before: its SUMO IDM response when we cross, at the approach's line speed, at least -entry_safe_m_s2
   (-2.0 m/s^2).
   The approach is on the clock. Under the free-road cap alone it crosses at least as fast as v3's crawl claims
   wherever it exists (the same braking and a shorter crawl); front_cap can make it slower, and v3's crawl stays the
   next way to wait after it, as in v12. Where the steady hold is accepted, v13 waits as v12 does, unless the car is
   already on an approach for that gap (change 2). The rest of v7's gap selection is unchanged (v7's front gap for the
   same gap only).
2. **Driving the approach.** While it waits on an approach, the car asks for -approach_brake_m_s2 until the turn (v3's
   stop-line term stays), holds v3's crawl if the approach crawls, then asks for run_up_m_s2 up to the approach's cap
   without the stop-line term, as v8's run-up does. Each change of phase starts half of compose's jerk-limited ramp
   early (0.3 m/s^2 per 0.1 s decision), so the ramp is centred on the planned turn. Once the run-up has started it
   holds for that gap. Before that, the approach the car is on comes first among the ways to wait for its gap, ahead
   of v3's steady hold, while it is offered and the car behind accepts it (at -entry_safe_m_s2, as before). Both plan
   to cross at the same time, but the approach is slower before its turn and faster after it, so until the crossing
   it keeps the car further from the line. In an uncharged code check (study row 303) the steady hold took over 1.5 s
   into an approach. When the gap was gone at 5.7 s the car was 6.7 m out at 8.4 mph, and it crept below 0.1 m/s at
   the line (a stop); v11, 10.6 m out at 8.5 mph when it lost the same gap at 5.0 s, crawled at about 0.5 m/s.
3. **The run-up holds through the commit.** When the car commits to the gap of an approach it was on (its run-up from
   where it is no longer arrives early), or its approach's run-up crosses into the dilemma zone, it runs up at
   run_up_m_s2 to the approach's cap until the junction ends, where v12 holds its speed (both follow the environment's
   reference when it is higher, and above the cap v13 holds its speed too). A run-up already started holds its gap
   while the car behind would brake at most entry_abort_m_s2 (3.0 m/s^2), as v3's started commits do. A dilemma
   commit before the run-up starts holds its speed, as v12's does.

v3's select_gap and v7's earliest_gap differ only in when a car ahead of the gap lets us cross; gap_plan is both, copied
with the timed approach added to the ways to wait. v8's decide and v7's _junction (v3's) are copied with the changes
marked v13, so that their names resolve in this module; v12's decide (inherited) calls this decide and adds v12's
passing change. Every decision is recorded as v12's are (expert.jsonl), plus the junction record's `approach` (None,
or the approach's line speed u, turn speed w, brake_s, crawl_s, run_s and cap with its phase now, or phase 'run_up'
with carried=True and the cap through a commit); a waiting record's `wait` gives the approach's phase.

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

import math

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v12 as v12
from traffic.v15_rule_expert import (DT, _speed, background_response, curve_cap, entry_options, idm_interaction,
                                     lane_change_ok, lane_end_term, mobil_incentive, run_up)
from traffic.v16_rule_expert_v7 import front_hold
from traffic.v16_rule_expert_v8 import wait_profile
from traffic.v16_rule_expert_v11 import compose
from traffic.v16_rule_expert_v12 import merging

DRIVER = 'rule:expert-v13'
SETTINGS = dict(v12.SETTINGS,
                approach_brake_m_s2=v3.SETTINGS['crawl_brake_m_s2'])   # v13 change 1: the approach's braking (2.0)
NEW_SETTINGS = v12.NEW_SETTINGS + ('approach_brake_m_s2',)
CHANGED_SETTINGS = v12.CHANGED_SETTINGS
_BISECTIONS = 60


def approach(speed, stop, arrival, cap, s=SETTINGS):
    """v13 change 1: the timed approach to the stop line `stop` m ahead, crossing it `arrival` s from now: brake at
    approach_brake_m_s2 to a turn speed w, crawl at w if the wait needs it, then run up (v3's run_up: run_up_m_s2 to
    `cap`). The turn is at least v3's crawl_m_s (a car already slower turns where it is, and a stopped car waits in
    place); of the approaches that cross on time, the one with the latest turn, which crosses fastest. The turn is at
    most `cap`. Returns dict(u=speed at the line, w, brake_s, crawl_s, run_s), or None when no approach crosses on
    time: the line is out of reach by then, braking at approach_brake_m_s2 can't hold the car back that long, or it
    can't get down to `cap` (braking all the way, or a cap below the crawl)."""
    b, cap = s['approach_brake_m_s2'], max(cap, .1)

    def timed(w, crawl=0.):
        rest = max(0., stop - (speed * speed - w * w) / (2. * b) - w * crawl)
        run_s, u = run_up(w, rest, cap, s)
        return (speed - w) / b + crawl + run_s, u, run_s
    floor = min(speed, s['crawl_m_s'])
    lowest = max(floor, math.sqrt(max(0., speed * speed - 2. * b * stop)))     # braking at b all the way to the line
    if lowest > cap + 1e-12:
        return None                                       # it can't get down to the cap
    if timed(min(speed, cap))[0] > arrival + 1e-9:        # the latest turn (above the cap, braking to it) is fastest
        return None                                       # the line is out of reach by then
    if timed(lowest)[0] >= arrival - 1e-9:        # a V: brake to the turn, then run up (its time falls as w rises)
        lo, hi = lowest, min(speed, cap)
        for _ in range(_BISECTIONS):
            mid = .5 * (lo + hi)
            lo, hi = (mid, hi) if timed(mid)[0] > arrival else (lo, mid)
        _, u, run_s = timed(hi)
        return dict(u=u, w=hi, brake_s=(speed - hi) / b, crawl_s=0., run_s=run_s)
    if lowest > floor + 1e-9:
        return None                                       # it would reach the line early, braking all the way
    if lowest <= 0.:
        _, u, run_s = timed(0.)                           # stopped: wait in place, then run up
        return dict(u=u, w=0., brake_s=speed / b, crawl_s=max(0., arrival - timed(0.)[0]), run_s=run_s)
    longest = max(0., stop - (speed * speed - lowest * lowest) / (2. * b)) / lowest
    if timed(lowest, longest)[0] < arrival - 1e-9:
        return None                                       # it would reach the line early, crawling all the way
    lo, hi = 0., longest                                  # the time rises with the crawl
    for _ in range(_BISECTIONS):
        mid = .5 * (lo + hi)
        lo, hi = (lo, mid) if timed(lowest, mid)[0] > arrival else (mid, hi)
    _, u, run_s = timed(lowest, lo)
    return dict(u=u, w=lowest, brake_s=(speed - lowest) / b, crawl_s=lo, run_s=run_s)


def _bound_cap(ahead_speed, gap, s):
    """The speed u that keeps the environment's following bound (bound_speed(u, vL, gap) = vL + 0.5 (gap - 2.5 - 1.5 u),
    traffic/v15_rule_expert.bound_speed) merge_bound_margin_m_s (v3's 1.0 m/s) above u, the margin compose keeps while
    merging: u = (vL + 0.5 (gap - 2.5) - margin) / 1.75, and at least 0."""
    return max(0., (ahead_speed + .5 * (gap - 2.5) - s['merge_bound_margin_m_s']) / 1.75)


def front_cap(ahead, arrival, s=SETTINGS):
    """v13 change 1: the fastest the car may cross the line at `arrival` behind the car ahead of its gap, `ahead` =
    (when its front passes our point, its speed): the following bound behind its rear (front_length_m behind its
    front) less the merge bound margin (_bound_cap)."""
    when, ahead_speed = ahead
    return _bound_cap(ahead_speed, ahead_speed * (arrival - when) - s['front_length_m'], s)


def lane_cap(lane_front, stop, arrival, s=SETTINGS):
    """v13 change 1: the fastest the car may cross the line `stop` m ahead at `arrival` behind the car ahead on its own
    lane, `lane_front` = (bumper gap now, its speed): 0 while that car's rear has not crossed the line (it crosses
    first), else the following bound behind it at `arrival`, at its speed now, less the merge bound margin
    (_bound_cap)."""
    gap, ahead_speed = lane_front
    if gap < stop:
        return 0.
    return _bound_cap(ahead_speed, gap + ahead_speed * arrival - stop, s)


def ways_to_wait(stop, speed, arrival, cap, s=SETTINGS, ahead=None, lane_front=None):
    """v13 change 1: v3's ways to wait (entry_options: the steady hold, then the crawl when it crosses faster) with the
    timed approach between them when it crosses faster than the steady hold, as (speed at the line, hold speed,
    approach or None), gentlest first. The approach runs up to `cap` and no faster than front_cap behind the car
    `ahead` of the gap, nor lane_cap behind the car ahead on our own lane, `lane_front` (none while it has not
    crossed the line)."""
    steady, *crawl = [(u, hold, None) for u, hold in entry_options(stop, speed, arrival, cap)]
    top = max(cap, .1)
    if ahead is not None:
        top = min(top, front_cap(ahead, arrival, s))
    if lane_front is not None:
        top = min(top, lane_cap(lane_front, stop, arrival, s))
    timed = approach(speed, stop, arrival, top, s) if top >= .1 else None
    if timed is not None:
        timed = dict(timed, cap=top)
    return [steady] + ([(timed['u'], None, timed)] if timed is not None and timed['u'] > steady[0] else []) + crawl


def gap_plan(stop, speed, stream, length=5., cap=20., safe=None, s=SETTINGS, front=True, lane_front=None, prefer=None):
    """v3's gap selection (traffic/v15_rule_expert.select_gap) or, with `front`, v7's (traffic/v16_rule_expert_v7.
    earliest_gap: v7's front gap), copied, with v13's ways to wait (change 1; `lane_front` = (bumper gap, speed) of the
    car ahead on our own lane, or None). For the gap ahead of `prefer` (the car behind the gap of the approach the car
    is waiting on, or None) the approach comes first among them (change 2). The changed lines are marked v13.

    v3's description: gap selection at a stop line `stop` ahead: the first gap in the approaching `stream`
    [(distance to our stop-line point, speed, id, IDM params or None)] we can enter. Going now, the run-up reaches the
    line at T_go. Arriving at time T with speed u, the stream car next behind (the first that has not passed our point
    by T) is V (P - T) - length behind us, P its passing time. The gap is accepted when that car's IDM response (its
    own SUMO parameters) is at least -entry_safe_m_s2 and every car ahead of it passed at least yield_headway_s before T
    (v7: lets us cross by T). Waiting cars (`waited_for`) push T later. Returns dict(T, u, hold, go_s, rear,
    gap_at_entry, response, waited_for, approach)."""
    safe = s['entry_safe_m_s2'] if safe is None else safe
    go_time, go_speed = run_up(speed, stop, max(cap, .1))
    passing = sorted((max(0., d) / max(v, 1.), v, vid, params) for d, v, vid, params in stream)
    arrival, waited, ahead = go_time, [], None                                                       # v13
    for when, rear_speed, vid, params in passing:
        clear_at = front_hold(when, rear_speed, go_speed, s) if front else when + s['yield_headway_s']    # v13
        if when < arrival:
            ahead = (when, rear_speed)          # the car ahead of the next gap                             # v13
            if (clear_at > arrival) if front else (when > arrival - s['yield_headway_s']):               # v13
                arrival, waited = clear_at, waited + [vid]
            continue
        behind = rear_speed * (when - arrival) - length
        options = ([(go_speed, None, None)] if not waited                                                 # v13
                   else ways_to_wait(stop, speed, arrival, cap, s, ahead, lane_front))                     # v13
        if vid == prefer:                       # the approach the car is on comes first for its gap         # v13
            options.sort(key=lambda way: way[2] is None)                                                   # v13
        for u, hold, timed in options:          # the gentlest way that makes this gap acceptable            # v13
            response = background_response(rear_speed, u, max(behind, .1), max(rear_speed, 1.), params)
            if behind > 0. and response >= -safe:
                return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=vid, gap_at_entry=behind,
                            response=response, waited_for=waited, approach=timed)                         # v13
        arrival, waited, ahead = clear_at, waited + [vid], (when, rear_speed)                             # v13
    u, hold, timed = (go_speed, None, None) if not waited else ways_to_wait(stop, speed, arrival, cap, s)[0]  # v13
    return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=None, gap_at_entry=None, response=None,
                waited_for=waited, approach=timed)                                                         # v13


def select_gap(stop, speed, stream, length=5., cap=20., safe=None, s=SETTINGS, lane_front=None, prefer=None):
    """v7's gap selection (traffic/v16_rule_expert_v7.select_gap) on v13's gap plans: the plan with v7's front gap when
    it enters the gap that v3's front wait enters (the same first car behind us, or none), else the plan with v3's.
    Both use v13's ways to wait (change 1, with `lane_front`; change 2, with `prefer`) and judge the car behind the
    gap with the same `safe`."""
    v3_plan = gap_plan(stop, speed, stream, length, cap, safe, s, front=False, lane_front=lane_front, prefer=prefer)
    plan = gap_plan(stop, speed, stream, length, cap, safe, s, front=True, lane_front=lane_front, prefer=prefer)
    return plan if plan['rear'] == v3_plan['rear'] else v3_plan


def approach_phase(timed, s=SETTINGS):
    """v13 change 2: what an approach asks for now: 'brake' (-approach_brake_m_s2), then 'crawl' (hold its turn speed)
    if it crawls, then 'run_up' (run_up_m_s2). Each change starts half of compose's rate-band ramp early (0.3 m/s^2 per
    0.1 s decision, so half a ramp is 1/6 s per m/s^2 of change), so the ramp is centred on the planned turn."""
    lead = .5 * DT / s['rate_m_s2']
    brake, up = s['approach_brake_m_s2'], s['run_up_m_s2']
    if timed['crawl_s'] > 0.:
        if timed['brake_s'] > lead * brake:
            return 'brake'
        return 'crawl' if timed['crawl_s'] > lead * up else 'run_up'
    return 'brake' if timed['brake_s'] > lead * (brake + up) else 'run_up'


def running_up(decision):
    """v13 change 3: whether a junction decision had the car running up for a gap behind which a car comes."""
    return (decision.get('approach') or {}).get('phase') == 'run_up' and decision.get('rear') is not None


def approach_record(plan, previous, committed, s=SETTINGS):
    """v13 changes 2 and 3: the junction record's `approach`. A run-up that has started holds for the same gap (phase
    'run_up'); while the car waits on an approach, the approach (rounded) and its phase now (approach_phase); once the
    car commits to the gap of an approach it was on, phase 'run_up', carried; else None."""
    before = previous.get('approach') or {}
    same = plan['rear'] is not None and plan['rear'] == previous.get('rear')
    timed = plan.get('approach') if plan['waited_for'] else None
    rounded = None if timed is None else {k: round(v, 3) for k, v in timed.items()}
    if same and before.get('phase') == 'run_up':
        return dict(rounded, phase='run_up') if rounded else dict(phase='run_up', carried=True, cap=before['cap'])
    if rounded is not None:
        return dict(rounded, phase=approach_phase(timed, s))
    if committed and same and before:
        return dict(phase='run_up', carried=True, cap=before['cap'])
    return None


class RuleExpert(v12.RuleExpert):
    """Expert v13: v12's driver with the timed approach at a yield entry (changes 1-3)."""

    def v11_decide(self, env, agent, ceiling):
        """v8's decide (traffic/v16_rule_expert_v8.RuleExpert.decide, copied; v12 runs it with v11's SETTINGS and
        compose and v12's merging, and v13's names resolve to those, plus v13's settings) with v13's junction branches
        (changes 2 and 3). The changed lines are marked v13. v12's decide, inherited, calls it and adds v12's passing
        change."""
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

        junction = self._junction(env, agent, state, flow['entry'], rears, in_maneuver, own_front)       # v13: 1
        extra = {}
        waiting = None
        if junction is not None:
            if junction['committed'] and junction['rear'] is not None:
                timed = junction['approach'] or {}                                                          # v13: 3
                run = (max(speed, min(speed + s['run_up_m_s2'] / s['free_gain_per_s'], timed['cap']))      # v13: 3
                       if timed.get('phase') == 'run_up' else speed)                                        # v13: 3
                target = max(target, min(self._free_road(state), run))                                      # v13: 3
            elif not junction['committed'] and junction['approach']:                                       # v13: 2
                phase = junction['approach']['phase']                                                      # v13: 2
                ask = dict(brake=-s['approach_brake_m_s2'], run_up=s['run_up_m_s2']).get(phase)            # v13: 2
                hold = junction['approach']['w'] if phase == 'crawl' else None                            # v13: 2
                waiting = dict(phase='approach_' + phase, hold_m_s=hold, a=ask)                           # v13: 2
                if phase == 'run_up':                                                                      # v13: 2
                    target = min(speed + ask / s['free_gain_per_s'], junction['approach']['cap'])          # v13: 2
                else:                                                                                      # v13: 2
                    target = min(target, hold if phase == 'crawl' else speed + ask / s['free_gain_per_s'])  # v13: 2
                    extra['stop_line'] = idm_interaction(                                                  # v13: 2
                        speed, 0., junction['stop_line'] + s['idm_min_gap_m'] - s['stop_line_margin_m'])  # v13: 2
            elif not junction['committed']:
                waiting = wait_profile(speed, junction['stop_line'], junction['arrive_s'],
                                       junction['hold_m_s'], s)
                if waiting['phase'] == 'run_up':
                    target = speed + waiting['a'] / s['free_gain_per_s']
                else:
                    target = min(target, waiting['hold_m_s'])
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
                      wait=None if waiting is None else {k: (round(v, 4) if isinstance(v, float) else v)
                                                         for k, v in waiting.items()})
        return request, lane, record

    def _junction(self, env, agent, state, entry, rears, in_maneuver, own_front=None):
        """v7's _junction (v3's, traffic/v15_rule_expert.RuleExpert._junction), copied so that its names resolve in
        this module (SETTINGS and select_gap are v13's), with v13's changes marked v13: the gap plans take the car
        ahead on our own lane (`own_front`, from decide; change 1) and put the approach the car is waiting on first
        for its gap (change 2), a run-up that has started holds its gap while that follower would brake at most
        entry_abort_m_s2 (change 3), and the record adds `approach` (changes 2 and 3).

        v3's description: gap selection at an active yield entry's stop line, with the dilemma rule. SUMO's mainline
        cars ignore a car on the minor approach until it crosses the stop line onto the junction, and then follow it as
        a leader by distance to the shared lane. So the gap is judged at the moment we cross the line, at the speed we
        would then have (select_gap): the car commits once the run-up from where it is would not reach the line before
        the planned time. A started commit holds while that follower would brake at most entry_abort_m_s2. Returns
        None away from an entry, else dict(committed, dilemma, arrive_s, go_s, entry_m_s, hold_m_s, stop_need, rear,
        gap_at_entry, response, waited_for, kept, stop_line, approach)."""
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
        lane_front = (None if not own_front or own_front['bumper_gap_m'] > s['idm_range_m'] else            # v13: 1
                      (own_front['bumper_gap_m'], _speed(state, own_front)))                                 # v13: 1
        on_approach = (previous.get('rear') if previous.get('approach') and not previous.get('committed')    # v13: 2
                       else None)                     # the gap of the approach the car is waiting on       # v13: 2
        plan = select_gap(stop, speed, stream, state.get('length', 5.), self._free_road(state),            # v13: 1
                          lane_front=lane_front, prefer=on_approach)                                         # v13: 1, 2
        kept = False
        if plan['waited_for'] and previous.get('committed') and not previous.get('dilemma'):
            keep = select_gap(stop, speed, stream, state.get('length', 5.), self._free_road(state),
                              safe=s['entry_abort_m_s2'])
            if not keep['waited_for']:                     # the run-up has started: it holds
                plan, kept = keep, True
        if not kept and running_up(previous) and plan['rear'] != previous['rear']:                     # v13: 3
            keep = select_gap(stop, speed, stream, state.get('length', 5.), self._free_road(state),    # v13: 3
                              safe=s['entry_abort_m_s2'], lane_front=lane_front, prefer=on_approach)   # v13: 3
            if keep['rear'] == previous['rear']:           # an approach's run-up holds its gap           # v13: 3
                plan, kept = keep, True                                                                # v13: 3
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
        decision.update(approach=approach_record(plan, previous, decision['committed'], s))           # v13: 2, 3
        self._commit[agent] = decision
        return decision
