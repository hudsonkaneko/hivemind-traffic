"""Hive-mind plan v02, Phase 1: a place in the merge order for a ramp car that is not first in its line.

The user, November 30, 2026: "ok lets continuie while continually looking at the tests and metrics", after Phase 0
(documentation/hivemind-mappo-plan-v02.md, decision H-15: build driver v06).

What Phase 0 found (documentation/evidence/hivemind-room/): in rule:hivemind-v05 only the first car in a ramp line may
ask for room, and it asks 4 to 5 s before it arrives, which is too late for gentle braking. The cars behind it have 7
to 11 s and may not ask. They also plan as if the car ahead of them were not there: expert v12's gap choice looks
only at the mainline stream, so a queued car "commits" to a gap and is then held by the car ahead (124 of v05's 134
switches from go to wait).

A ramp car behind another car of ours in its line therefore gets a **place**:
- it plans to cross its stop line no sooner than `turn_headway_s` after the car ahead of it plans to;
- its gap is then chosen as expert v7 chooses one (`place`: traffic/v16_rule_expert_v7.earliest_gap with that one
  more condition);
- the car to ask is the first car it would wait for that is ours, that no ramp car ahead of it is already using, and
  whose holding back would let it in sooner (`candidate`: traffic/hivemind_driver._whom_to_ask for a car with a
  place). One helper serves one ramp car.

Added from what the code checks showed (documentation/hivemind-mappo-plan-v02.md, "Phase 1 results so far"):
- `ready`: the car asked must be acceptable to expert v12's gap test about 4 s before the ramp car crosses, so the
  car asked is the first that can be, which is often one car further back than the first-come place;
- the car behind the gap a plan would take anyway can be asked to keep that gap;
- `approach`: a car with a place holds a little under its steady speed, so that its last 3 s are a run-up.

Nothing here lets a car enter. A car with a place is still behind another car before its stop line, and once it is
first in its line expert v12's own gap test decides, as in v05.

Pure: no SUMO, no environment import.
"""
from __future__ import annotations

from traffic import hivemind_ghost as G
from traffic import v16_rule_expert_v7 as v7
from traffic.v15_rule_expert import background_response, entry_options, run_up

SCHEMA = 'hivemind_order_v01'
SETTINGS = dict(
    turn_headway_s=2.0,       # a car plans to cross its stop line no sooner than this after the car ahead in its line
    timeout_s=30.,            # a confirmed call may last this long: the fourth car in a line asks 10 to 15 s before
                              # it arrives, and the call's own 15 s would end it at the stop line
    ready_s=4.0,              # a helper must be acceptable to expert v12's gap test this long before the ramp car
                              # crosses: about when a car at 9 m/s starts to brake for its stop line (code check 20)
    run_up_s=3.0,             # expert v8 runs every waiting car up to its line over its last 3 s (wait_run_up_s)...
    run_up_m_s2=1.2,          # ...and a car with a place holds a speed that makes that run-up this strong, under the
                              # environment's drive ceiling of about 1.3 m/s^2 (code check 22: at the steady speed
                              # the run-up was nothing, and cars with a held gap crossed at 6 to 8 m/s)
)
EPS = 1e-9


def passes(stream):
    """{car: when it passes our stop-line point} of a stream [(distance to that point, speed, id, IDM params)], as
    v7's earliest_gap times it."""
    return {vid: max(0., d) / max(v, 1.) for d, v, vid, _ in stream}


def place(stop, speed, stream, length=5., cap=20., not_before=0., safe=None, s=v7.SETTINGS):
    """v7's gap choice (traffic/v16_rule_expert_v7.earliest_gap, copied) with one more condition: the car does not
    arrive at its stop line before `not_before` seconds from now. The changed lines are marked v06.

    Returns v7's dict(T, u, hold, go_s, rear, gap_at_entry, response, waited_for) and `late` (the condition, not the
    run-up, sets the earliest arrival). With not_before=0 it is earliest_gap exactly."""
    safe = s['entry_safe_m_s2'] if safe is None else safe
    go_time, go_speed = run_up(speed, stop, max(cap, .1))
    passing = sorted((max(0., d) / max(v, 1.), v, vid, params) for d, v, vid, params in stream)
    late = not_before > go_time + EPS                                                    # v06
    arrival, waited = max(go_time, not_before), []                                       # v06
    for when, rear_speed, vid, params in passing:
        clear_at = v7.front_hold(when, rear_speed, go_speed, s)
        if when < arrival:
            if clear_at > arrival:
                arrival, waited = clear_at, waited + [vid]
            continue
        behind = rear_speed * (when - arrival) - length
        options = [(go_speed, None)] if not (waited or late) else entry_options(stop, speed, arrival, cap)   # v06
        for u, hold in options:                 # the gentlest way that makes this gap acceptable
            response = background_response(rear_speed, u, max(behind, .1), max(rear_speed, 1.), params)
            if behind > 0. and response >= -safe:
                return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=vid, gap_at_entry=behind,
                            response=response, waited_for=waited, late=late)
        arrival, waited = clear_at, waited + [vid]
    u, hold = (go_speed, None) if not (waited or late) else entry_options(stop, speed, arrival, cap)[0]      # v06
    return dict(T=arrival, u=u, hold=hold, go_s=go_time, rear=None, gap_at_entry=None, response=None,
                waited_for=waited, late=late)


def hold(plan, stop, cap):
    """The speed a car with a place holds while it is not first in its line: the plan's own way of waiting, or the
    steady speed that reaches the line at the planned time when the plan needs no waiting."""
    if plan['hold'] is not None:
        return plan['hold']
    return min(max(cap, .1), stop / max(plan['T'], .1))


def approach(plan, stop, cap, o=SETTINGS):
    """The speed a car with a place holds until its last `run_up_s`: slow early, then run up.

    At the steady speed (the distance over the time) a car arrives on time with no run-up at all. Held a little
    under it, the constant acceleration that still reaches the line at the planned time, which expert v8 asks of
    every waiting car in its last 3 s, is `run_up_m_s2`, and the car crosses `run_up_s` x `run_up_m_s2` faster than
    it approached. With less time than that to go, the plan's own way of waiting."""
    if plan['T'] <= o['run_up_s'] + EPS:
        return hold(plan, stop, cap)
    slow = (stop - .5 * o['run_up_m_s2'] * o['run_up_s'] ** 2) / plan['T']
    return min(max(cap, .1), max(slow, .5))              # never under expert v3's 0.5 m/s crawl


def ready(distance, speed, params, arrive_s, entry_m_s, length=5., ready_s=4., safe=None, g=G.SETTINGS,
          s=v7.SETTINGS):
    """Whether a car of ours can be the car behind a ramp car's planned crossing in time.

    Expert v12's gap test judges the car behind as it is at that moment, at the speed it then has. So it is not
    enough that gentle braking opens the gap by the crossing: the test has to pass `ready_s` before it, or the ramp
    car brakes for its stop line, enters slower and needs a larger gap still. Code check 20: a helper at 23.5 m/s
    braked at 1.0 m/s^2 for 7 s behind a ramp car crossing at 9 m/s, the test never passed, and the ramp car
    crawled.

    Here the car brakes at the call's limit from now until `ready_s` before the crossing (never below the call's
    lowest speed) and holds that speed. It is ready if it would then be the gap v12's test accepts, and the
    helper's own margin, behind the ramp car when it crosses (traffic/hivemind_ghost.accept_gap, yield_term)."""
    safe = s['entry_safe_m_s2'] if safe is None else safe
    limit = g['help_brake_m_s2']
    lead = max(0., arrive_s - ready_s)
    slower = min(limit * lead, max(0., speed - g['min_speed_m_s']))
    braking = slower / limit
    then = speed - slower
    left = distance - (speed * braking - .5 * limit * braking * braking + then * (lead - braking))
    behind = left - then * (arrive_s - lead) - length
    return behind >= G.accept_gap(then, entry_m_s, params, safe) + g['yield_margin_m'] + g['yield_margin_s'] * then


def candidate(stop, speed, stream, ours, taken=(), length=5., cap=20., not_before=0., headway_s=1., plan=None,
              ready_s=None, s=v7.SETTINGS):
    """The car to ask, with the plan the ramp car would then drive: dict(helper, arrive_s, entry_m_s, hold_m_s,
    keeps), or None.

    The cars that could be asked, in the order they pass: each car the ramp car's own plan waits for whose holding
    back would let it in sooner (the plan on the stream ahead of that car must arrive no more than `headway_s`
    after the car itself passes); then the car behind the gap the plan would take anyway, which is asked to keep
    that gap (`keeps`). Only cars of `ours` that no ramp car ahead has `taken`. With `ready_s`, the first of them
    that can be ready in time (`ready`); without it, the first."""
    plan = plan or place(stop, speed, stream, length, cap, not_before, s=s)
    when, cars = passes(stream), {car[2]: car for car in stream}
    options = []
    for helper in plan['waited_for']:
        if helper not in ours or helper in taken:
            continue
        ahead = [car for car in stream if when[car[2]] < when[helper]]
        would = place(stop, speed, ahead, length, cap, not_before, s=s)
        if when[helper] >= would['T'] - headway_s:       # else it passes before this car could arrive anyway
            options.append((helper, would))
    if plan['rear'] in ours and plan['rear'] not in taken:
        options.append((plan['rear'], plan))
    for helper, would in options:
        distance, their_speed, _, params = cars[helper]
        if ready_s is None or ready(distance, their_speed, params, would['T'], would['u'], length, ready_s, s=s):
            return dict(helper=helper, arrive_s=would['T'], entry_m_s=would['u'],
                        hold_m_s=approach(would, stop, cap), keeps=helper == plan['rear'])
    return None
