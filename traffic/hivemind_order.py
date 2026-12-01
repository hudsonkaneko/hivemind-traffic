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

Nothing above lets a car enter. A car with a place is still behind another car before its stop line, and once it is
first in its line expert v12's own gap test decides, as in v05.

Added for the binding commitment (decision H-19, the user on November 30, 2026: "Yes, with commitment"; switched on
by `bond_m_s2`, off in rule:hivemind-v06-order; the driver's side is traffic/hivemind_driver._bond):
- `bondable`: a car of ours can be bound as the car behind a planned crossing if steady braking of no more than
  `bond_m_s2` brings it to the environment's own following gap by then. That is far less than `ready` asks;
- `front_time` and `timed`: a car that runs up on a bond crosses its line no nearer than `bond_headway_s` behind the
  car ahead of its place, on a steady acceleration that arrives then;
- `candidate` tries the car a ramp car is already asking first (`prefer`).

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
    bond_m_s2=None,           # decision H-19 ("Yes, with commitment"): a helper that has agreed is bound, and its ramp
                              # car may run up before expert v12's gap test has passed, once the helper can be at the
                              # environment's following gap behind it with no more than this much steady braking.
                              # None: off, and v12's test alone lets a ramp car speed up toward its line
    brake_test_s=None,        # a check, not a way to drive: a car that ran up on a bond brakes as hard as it can
                              # for this long from the decision it has crossed its stop line
    # What code check 24 showed of the bond (documentation/hivemind-mappo-plan-v02.md, "Phase 1: the bond"):
    bond_headway_s=1.7,       # a car that runs up on a bond crosses its line no nearer than this (and bond_front_m)
    bond_front_m=2.0,         # behind the car ahead of its place. The gate's floor is 1.5 s; a helper that has
                              # slowed for the ramp car before is a slow car ahead, and one car crossed 1.48 s
                              # behind it. Expert v7's own rule is 1.0 s after that car's front passes
    bond_on_time_m_s2=-.5,    # it starts its run-up only if a steady acceleration no lower than this reaches the
                              # line at that time (expert v8's wait_on_time_m_s2)...
    bond_late_m_s2=-2.0,      # ...and once running up it keeps the bond while that acceleration is no lower than this
    bond_lead=1.2,            # a bound helper brakes this much more than the steady rate it needs, so that it is
                              # early. The first rule braked at the firm limit for any shortfall over 10 m: 3.0 m/s^2
                              # for a second where 1.4 was needed
    gate_slack_m_s=None,      # a car with a place drives no more than this under the environment's own target on
                              # account of its place. None: off (v06-order slows early and runs up). The merge gate
                              # grades the 8 s before a merge against that target, and a car that slowed early for
                              # its place was under it for 2.4 s of them...
    gate_window_s=6.3,        # ...so that holds from this long before the crossing the car expects (the one agreed
                              # with its helper, else its plan's): the gate's 8 s, less the 1.7 s from a car's line
                              # to the end of its merge (code check 24: 8.3 to 10.0 s and 13.1 to 14.8 s). Before
                              # that it may slow early for its place. (Code check 25 held it throughout: the third
                              # and fourth cars closed up on the car ahead, reached the line with no room for a
                              # run-up, and their helpers could no longer be bound.) None: throughout
    # What Phase 2's round 1 showed (step d2-02, 120 development rows; documentation/hivemind-mappo-plan-v02.md,
    # "Phase 2 results"). Each is off (None) in rule:hivemind-v06:
    ask_again_s=None,         # a yield-line call that ends before any helper has agreed (the car asked is busy or
                              # merging itself, or the plan has moved to another car) does not make the car wait the
                              # call's 3 s before asking again: it asks its next choice at once, and leaves the car
                              # that said no alone for this long. Round 1: 135 of 310 asks were declined, 286 of the
                              # answers "busy", and 134 cars asked again exactly 3.0 s later
    bond_keep_m_s2=None,      # a ramp car keeps its call while its helper could still be there with this much steady
                              # braking, and runs up only at `bond_m_s2` or less. With None it gives the call up at
                              # the call's own 1.5 m/s^2 (code check 25: given up at 1.49 and rising)
    firm_stop_m_s2=None,      # a car whose helper is holding a gap approaches its line able to stop this firmly,
    firm_stop_lag_s=.6,       # after this much lag, in place of expert v12's comfortable stop-line term (which holds a
    firm_stop_margin_m=2.0,   # car to 9 m/s at 40 m; at 2.5 m/s^2 this allows 12.4). Round 1: cars were kept to 8 to 10 m/s
    firm_stop_gain_per_s=2.,  # 30 to 50 m out while the environment's planner said go, and failed the gate's speed
    firm_stop_for_s=3.,       # match. It lasts this long after the helper is lost, so the car is not thrown back
                              # onto the comfortable rule at a speed that rule would brake hard for
    bond_min_entry_m_s=None,  # a ramp car starts a run-up on a bond only if it would cross its line at this speed or
                              # more; otherwise it lets its helper go and waits as expert v12 would. The first car in
                              # a line does not ask at all while a full run-up from where it is would be slower.
                              # Round 1 and step d2-03: a car that ran up from 1 to 4 m/s within 8 m of its line
                              # crossed at 2 to 5 m/s, and the helper behind it finished 9 to 13 s later
    # What round 2 showed (step d2-04). Each keeps v06's behaviour at its default:
    places=True,              # False: only the first car in a line cooperates. A car behind another car of ours gets
                              # no place and asks nobody; it drives as v05 does until it is first. Round 2: the
                              # later cars' run-ups started from a crawl at the line (crossing at 2 to 8 m/s), and
                              # with the minimum crossing speed they were refused at the last moment, crawled 8 to
                              # 10 s more and crossed at 0.7 m/s
    bond_drop_early=False,    # with `bond_min_entry_m_s`: a car lets its helper go as soon as a full run-up from
                              # where it is would cross slower than that, not only when everything else is ready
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


def bondable(distance, speed, arrive_s, entry_m_s, length=5., bond_m_s2=1.5):
    """Whether a car of ours can be bound as the car behind a ramp car's planned crossing: it can be at the
    environment's following gap behind the ramp car when it crosses, with no more than `bond_m_s2` of steady
    braking from now (traffic/hivemind_ghost.promise_brake). This is what a bound helper commits to, and it is far
    less than `ready` asks: `ready` waits for expert v12's gap test, which a bound helper's ramp car does not."""
    brake = G.promise_brake(distance, speed, arrive_s, entry_m_s, length)
    return brake is not None and brake <= bond_m_s2


def front_time(stop, entry_m_s, stream=(), leaders=(), length=5., o=SETTINGS):
    """The earliest time a car `stop` from its line may cross it at `entry_m_s` and be `bond_headway_s` and
    `bond_front_m` behind every car ahead of its place. 0 with no car ahead.

    `stream`: the cars that pass its stop-line point before it, [(distance to that point, speed, id, params)].
    `leaders`: the cars already nearer the shared lane than it is, [(bumper gap in the shared projection, speed)].
    Both at their present speeds. A car that passes the point `d / v` from now has its rear `v (T - d / v) - length`
    past it at T; a car `gap` ahead now is `gap + v T - stop` ahead when this car has covered `stop`."""
    room = o['bond_headway_s'] * entry_m_s + o['bond_front_m']
    times = [(max(0., d) + length + room) / max(v, 1.) for d, v, _, _ in stream]
    times += [(stop + room - gap) / max(v, 1.) for gap, v in leaders]
    return max(times, default=0.)


def timed(stop, speed, T):
    """The steady acceleration that covers `stop` in T from `speed`, and the speed it arrives with."""
    a = 2. * (stop - speed * T) / (T * T)
    return a, speed + a * T


def firm_stop_speed(stop, o=SETTINGS):
    """The fastest a car may be `stop` from its line and still stop `firm_stop_margin_m` short of it, braking at
    `firm_stop_m_s2` after `firm_stop_lag_s`: v^2 / 2b + v lag = room."""
    b, lag = o['firm_stop_m_s2'], o['firm_stop_lag_s']
    room = max(0., stop - o['firm_stop_margin_m'])
    return -b * lag + (b * b * lag * lag + 2. * b * room) ** .5


def firm_stop_term(stop, speed, o=SETTINGS):
    """The term that keeps a car under `firm_stop_speed`: so much per m/s over it, never harder than the firm
    braking itself by more than a fifth. Positive (no limit) while the car is under it."""
    return max(-1.2 * o['firm_stop_m_s2'], o['firm_stop_gain_per_s'] * (firm_stop_speed(stop, o) - speed))


def candidate(stop, speed, stream, ours, taken=(), length=5., cap=20., not_before=0., headway_s=1., plan=None,
              ready_s=None, bond_m_s2=None, s=v7.SETTINGS, prefer=None):
    """The car to ask, with the plan the ramp car would then drive: dict(helper, arrive_s, entry_m_s, hold_m_s,
    keeps), or None.

    The cars that could be asked, in the order they pass: each car the ramp car's own plan waits for whose holding
    back would let it in sooner (the plan on the stream ahead of that car must arrive no more than `headway_s`
    after the car itself passes); then the car behind the gap the plan would take anyway, which is asked to keep
    that gap (`keeps`). Only cars of `ours` that no ramp car ahead has `taken`. With `bond_m_s2`, the first of them
    that can be bound (`bondable`); else with `ready_s`, the first that can be ready in time (`ready`); with
    neither, the first.

    `prefer`: the car this ramp car is already asking. It is tried first, also when the plan has moved on and no
    longer names it, so a call lasts while its helper can still do it. (Code checks 24 and 25: a car asked at
    3.2 s, another car was first by its plan one decision later, the call was cancelled, and the same helper was
    asked again when the 3 s wait between calls had passed.)"""
    plan = plan or place(stop, speed, stream, length, cap, not_before, s=s)
    when, cars = passes(stream), {car[2]: car for car in stream}
    options = []
    for helper in ([prefer] if prefer in cars and prefer != plan['rear'] else []) + plan['waited_for']:
        if helper not in ours or helper in taken or any(helper == h for h, _ in options):
            continue
        ahead = [car for car in stream if when[car[2]] < when[helper]]
        would = place(stop, speed, ahead, length, cap, not_before, s=s)
        if when[helper] >= would['T'] - headway_s:       # else it passes before this car could arrive anyway
            options.append((helper, would))
    if plan['rear'] in ours and plan['rear'] not in taken:
        keeps = (plan['rear'], plan)
        options = [keeps] + options if plan['rear'] == prefer else options + [keeps]
    for helper, would in options:
        distance, their_speed, _, params = cars[helper]
        if bond_m_s2 is not None:
            able = bondable(distance, their_speed, would['T'], would['u'], length, bond_m_s2)
        else:
            able = ready_s is None or ready(distance, their_speed, params, would['T'], would['u'], length, ready_s,
                                            s=s)
        if able:
            return dict(helper=helper, arrive_s=would['T'], entry_m_s=would['u'],
                        hold_m_s=approach(would, stop, cap), keeps=helper == plan['rear'])
    return None
