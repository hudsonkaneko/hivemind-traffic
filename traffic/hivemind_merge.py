"""Hive-mind showcase: a car of ours merging into a close line (the pure pieces).

The user, December 3, 2026: "Yes, start it", in answer to "Start the merge into this line at the I-110 lane end,
with up to 600 s of SUMO?" (documentation/hivemind-showcase-driving-v01.md, piece 3).

A close line (traffic/hivemind_gaps.py, 0.2 s between talking cars of ours) has no room for a car to move into: at
40 mph its gaps are 6 m. The environment's own lane-change rule asks for 1.5 s to the car ahead and to the car
behind, a hole of 64 m. So a merge into the line needs four things, and each is here as arithmetic:

1. **The place is the one beside the entering car at the line's speed** (`projected`). A car that has just come off
   its ramp is slower than the line and still speeding up, so the line is passing it. Asked for where it is, the
   place would be several cars further back by the time it is taken. So the car describes itself to its helpers as
   it will be once it has reached the line's speed: at that speed, and as far back as it will have fallen.
2. **A place is agreed by radio** (traffic/hivemind_call.py, unchanged): the entering car asks, the cars of the
   line answer, and the first car that is not already ahead of the place becomes the car behind it
   (`offer_settings`). A car counts as ahead of the place once the entering car could line up behind it without
   having to gain on it: the line runs at the road's limit, so a car beside it can fall back but cannot catch up.
3. **The hole is opened by following** (`place_term`). The entering car follows the car ahead of its place as if it
   were already behind it: a leader in the next lane, a "virtual leader". The car behind the place follows the car
   ahead of the place at the width of the hole (`hole_gap`), and the entering car as a leader in the next lane.
   Each aims `merge_margin_m` further back than the line's own gap and brakes at most `merge_brake_m_s2` for it.
   When they have settled, the hole is the entering car's length and a close gap on each side: 18.5 m at 40 mph.
4. **The lane change is tested with the line's own gaps** (`place_check`), for these cars only: between the entering
   car and a talking car of ours ahead of its place, and between it and the car that agreed to be behind it. Each
   gap must be at least what the close-following bound itself allows, now and 3.1 s on at constant speeds. That is
   the environment's 3.1 s look-ahead with the close gap in place of the 1.5 s one.

Everything else about a lane change stays the environment's: no change on a junction, 5 s between changes, the
run-out of the lane, and the rule that a car leaving an ending lane must first have matched its speed target or be
near the lane's end.

The line's own following rule (`traffic/hivemind_gaps.cacc`) is not used for the hole. It is made to hold a gap, and
closes an error of a metre at a sixth of a metre a second: a hole of 12 m more would take a quarter of a minute.
`approach` is made to change a gap: the speed difference wanted grows with the square root of the distance left,
which is the shape of a steady braking, and is in proportion to it over the last metre and a half.

No SUMO and no environment import here. The driver (traffic/hivemind_driver.py) and the environment class
(environments/hivemind_env.py) call these, and only when the gap table's `merge` is on.
"""
from __future__ import annotations

import math

from traffic import hivemind_gaps as G

SCHEMA = 'hivemind_merge_v01'
HORIZON_S = 3.1                # how far ahead the lane-change test looks: the environment's own (v04's projection)


def bumper_gap(behind, ahead):
    """The gap from `behind`'s front end to `ahead`'s rear end, along `behind`'s direction of travel, for two cars in
    the same lane or in lanes side by side. Negative while they overlap or `ahead` is not ahead. (SUMO's position is
    the middle of a car's front end; its angle is 0 for north and grows clockwise.)"""
    h = math.radians(behind['angle'])
    forward = (ahead['x'] - behind['x']) * math.sin(h) + (ahead['y'] - behind['y']) * math.cos(h)
    return forward - ahead.get('length', 4.8)


def place_gap(speed, s):
    """The gap a car keeps to a leader while a place is being made: the line's own gap and the margin."""
    return s['standstill_m'] + s['short_gap_s'] * speed + s['merge_margin_m']


def hole_gap(speed, entering_speed, length, s):
    """The gap the car behind a place keeps to the car ahead of the place: the entering car's length, its gap to
    the car ahead, and this car's gap to it."""
    return place_gap(speed, s) + length + place_gap(entering_speed, s)


def approach(error, s):
    """The speed difference wanted (m/s; positive: faster than the leader) for a gap that is `error` metres too
    wide (negative: too narrow). In proportion to the error over the last metres (`merge_settle_s`), and beyond
    them the difference that a steady `merge_approach_m_s2` takes away in the distance left. The two parts meet
    with the same value and the same slope."""
    a, tau = s['merge_approach_m_s2'], s['merge_settle_s']
    size = abs(error)
    if size <= a * tau * tau:
        return error / tau
    return math.copysign(math.sqrt(2. * a * (size - a * tau * tau / 2.)), error)


def place_term(speed, leader_speed, leader_planned, gap, s, want_m=None):
    """The acceleration that brings a car to `want_m` behind a leader (the place's own gap if not given) and holds
    it there: the leader's planned acceleration, and `merge_gain_per_s` times how far the speed difference is from
    the one `approach` wants. Never braking harder than `merge_brake_m_s2`, and within the car's own limits."""
    want = place_gap(speed, s) if want_m is None else want_m
    wanted = leader_planned + s['merge_gain_per_s'] * (approach(gap - want, s) - (speed - leader_speed))
    return max(-s['merge_brake_m_s2'], min(s['accel_m_s2'], wanted))


def projected(position, speed, line_speed, s):
    """(position, speed) of an entering car as its helpers are told it: at the line's speed, and as far back as it
    will have fallen by the time it has reached that speed. `position` is along the lane it will enter, negative
    while that lane has not started (the car is still on its ramp).

    Two parts. On its ramp the car keeps its speed, so the line gains on it for as long as the ramp lasts: a car
    at the line's speed that reaches the lane's start at the same moment is line speed / speed times as far from
    it. From there the car speeds up at `merge_run_up_m_s2`, and falls back the square of the speed it lacks over
    twice that. A car already at the line's speed, or faster, is where it is."""
    short = max(0., line_speed - speed)
    if position < 0. and short > 0.:
        position *= line_speed / max(speed, 1.)
    return position - short * short / (2. * s['merge_run_up_m_s2']), max(speed, line_speed)


def change_ok(speed, front, rear, s, horizon_s=HORIZON_S):
    """The lane-change test for a car with an agreed place. `front` and `rear` are (gap m, speed m/s) of the car
    ahead of the place and of the car behind it, or None where there is none.

    Each gap must be at least the smallest the close-following bound allows for the pair's speeds
    (`G.min_gap_m` with the bound's own delay), now and `horizon_s` later if both kept their speeds. Returns
    (ok, the two checks)."""
    delay = s['delay_s'] + s['bound_step_s']
    checks, ok = {}, True
    for name, other in (('front', front), ('rear', rear)):
        if other is None:
            continue
        gap, other_speed = other
        follower, leader = (speed, other_speed) if name == 'front' else (other_speed, speed)
        need = G.min_gap_m(follower, leader, s, delay)
        later = gap + (leader - follower) * horizon_s
        fine = min(gap, later) >= need - 1e-9
        checks[name] = dict(gap_m=round(gap, 3), later_m=round(later, 3), need_m=round(need, 3), ok=fine)
        ok = ok and fine
    return ok, checks


def talking(car, members, age_of, s):
    """The cars whose status messages with `car` are fresh both ways: it hears them and they hear it. `members` are
    the cars that follow by the gap table; `age_of(listener, sender)` is the age in seconds of the sender's last
    message to the listener, or None. A place's test holds only between cars that are talking."""
    return {other for other in members if other != car
            and G.kind(other, members, age_of(car, other), s) == G.TALKING
            and G.kind(car, members, age_of(other, car), s) == G.TALKING}


def place_check(speed, front, rear, place, talking, s):
    """`change_ok` for a car's agreed place, from the neighbours the environment gives for the side of the place
    (each a dict with id, bumper_gap_m and relative_speed_m_s, or None). `talking`: the cars whose status messages
    with this car are fresh, both ways.

    None when the test is not this one: the car behind is not the one that agreed, or a car on either side is not
    talking. Then the ordinary rule stands. Else (ok, the checks)."""
    if not rear or rear.get('id') != place['rear'] or rear['id'] not in talking:
        return None
    if front and front.get('id') not in talking:
        return None
    ahead = None if not front else (front['bumper_gap_m'], max(0., speed + front['relative_speed_m_s']))
    behind = (rear['bumper_gap_m'], max(0., speed + rear['relative_speed_m_s']))
    return change_ok(speed, ahead, behind, s)


def offer_settings(ghost_settings, need, s):
    """The settings a helper costs its offer with (traffic/hivemind_ghost.offer) when the place is in a close line.
    The gap behind the entering car is the place's own. And a car counts as ahead of the place once its front end
    is more than `merge_margin_m` ahead of the entering car's (as time at the entering car's speed): the entering
    car can then take its gap behind that car by falling back, with no need to gain on a line that runs at the
    road's limit."""
    return dict(ghost_settings, time_gap_s=s['short_gap_s'], min_gap_m=s['standstill_m'] + s['merge_margin_m'],
                help_brake_m_s2=s['merge_brake_m_s2'],
                headway_s=s['merge_margin_m'] / max(need['speed'], 1.))
