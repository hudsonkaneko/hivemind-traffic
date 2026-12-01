"""Hive-mind MAPPO plan v01, Phase 1: opening a gap for the moment the asker arrives (the "ghost").

When a car of ours agrees to help a call, it follows a ghost of the asker: it treats the asker as if it were already
ahead of it in its own lane, as far from the merge point as the asker really is. Following that ghost by its normal
rule opens the gap gradually, and the gap is the right size when the asker arrives. This is the published
"virtual vehicle" method (plan, source [6]).

Phase 0 found what this has to fix: plan v16's model made the ramp car wait for a gap and then run up, so it still
entered slowly. Here the gap is timed to the asker, not the asker to the gap.

Three pure pieces (no SUMO, no environment import):
- `offer(me, need)`: what a helper answers an ask with. Whether it would be the car behind the asker's gap ('rear')
  or ahead of it ('front'), how far it must fall back, how hard it must brake to do that by the asker's arrival, and
  what that costs it in time. It declines when gentle braking cannot open the gap in time.
- `ghost(my_to_point_m, need)`: the virtual leader, as the gap and speed the helper should follow.
- `ghost_term(speed, ghost, ...)`: the acceleration that follows it, by the rule driver's own following formula
  (traffic/v15_rule_expert.idm_interaction), never braking harder than the call allows. Used at a yield line.
- `beside_term(speed, ghost, ...)`: the same for a lane change, where the asker runs beside the helper's lane. The
  helper does not close on the asker at all (it matches the asker's speed), and it keeps the gap the environment's
  own lane-change check asks for. Code check 1 showed why: a helper that was allowed to close on the asker, as the
  following formula allows while the gap is large, made the asker's check fail on closing speed, and the two cars
  then slowed each other down.

Distances are along each car's own lane to the merge point (`to_point_m`): the start of the lane the asker enters.
The asker sends its own in every confirm, so the helper needs no map of the asker's road.

The numbers:
- A helper brakes at most 1.0 m/s^2 for a call (the level plan v16's offline check used), and 0.5 m/s^2 when a
  human driver is close behind it, so that driver only has to lift off.
- The gap the helper keeps behind the ghost is the rule driver's merge spacing (1.2 s and 3.0 m, experts v10 and v5),
  with its IDM numbers (1.8 and 2.0 m/s^2).
- A helper is never asked to drop below 5 m/s (plan v16's movement check M2).
"""
from __future__ import annotations

import math

from traffic.hivemind_call import DECLINE, FRONT, REAR

SCHEMA = 'hivemind_ghost_v01'
SETTINGS = dict(
    help_brake_m_s2=1.0,                 # a helper's hardest braking for a call
    help_brake_human_behind_m_s2=.5,     # the same with a human driver close behind it
    time_gap_s=1.2, min_gap_m=3.0,       # the gap kept behind the ghost: the rule driver's merge spacing
    a_max_m_s2=1.8, b_comfort_m_s2=2.0,  # the rule driver's IDM numbers
    headway_s=1.0,                       # the asker enters at least this long after the car ahead of its gap
    min_speed_m_s=5.0,                   # a helper is never asked to go slower than this
    ghost_range_m=250.,                  # a ghost further ahead than this does not bind
    follower_gap_s=3.0,                  # a car this close behind the helper is slowed with it
    match_gain_per_s=1.0,                # beside: how hard the helper pulls its speed down to the asker's
    check_horizon_s=3.1,                 # beside: the environment's lane-change check looks this far ahead
    beside_margin_m=2.0,                 # beside: room kept over the check's own gap
    floor_margin_m_s=2.0,                # a helper is not slowed further than this below the speed it agreed at
    promise_trust_m_s2=1.5,              # v02, a yield line: the asker counts on its helper, and the helper stays in
                                         # the call, while this much steady braking would still hold the gap
    promise_settled_s=.5,                # ...and in the asker's last half second the helper no longer withdraws
    promise_firm_m_s2=3.0,               # v03: once the asker has committed, its helper holds the gap this firmly
    yield_margin_m=2.0, yield_margin_s=.15,   # v03: room over the gap the asker's own test needs, fixed and per m/s
    yield_gain_per_s2=.3,                # v03: how hard a shortfall of that room is braked for, per metre
    rear_hold_gain_per_s=2.0,            # v04: the car behind a committed merge is pulled back to its speed this hard
    rear_hold_s=30.,                     # v04: and is let go after this long whatever has happened
)
MOVING_M_S = .5


def desired_gap(speed, leader_speed, s=SETTINGS):
    """IDM's desired gap behind a leader: s0 + max(0, v T + v dv / (2 sqrt(a b)))."""
    closing = speed * (speed - leader_speed) / (2. * math.sqrt(s['a_max_m_s2'] * s['b_comfort_m_s2']))
    return s['min_gap_m'] + max(0., speed * s['time_gap_s'] + closing)


def idm_term(speed, leader_speed, gap, s=SETTINGS):
    """The rule driver's following term, a_max (1 - (s*/gap)^2) (traffic/v15_rule_expert.idm_interaction)."""
    return s['a_max_m_s2'] * (1. - (desired_gap(speed, leader_speed, s) / max(gap, .1)) ** 2)


def passing_s(to_point_m, speed):
    """Seconds until a car reaches the merge point at its present speed (None if its lane does not lead there)."""
    return None if to_point_m is None else to_point_m / max(speed, MOVING_M_S)


def offer(me, need, s=SETTINGS):
    """A helper's answer to an ask.

    `me`: dict(to_point_m, speed, and optionally leader_passes_s (when the car ahead of me reaches the point, None if
    none in range), leader (its id), human_behind (bool), followers (cars close behind me that slow with me)).
    `need`: the asker's dict(to_point_m, speed, length, eta_s (when it would reach the point if it did not wait),
    entry_speed (its speed there)).

    The asker cannot enter before my leader has passed by the headway, so the gap is sized for
    T = max(eta, leader's passing time + headway). At T, at my present speed, I would be `have` metres short of the
    point; I must be `want` = the asker's length + my following gap behind it at the speed I will have then. Braking
    steadily until T by dv in all drops me back dv T / 2, so the least dv solves
    have + dv T / 2 = length + desired_gap(speed - dv, asker's entry speed). The left side grows with dv and the
    right side shrinks, so the answer is found by halving. Time lost is the distance fallen back over my speed."""
    if me.get('to_point_m') is None:
        return dict(can=DECLINE, reason='not_in_lane')
    mine = passing_s(me['to_point_m'], me['speed'])
    eta = max(float(need['eta_s']), 0.)
    if mine < eta - s['headway_s']:
        return dict(can=FRONT, passes_s=round(mine, 2), cost_s=0., brake_m_s2=0.)
    after = me.get('leader_passes_s')
    T = max(eta, MOVING_M_S if after is None else after + s['headway_s'], .1)
    limit = s['help_brake_human_behind_m_s2'] if me.get('human_behind') else s['help_brake_m_s2']
    have = me['to_point_m'] - me['speed'] * T

    def spare(dv):                                    # room to spare behind the asker at T after slowing by dv
        return have + dv * T / 2. - need['length'] - desired_gap(me['speed'] - dv, need['entry_speed'], s)
    out = dict(opens_s=round(T, 2), leader=me.get('leader'))
    by_brake, by_speed = limit * T, max(0., me['speed'] - s['min_speed_m_s'])
    most = min(by_brake, by_speed)
    slower = 0.
    if spare(0.) < 0.:
        if spare(most) < 0.:                          # even the most it may slow is not enough
            why = 'too_late' if by_brake <= by_speed else 'too_slow'
            return dict(out, can=DECLINE, reason=why, short_m=round(-spare(most), 2))
        low, slower = 0., most
        for _ in range(40):
            mid = (low + slower) / 2.
            low, slower = (low, mid) if spare(mid) >= 0. else (mid, slower)
    short = slower * T / 2.
    cost = short / max(me['speed'], 1.)
    return dict(out, can=REAR, passes_s=round(mine, 2), cost_s=round(cost, 3),
                behind_cost_s=round(cost * me.get('followers', 0), 3),
                brake_m_s2=round(slower / T, 3), fall_back_m=round(short, 2),
                speed_then=round(me['speed'] - slower, 2),
                gap_m=round(desired_gap(me['speed'] - slower, need['entry_speed'], s) + need['length'], 2))


def ghost(my_to_point_m, need, s=SETTINGS):
    """The asker as a leader in my lane: dict(gap_m, speed), where the gap is from my front bumper to its rear one
    if it stood as far from the merge point as it really is. Negative while it is still level with or behind me.
    None if my lane does not lead to the point or the ghost is beyond `ghost_range_m`.

    A need with `arrive_s` (a yield line, driver v02) is a timed arrival: the leader is a car that drives at the
    asker's entry speed and reaches the point when the asker plans to. Code check 3 showed why the asker's own
    position is the wrong thing to follow there: the asker was crawling to time its arrival, and its helper
    overran it."""
    if my_to_point_m is None:
        return None
    if need.get('arrive_s') is not None:
        ahead, speed = need['entry_speed'] * max(0., need['arrive_s']), need['entry_speed']
    else:
        ahead, speed = need['to_point_m'], need['speed']
    gap = my_to_point_m - ahead - need['length']
    return None if gap > s['ghost_range_m'] else dict(gap_m=gap, speed=speed)


def accept_gap(speed, entry_speed, params, safe_m_s2):
    """The gap behind the asker at which the rule driver's own gap test accepts this car as the car behind
    (traffic/v15_rule_expert.select_gap): the car's SUMO following model, judged at its present speed with the asker
    entering at `entry_speed`, must ask for no more than `safe_m_s2` of braking. `params` are the car's own
    (accel, decel, tau, minimum gap). At its free speed that is: gap >= desired x sqrt(accel / safe)."""
    accel, decel, tau, min_gap = params
    desired = min_gap + max(0., speed * tau + speed * (speed - entry_speed) / (2. * math.sqrt(accel * decel)))
    return desired * math.sqrt(accel / safe_m_s2)


def yield_term(to_point_m, speed, need, params, safe_m_s2, s=SETTINGS, human_behind=False, firm=False):
    """v03, a yield line: the helper's term for an asker with a timed arrival. It eases off, at no more than the
    call's limit, until it would be `accept_gap` (and a margin) behind the asker at its present speed when the
    asker crosses; then it holds that speed. So the asker's own test passes on what the asker can see, early
    enough for the asker to keep its speed. Never positive: a helper does not speed up for a call.
    `firm`: the asker has committed, and the limit is `promise_firm_m_s2`."""
    limit = s['promise_firm_m_s2'] if firm else \
        s['help_brake_human_behind_m_s2'] if human_behind else s['help_brake_m_s2']
    behind = to_point_m - speed * max(0., need['arrive_s']) - need['length']
    want = accept_gap(speed, need['entry_speed'], params, safe_m_s2) + s['yield_margin_m'] + s['yield_margin_s'] * speed
    return max(-limit, min(0., s['yield_gain_per_s2'] * (behind - want)))


def guard_gap(speed, leader_speed):
    """The gap at which the environment's own following limit lets a car keep `speed` behind a leader
    (environments/highway_stage1_env.acceleration_constraints: speed <= leader + 0.5 (gap - 2.5 - 1.5 speed))."""
    return 2.5 + 1.5 * speed + 2. * max(0., speed - leader_speed)


def promise_brake(to_point_m, speed, arrive_s, entry_speed, length, most=3.):
    """The steady braking a helper needs from now to be the environment's following gap behind the asker when the
    asker reaches the point, `arrive_s` from now at `entry_speed`. 0 when it will be anyway; None when even `most`
    is not enough, or the helper's lane does not lead to the point."""
    if to_point_m is None:
        return None
    T = max(0., arrive_s)

    def spare(b):
        b = min(b, speed / T) if T > 0. else 0.                    # it does not reverse
        return to_point_m - (speed * T - b * T * T / 2.) - length - guard_gap(speed - b * T, entry_speed)
    if spare(0.) >= 0.:
        return 0.
    if spare(most) < 0.:
        return None
    low, high = 0., most
    for _ in range(40):
        mid = (low + high) / 2.
        low, high = (low, mid) if spare(mid) >= 0. else (mid, high)
    return high


def bond_term(to_point_m, speed, need, limit, lead=1.2, s=SETTINGS):
    """v06, a yield line: the term of a helper that is bound to its asker (plan v02, decision H-19: "Yes, with
    commitment"). The gap is the one the helper commits to: the environment's own following gap behind the asker
    when the asker crosses (`guard_gap`), plus yield_term's margin.

    yield_term eases off until expert v12's gap test would accept the helper as it stands, which for a fast helper
    behind a slow entry is 70 m or more (code check 20). A bound helper is not waiting for that test. Its asker may
    run up once the helper can be at the following gap with gentle braking, and the helper holds that gap.

    Two parts, the harder of them, never more than `limit` (the bond's own level until its asker has run up, the
    firm one after):
    - for the following gap itself, the steady rate that gets it there by the crossing (`promise_brake`), times
      `lead` so that it is early; the limit when even that is not enough;
    - yield_term's shape toward that gap and its margin (so much per metre it would be short at its present
      speed), at no more than the call's gentle limit: so it eases early, and is where it should be at the speed
      it has, which is what the environment's own gap planner looks at.
    Never positive: a helper does not speed up for a call. (Code check 24 used yield_term's shape for all of it: a
    helper that needed 1.4 m/s^2 braked at 3.0 for a second the moment its asker ran up.)"""
    hard = promise_brake(to_point_m, speed, need['arrive_s'], need['entry_speed'], need['length'], most=limit)
    if hard is None:
        return -limit
    behind = to_point_m - speed * max(0., need['arrive_s']) - need['length']
    want = guard_gap(speed, need['entry_speed']) + s['yield_margin_m'] + s['yield_margin_s'] * speed
    soft = min(s['help_brake_m_s2'], s['yield_gain_per_s2'] * max(0., want - behind))
    return -min(limit, max(lead * hard, soft))


def ghost_term(speed, shadow, s=SETTINGS, human_behind=False, firm=False):
    """The acceleration that follows the ghost, by the rule driver's following formula, never below the call's
    braking limit. None if there is no ghost to follow. `firm` (v03): the asker has committed and is on its way
    in, so the limit is `promise_firm_m_s2`: the helper holds the gap it promised."""
    if shadow is None:
        return None
    limit = s['promise_firm_m_s2'] if firm else \
        s['help_brake_human_behind_m_s2'] if human_behind else s['help_brake_m_s2']
    return max(-limit, idm_term(speed, shadow['speed'], shadow['gap_m'], s))


def required_gap(follower_speed, leader_speed):
    """The gap the environment's lane-change check asks for behind a leader
    (traffic/highway_flow_rl_v03_rewards.required_gap): the larger of 2.5 + 1.5 f and
    2.5 + 0.3 f + f^2/9 - l^2/18."""
    f, l = follower_speed, leader_speed
    return max(2.5 + 1.5 * f, 2.5 + .3 * f + f * f / 9. - l * l / 18.)


def beside_term(speed, shadow, s=SETTINGS, human_behind=False, match=True):
    """The acceleration of a helper behind an asker that is changing into its lane: the lower of
    - speed matching, gain x (asker's speed - mine), so the helper never closes on the asker, and
    - holding the gap the asker's lane-change check needs: the environment's required gap, plus the distance the
      helper would close in the check's 3.1 s, plus a margin, by the following formula;
    never braking harder than the call allows. None if there is no ghost to follow.

    With `match` off the helper only holds the gap. That is for a call made before the asker's lane starts, when
    the helper may be far behind an asker that is still slow on its ramp."""
    if shadow is None:
        return None
    limit = s['help_brake_human_behind_m_s2'] if human_behind else s['help_brake_m_s2']
    closing = max(0., speed - shadow['speed'])
    want = required_gap(speed, shadow['speed']) + s['check_horizon_s'] * closing + s['beside_margin_m']
    hold = s['a_max_m_s2'] * (1. - (want / max(shadow['gap_m'], .1)) ** 2)
    if not match:
        return max(-limit, hold)
    return max(-limit, min(hold, s['match_gain_per_s'] * (shadow['speed'] - speed)))


def slot_term(speed, front_speed, front_gap_m, s=SETTINGS):
    """An asker's own term while a helper holds the gap behind it (v02): it keeps the room its lane-change check
    needs behind the car ahead of the gap, by the same formula the helper uses behind it, never braking harder
    than a helper would. Plumbing check 6 showed why: the asker ran up to the gap's speed right behind that car,
    and its change was then refused for 9 s with 53 m free behind it."""
    closing = max(0., speed - front_speed)
    want = required_gap(speed, front_speed) + s['check_horizon_s'] * closing + s['beside_margin_m']
    return max(-s['help_brake_m_s2'], s['a_max_m_s2'] * (1. - (want / max(front_gap_m, .1)) ** 2))


def floor_speed(speed_agreed, entry_speed, s=SETTINGS):
    """The slowest a helper is taken for a call: `floor_margin_m_s` under the lower of the speed it agreed to slow
    to and the speed the asker said it would enter at, and never under `min_speed_m_s`. Below it the helper stops
    slowing: if the asker does not take the gap, the helper drives on, and it is not dragged down with a car that
    is crawling."""
    return max(s['min_speed_m_s'], min(speed_agreed, entry_speed) - s['floor_margin_m_s'])


def on_track(shadow, speed, s=SETTINGS, slack_m=0.):
    """Whether the gap behind the ghost is already as wide as the helper's following rule wants (less `slack_m`):
    the asker's side can use this as "the gap is open"."""
    return shadow is not None and shadow['gap_m'] + slack_m >= desired_gap(speed, shadow['speed'], s)


def lost_time_s(speeds, reference_speed, dt=.1):
    """Seconds a car has lost over a stretch of decisions against holding `reference_speed`: the distance it fell
    back, over that speed. The measurement behind "what the call cost the helper"."""
    if reference_speed <= 0.:
        return 0.
    return sum(reference_speed - v for v in speeds) * dt / reference_speed
