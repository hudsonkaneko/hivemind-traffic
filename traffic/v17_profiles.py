"""Plan v17: speed profiles that cross a point (a stop line) at a chosen time, made of braking, holding and run-up
pieces, for the ceiling search's runway launch (experiments/v17_branch.py) and, if it is built, expert v15.

The profile is the latest-turn one: brake (at `brake`), hold a crawl if braking alone still arrives early, then run up
(at `accel`, the car's drive ceiling, about 2 m/s^2, not v3's 1.5 m/s^2 run-up) to the line, levelling out at `cap`.
Of the profiles that cross on time it crosses fastest. It is solved exactly for the way the car is driven: every
decision rolls the car forward on a point mass with compose's rate band (0.3 m/s^2 per 0.1 s decision, 3 m/s^3) and
SUMO's Euler update (v += a dt, then x += v dt):
- going now (run up from here) would cross no earlier than the chosen time: run up (the car is on time or late);
- else the request for this decision is the one after which going crosses exactly on time, found by bisection, or
  full braking (holding the crawl once down to it) when even that is early.
So the turn is never planned ahead and missed: the ramps are inside the rollout. `simulate` drives it closed loop for
the unit tests (tests/test_v17_profiles.py): crossing time within 0.1 s of the chosen one, line speed within 0.2 m/s of
the best brake-hold-run-up drive under the same limits (found by brute force), jerk within 3 m/s^3 and the
acceleration within the ceiling.
"""
from __future__ import annotations

DT = .1
RATE_M_S2 = .3                 # compose's rate band per 0.1 s decision (traffic/v15_rule_expert SETTINGS rate_m_s2)
BRAKE_M_S2 = 2.                # v13's approach braking (v3's crawl_brake_m_s2)
CRAWL_M_S = .5                 # v3's crawl_m_s
HORIZON_S = 40.
_BISECTIONS = 30


def _band(wanted, measured, accel):
    return min(max(measured - RATE_M_S2, min(measured + RATE_M_S2, wanted)), accel)


def _run_up_request(speed, measured, cap, accel, brake):
    """Run up at `accel`, easing off early enough (the rate band's ramp down) to level out at `cap`."""
    if speed + max(0., measured) ** 2 / (2. * RATE_M_S2 / DT) < cap - 1e-6:
        return accel
    return max(-brake, min(accel, 2. * (cap - speed)))


def _step(speed, measured, wanted, accel):
    a = _band(wanted, measured, accel)
    v = max(0., speed + a * DT)                 # a car that would reverse stops (SUMO's speed floor)
    return v, a, v * DT


def go(speed, measured, stop, cap, accel, brake=BRAKE_M_S2):
    """(seconds to the line, speed there) running up from now, or (inf, speed) if it doesn't get there."""
    x, t, v, a = 0., 0., speed, measured
    while t < HORIZON_S:
        v_before, x_before = v, x
        v, a, dx = _step(v, a, _run_up_request(v, a, cap, accel, brake), accel)
        x += dx
        t += DT
        if x >= stop:
            f = (stop - x_before) / max(x - x_before, 1e-9)
            return t - DT + f * DT, v_before + f * (v - v_before)
    return float('inf'), v


def slow_down(speed, measured, accel, brake=BRAKE_M_S2, floor=CRAWL_M_S):
    """(request, piece) to lose time: brake at `brake` until the rate band's ramp back to zero would end at the crawl
    speed `floor`, then hold the crawl ('crawl'). A car already slower than the crawl holds its speed."""
    ease = min(0., measured) ** 2 / (2. * RATE_M_S2 / DT)          # speed lost while the braking ramps back to 0
    if speed - ease > floor + 1e-9:
        return -brake, 'brake'
    return max(-brake, min(accel, 2. * (min(floor, speed) - speed))), 'crawl'


def request(speed, measured, stop, arrival, cap, accel, brake=BRAKE_M_S2, floor=CRAWL_M_S):
    """(acceleration to request now, piece, predicted (seconds to the line, speed there)) for crossing `stop` m ahead
    `arrival` s from now. piece: 'run_up' (on time), 'late' (going now is already late), 'turn' (the request after
    which going crosses on time), 'brake' or 'crawl' (still early)."""
    now = go(speed, measured, stop, cap, accel, brake)
    if now[0] >= arrival - 1e-9:
        return _run_up_request(speed, measured, cap, accel, brake), ('run_up' if now[0] <= arrival + DT else 'late'), now

    def after(wanted):
        v, a, dx = _step(speed, measured, wanted, accel)
        if dx >= stop:
            return DT * stop / max(dx, 1e-9), v
        t, u = go(v, a, stop - dx, cap, accel, brake)
        return DT + t, u
    slowest, piece = slow_down(speed, measured, accel, brake, floor)
    if after(slowest)[0] <= arrival:
        return slowest, piece, after(slowest)
    lo, hi = slowest, _run_up_request(speed, measured, cap, accel, brake)
    for _ in range(_BISECTIONS):                   # crossing time falls as the request rises
        mid = .5 * (lo + hi)
        lo, hi = (mid, hi) if after(mid)[0] > arrival else (lo, mid)
    return hi, 'turn', after(hi)


def simulate(speed, stop, arrival, cap, accel, brake=BRAKE_M_S2, measured=0., horizon_s=HORIZON_S):
    """Drive the profile closed loop on the point mass. Returns dict(crossed_s, speed_m_s, predicted_s,
    predicted_u, max_jerk_m_s3, max_accel_m_s2, min_accel_m_s2), the prediction being the first decision's."""
    x, t, a, v = 0., 0., measured, speed
    jerks, accels, first = [], [], None
    while t < horizon_s:
        wanted, piece, predicted = request(v, a, stop - x, arrival - t, cap, accel, brake)
        if first is None:
            first = predicted
        v_before, x_before, a_before = v, x, a
        v, a, dx = _step(v, a, wanted, accel)
        jerks.append(abs(a - a_before) / DT)
        accels.append(a)
        x += dx
        t += DT
        if x >= stop:
            f = (stop - x_before) / max(x - x_before, 1e-9)
            return dict(crossed_s=t - DT + f * DT, speed_m_s=v_before + f * (v - v_before), predicted_s=first[0],
                        predicted_u=first[1], max_jerk_m_s3=max(jerks), max_accel_m_s2=max(accels),
                        min_accel_m_s2=min(accels))
    return dict(crossed_s=None, speed_m_s=v, predicted_s=first[0], predicted_u=first[1], max_jerk_m_s3=max(jerks),
                max_accel_m_s2=max(accels), min_accel_m_s2=min(accels))
