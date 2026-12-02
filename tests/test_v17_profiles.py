"""Plan v17: the launch profiles (traffic/v17_profiles.py) driven closed loop on a point mass with compose's rate band.
Wherever the line can be reached on time they cross within 0.1 s of the chosen time, at a line speed within 0.2 m/s of
the best brake-hold-run-up drive under the same limits that doesn't cross early (found here by brute force over
open-loop drives), with jerk
within 3 m/s^3 and the acceleration within the ceiling and the braking limit. No SUMO."""
import itertools

import pytest

from traffic import v17_profiles as F

CASES = list(itertools.product((4., 8., 13.), (25., 45., 70.), (3., 5., 8., 12.), (12., 18.), (1.6, 2.),
                               (0., -1., 1.)))


def reachable(speed, stop, arrival, cap, accel, measured):
    """Not late (running up now crosses by `arrival`) and not early (slowing down all the way doesn't cross before)."""
    return F.go(speed, measured, stop, cap, accel)[0] <= arrival <= latest(speed, stop, accel, measured)


def latest(speed, stop, accel, measured):
    """When slowing down all the way (braking, then holding the crawl) crosses the line, or inf if it never does."""
    x, t, v, a = 0., 0., speed, measured
    while t < 60.:
        wanted, piece = F.slow_down(v, a, accel)
        v, a, dx = F._step(v, a, wanted, accel)
        x, t = x + dx, t + F.DT
        if piece == 'crawl' and abs(v - min(F.CRAWL_M_S, speed)) < 1e-6 and abs(a) < 1e-6:
            return float('inf')
        if x >= stop:
            return t
    return float('inf')


def best_open_loop(speed, stop, arrival, cap, accel, measured):
    """The fastest line speed of open-loop drives (slow down for k decisions, hold for m, then run up), on the same
    point mass, that cross no earlier than `arrival` (0.02 s of rounding) and at most 0.1 s after it: crossing
    earlier would meet the car ahead of the gap."""
    best = None
    for k in range(0, int(arrival / F.DT) + 1):
        for m in range(0, int(arrival / F.DT) + 1 - k, 2):
            x, t, v, a = 0., 0., speed, measured
            crossed = None
            while t < arrival + 1.:
                if t < (k - .5) * F.DT:
                    wanted, _ = F.slow_down(v, a, accel)
                elif t < (k + m - .5) * F.DT:
                    wanted = max(-F.BRAKE_M_S2, min(accel, 2. * (min(F.CRAWL_M_S, v) - v))) if v <= F.CRAWL_M_S \
                        else 0.
                else:
                    wanted = F._run_up_request(v, a, cap, accel, F.BRAKE_M_S2)
                v_before, x_before = v, x
                v, a, dx = F._step(v, a, wanted, accel)
                x, t = x + dx, t + F.DT
                if x >= stop:
                    f = (stop - x_before) / max(x - x_before, 1e-9)
                    crossed = (t - F.DT + f * F.DT, v_before + f * (v - v_before))
                    break
            if crossed and -.02 <= crossed[0] - arrival <= .1 and (best is None or crossed[1] > best):
                best = min(crossed[1], cap)                     # the cap is a limit, not a speed to beat
            if crossed and crossed[0] > arrival + .1:
                break
    return best


@pytest.mark.parametrize('speed,stop,arrival,cap,accel,measured', CASES)
def test_profiles_cross_on_time_in_limits(speed, stop, arrival, cap, accel, measured):
    result = F.simulate(speed, stop, arrival, cap, accel, measured=measured)
    assert result['crossed_s'] is not None
    assert result['max_jerk_m_s3'] <= F.RATE_M_S2 / F.DT + 1e-6
    assert result['max_accel_m_s2'] <= accel + 1e-9
    assert result['min_accel_m_s2'] >= min(measured, -F.BRAKE_M_S2) - 1e-9
    if F.go(speed, measured, stop, cap, accel)[0] > arrival:
        assert result['crossed_s'] > arrival - 1e-6           # late: it runs up and crosses as soon as it can
        return
    if latest(speed, stop, accel, measured) < arrival:
        assert result['crossed_s'] >= latest(speed, stop, accel, measured) - .1   # early: it slows as much as it can
        return
    assert abs(result['crossed_s'] - arrival) <= .1, result
    best = best_open_loop(speed, stop, arrival, cap, accel, measured)
    if best is not None:
        assert result['speed_m_s'] >= best - .2, (result, best)


def test_most_cases_are_on_time():
    on_time = sum(reachable(v, s, a, c, acc, m) for v, s, a, c, acc, m in CASES)
    assert on_time >= len(CASES) // 2, on_time
