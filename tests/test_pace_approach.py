"""The distance-based pace bound (RAMP `pace_approach_m_s2`): full speed while the slower car is far, a gentle
coast in as it nears; the old rule held the car at that car's speed at any distance within `pace_range_m`."""
import math
import types

from traffic import ramp_driver as R


def term(distance, other_speed, speed, **ramp):
    driver = R.RampMergeV20.__new__(R.RampMergeV20)
    driver.ramp = {**R.RAMP, **R.RAMP_V20, **ramp}
    driver._distances = lambda env, agent: {'ahead_lane': 0.}
    env = types.SimpleNamespace(time=10., states={
        'me': dict(lane_id='own', lane_position=0., speed=speed),
        'slow': dict(lane_id='ahead_lane', lane_position=distance, speed=other_speed, length=5.)})
    return driver._pace_term(env, 'me', env.states['me'])


def test_old_rule_holds_car_to_slow_car_far_ahead():
    # 400 m ahead at 20 m/s: the old rule eases a car at 26 m/s down now
    assert term(400., 20., 26.) < 0.


def test_approach_bound_leaves_car_at_speed_while_far():
    assert term(400., 20., 26., pace_floor_cap=False, pace_approach_m_s2=.5) > 0.


def test_approach_bound_eases_in_near():
    t = term(60., 20., 26., pace_floor_cap=False, pace_approach_m_s2=.5)
    assert -R.RAMP['pace_ease_m_s2'] - 1e-9 <= t < 0.


def test_approach_bound_is_the_coast_down_speed():
    d, v, a, gap = 300., 20., .5, 2.
    bound = math.sqrt(v * v + 2. * a * (d - 5. - gap * v))
    speed = bound + .5 + 0.     # at the bound plus the margin: no pull either way
    assert abs(term(d, v, speed, pace_floor_cap=False, pace_approach_m_s2=a)) < 1e-9
