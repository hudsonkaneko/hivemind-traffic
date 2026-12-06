import math

import pytest

from traffic import hivemind_ghost as G
from traffic.envgap_driver import SETTINGS, after_line, crossing, front_clear, ramp_motion, yielder_brake


def test_ramp_motion_climbs_at_most_the_ramp_rate_then_holds_the_plan():
    motion = ramp_motion(4., 16., 3.)
    speeds = [v for _, _, v in motion]
    rises = [b - a for a, b in zip(speeds, speeds[1:])]
    assert max(rises) <= SETTINGS['ramp_m_s2'] * SETTINGS['step_s'] + 1e-9
    assert math.isclose(speeds[-1], 16.)
    assert all(b >= a - 1e-12 for a, b in zip([x for _, x, _ in motion], [x for _, x, _ in motion][1:]))


def test_ramp_motion_slows_to_a_lower_plan_without_reversing():
    motion = ramp_motion(10., 4., 3.)
    assert min(v for _, _, v in motion) >= 4. - 1e-9
    assert math.isclose(motion[-1][2], 4.)


def test_crossing_finds_the_first_step_past_the_line():
    motion = ramp_motion(10., 10., 3.)                 # steady 10 m/s: 25 m in 2.5 s
    i = crossing(motion, 25.)
    assert math.isclose(motion[i][0], 2.5, abs_tol=1e-9)
    assert crossing(ramp_motion(0., 0., 3.), 1.) is None


def test_yielder_brake_is_zero_when_the_car_is_far_back_and_grows_as_it_closes():
    motion = ramp_motion(10., 15., 3.)
    start = crossing(motion, 20.)
    window = int(round(SETTINGS['window_s'] / SETTINGS['step_s']))
    far = yielder_brake(motion, start, window, 40., 5., 400., 20., 2.5)
    mid = yielder_brake(motion, start, window, 40., 5., 120., 20., 2.5)
    near = yielder_brake(motion, start, window, 40., 5., 100., 20., 2.5)
    assert far == 0.
    assert 0. < mid < near <= 2.5
    assert yielder_brake(motion, start, window, 40., 5., 60., 25., 2.5) is None    # nearly level: no room


def test_a_yielder_braking_as_checked_keeps_the_gap():
    motion = ramp_motion(8., 15., 3.)
    start = crossing(motion, 25.)
    window = int(round(SETTINGS['window_s'] / SETTINGS['step_s']))
    shared, length, to_point, speed = 45., 5., 160., 20.
    b = yielder_brake(motion, start, window, shared, length, to_point, speed, 2.5)
    assert b is not None
    x, v = 0., speed
    for i, (t, xr, vr) in enumerate(motion[:start + window + 1]):
        if i >= start:
            assert (to_point - x) - (shared - xr) - length >= G.guard_gap(v, vr) + SETTINGS['margin_m'] - 1e-9
        nv = max(SETTINGS['floor_m_s'], v - b * SETTINGS['step_s'])
        x += .5 * (v + nv) * SETTINGS['step_s']
        v = nv


def test_front_clear_refuses_a_slow_car_close_ahead_after_the_line():
    motion = ramp_motion(10., 15., 3.)
    start = crossing(motion, 20.)
    path = after_line(motion, start, 20.)
    assert front_clear(path, [(300., 20.)])
    assert not front_clear(path, [(40., 10.)])          # the band climbs, the car ahead does not


def test_after_line_climbs_at_the_band_rate_to_the_road_target():
    motion = ramp_motion(10., 12., 3.)
    start = crossing(motion, 30.)
    path = after_line(motion, start, 14.)
    speeds = [v for _, _, v in path]
    assert max(b - a for a, b in zip(speeds, speeds[1:])) <= SETTINGS['after_m_s2'] * SETTINGS['step_s'] + 1e-9
    assert math.isclose(speeds[-1], 14.)


def test_the_envgap_driver_is_registered_with_the_pool():
    pytest.importorskip('gymnasium')
    from experiments import hivemind_pool as H
    assert H.ENVGAP == 'rule:expert-v12-envgap' and H.ENVGAP in H.DRIVERS


def test_unknown_settings_are_refused():
    from traffic.envgap_driver import RuleExpert
    with pytest.raises(ValueError):
        RuleExpert(lambda: None, settings=dict(no_such_setting=1.))
