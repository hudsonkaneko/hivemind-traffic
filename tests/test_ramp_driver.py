import math

from traffic.ramp_driver import RAMP, choose, profile, slots


def test_profile_reaches_the_point_at_the_time_and_speed():
    a0, a_end, v_min, v_max = profile(87.5, 15., 20., 5.)
    jerk = (a_end - a0) / 5.
    x = 15. * 5. + a0 * 25. / 2. + jerk * 125. / 6.
    assert math.isclose(x, 87.5, abs_tol=1e-9)
    assert math.isclose(15. + a0 * 5. + jerk * 25. / 2., 20., abs_tol=1e-9)
    assert v_min >= 15. - 1e-9 and v_max <= 20. + 1e-9


def test_steady_speed_needs_no_acceleration():
    a0, a_end, _, _ = profile(100., 20., 20., 5.)
    assert abs(a0) < 1e-9 and abs(a_end) < 1e-9


def test_slots_leave_the_time_gaps():
    stream = [(2., 20., 5., 'a'), (6., 20., 5., 'b')]
    out = slots(stream, 5.)
    assert [(o[0], o[1]) for o in out] == [(None, 'a'), ('a', 'b'), ('b', None)]
    lo, hi = out[1][2], out[1][3]
    assert math.isclose(lo, 2. + .25 + RAMP['front_s'])
    assert math.isclose(hi, 6. - RAMP['rear_s'] - .25)
    assert out[2][3] == math.inf


def test_choose_adjusts_speed_into_the_gap_instead_of_stopping():
    # 120 m from the merge point at 18 m/s; the stream at 22 m/s has a car due at P in 5 s and the next in 9 s.
    stream = [(5., 22., 5., 'a'), (9., 22., 5., 'b')]
    cost, T, a0, slot, _ = choose(120., 18., 22., stream, 5.)
    assert slot == ('a', 'b')
    assert 5. + .23 + RAMP['front_s'] - 1e-9 <= T <= 9. - RAMP['rear_s'] - .22 + 1e-9
    assert -RAMP['brake_m_s2'] <= a0 <= RAMP['accel_m_s2']


def test_choose_keeps_a_held_slot_unless_another_is_much_gentler():
    stream = [(5., 22., 5., 'a'), (9., 22., 5., 'b'), (13., 22., 5., 'c')]
    best = choose(120., 18., 22., stream, 5.)
    other = ('b', 'c') if best[3] != ('b', 'c') else ('a', 'b')
    kept = choose(120., 18., 22., stream, 5., kept=other)
    held = [c for c in [kept] if c[3] == other]
    assert kept[3] == best[3] or (held and kept[0] <= best[0] + RAMP['keep_margin'])


def test_no_slot_when_the_point_is_too_close():
    # 2 m from P at 20 m/s with a car arriving in 0.3 s: too late for any gap before it, and the open window behind
    # the last car is still reachable by slowing, so a slot exists only behind it
    stream = [(.3, 22., 5., 'a')]
    found = choose(2., 20., 22., stream, 5.)
    assert found is None or found[3] == ('a', None)


def test_a_car_of_ours_can_give_but_asking_it_costs():
    # the rear car can give 2 s: the window ahead of it opens, at a cost per second asked
    tight = [(3., 10., 5., 'a', 0.), (5., 10., 5., 'b', 0.)]
    giving = [(3., 10., 5., 'a', 0.), (5., 10., 5., 'b', 2.)]
    assert slots(giving, 5.)[1][3] > slots(tight, 5.)[1][3]
    assert slots(giving, 5.)[1][5] == slots(tight, 5.)[1][3]


def _bare():
    from traffic.ramp_driver import RampMerge
    driver = RampMerge.__new__(RampMerge)
    driver.ramp = dict(RAMP)
    return driver


def test_coasting_has_no_step_at_the_gentle_brake_limit():
    driver = _bare()
    def request(idm):
        record = dict(terms=dict(free=1., idm=idm), a=-0.4, ceiling=2., pull_away=False)
        return driver._coast(-0.19, record)[0]
    # v3 coasts at -0.19 up to IDM -0.6 and follows IDM below it; the blend meets IDM at -0.6
    assert request(-0.3) == -0.19
    assert math.isclose(request(-0.6), -0.6)
    values = [request(-0.4 - k * 0.001) for k in range(200)]
    assert all(abs(b - a) < 0.005 for a, b in zip(values, values[1:]))
    assert all(v <= -0.19 + 1e-12 for v in values)


def test_coasting_left_alone_when_another_rule_set_the_request():
    driver = _bare()
    record = dict(terms=dict(free=1., idm=-0.5), a=-0.4, ceiling=2., pull_away=False)
    assert driver._coast(-0.25, record) == (-0.25, record)


def test_a_ramp_plan_settles_who_goes_first():
    import types
    driver = _bare()
    driver._ramp_plan = {'agent_1': dict(t=10., behind={'agent_2'}, slot=('agent_3', 'agent_2'))}
    env = types.SimpleNamespace(time=10.1)
    assert driver._planned_order(env, 'agent_2', 'agent_1') == 'agent_1'
    assert driver._planned_order(env, 'agent_1', 'agent_3') == 'agent_3'
    assert driver._planned_order(env, 'agent_2', 'agent_4') is None
    env.time = 11.                   # a stale plan settles nothing
    assert driver._planned_order(env, 'agent_2', 'agent_1') is None


def test_no_crawling_arrival_ahead_of_a_car_of_ours():
    # 30 m from P at 3 m/s: the gap ahead of our car 'agent_2' is reachable only at a crawl, so the car goes behind it
    stream = [(1., 10., 5., 'sumo_1', 0.), (4., 3., 5., 'agent_2', 3.)]
    found = choose(30., 3., 26., stream, 5.)
    assert found is not None
    assert found[3] != ('sumo_1', 'agent_2') or found[4] >= RAMP['give_min_speed_m_s']


def test_a_crawling_queue_still_merges_in_turn():
    # the main road crawls at 1.5 m/s: arriving at a crawl ahead of our crawling car is allowed (the firm search), and
    # ahead of our car at 8 m/s it is not
    firm = dict(RAMP, **RAMP['firm'])
    crawl = [(1., 1.5, 5., 'sumo_1', 0.), (16., 1.5, 5., 'agent_2', 0.)]
    found = choose(10., 1.5, 26., crawl, 5., s=firm)
    assert found is not None and found[3] == ('sumo_1', 'agent_2')
    moving = [(1., 8., 5., 'sumo_1', 0.), (16., 8., 5., 'agent_2', 0.)]
    found = choose(10., 1.5, 26., moving, 5., s=firm)
    assert found is None or found[3] != ('sumo_1', 'agent_2') or found[4] >= RAMP['give_min_speed_m_s']

