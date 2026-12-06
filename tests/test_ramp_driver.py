import math
import pytest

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



def _network(tmp_path, ramp, main):
    """A minimal net.xml with the two paths conflict_from_geometry reads (ramp and main road into sb2_0)."""
    shape = lambda pts: ' '.join(f'{x},{y}' for x, y in pts)
    text = f'''<net>
  <edge id="mlk_on"><lane id="mlk_on_0" shape="{shape(ramp[:2])}"/></edge>
  <edge id="sb1"><lane id="sb1_0" shape="{shape(main[:2])}"/></edge>
  <edge id=":n1_0" function="internal"><lane id=":n1_0_0" shape="{shape(ramp[1:])}"/></edge>
  <edge id=":n1_1" function="internal"><lane id=":n1_1_0" shape="{shape(main[1:])}"/></edge>
  <connection from="mlk_on" to="sb2" fromLane="0" toLane="0" via=":n1_0_0"/>
  <connection from="sb1" to="sb2" fromLane="0" toLane="0" via=":n1_1_0"/>
</net>'''
    path = tmp_path / 'network.net.xml'
    path.write_text(text)
    return path


def test_conflict_point_where_ramp_and_right_lane_are_apart(tmp_path):
    from traffic.ramp_driver import CONFLICT_SPACING_M, conflict_from_geometry
    # main road along y = 0; the ramp converges from y = -4 at x = 60 to the main road's end at x = 100 (slope 0.1)
    path = _network(tmp_path, [(-40., -4.), (60., -4.), (100., 0.)], [(-40., 0.), (60., 0.), (100., 0.)])
    d = conflict_from_geometry(path)
    # spacing along the converging part is 0.1 x (100 - x), the path length per metre of x is sqrt(1.01)
    expected = math.ceil(CONFLICT_SPACING_M / .1 * math.sqrt(1.01))
    assert d == expected


def test_conflict_point_on_the_la_corridors():
    import pytest
    from pathlib import Path
    from traffic.ramp_driver import conflict_from_geometry
    root = Path(__file__).resolve().parents[1]
    nets = {'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp': 34.,
            'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-nb-pasadena-onramp': 16.,
            'outputs/live-loop/la-corridors-live-01/la-10-wb-centre-onramp': 35.,
            'outputs/live-loop/la-corridors-live-01/la-10-eb-nw-loop-onramp': 17.}
    present = {k: v for k, v in nets.items() if (root / k / 'network.net.xml').exists()}
    if not present:
        pytest.skip('LA corridor networks are local outputs, not in Git')
    for folder, metres in present.items():
        assert conflict_from_geometry(root / folder / 'network.net.xml') == metres, folder


def test_conflict_point_defaults_to_the_networks_own(tmp_path):
    from traffic import ramp_driver as R
    assert R.RAMP['conflict_m'] is None
    assert R._conflict_for(None) == R.CONFLICT_FALLBACK_M
    assert R._conflict_for(tmp_path / 'missing.net.xml') == R.CONFLICT_FALLBACK_M
    path = _network(tmp_path, [(-40., -4.), (60., -4.), (100., 0.)], [(-40., 0.), (60., 0.), (100., 0.)])
    assert R._conflict_for(path) == R.conflict_from_geometry(path)


def test_a_car_driving_through_is_given_way_only_until_its_rear_has_cleared_the_point():
    import types
    driver = _bare()
    driver.ramp['conflict_m'] = 34.
    driver._distances = lambda env, agent: {'sb2_0': 40.}           # the main-road car: 6 m short of the conflict point
    env = types.SimpleNamespace(time=10.)
    state = dict(speed=2.)
    plan = dict(t=10., T=0., behind={'agent_2'}, slot=('agent_3', 'agent_2'), lane='sb2_0', length=4.8, speed=4.,
                through=True, vf=1.2)
    driver._ramp_plan = {'agent_1': dict(plan, distance=-1.)}       # its rear still before the point: give way
    assert driver._yield_term(env, 'agent_2', state) is not None
    driver._ramp_plan = {'agent_1': dict(plan, distance=-10.)}      # rear 5.2 m past at 4 m/s, more than rear_s ago
    assert driver._yield_term(env, 'agent_2', state) is None


def test_a_stopped_car_with_a_clear_road_asks_at_least_the_creep_value():
    import types
    driver = _bare()
    env = types.SimpleNamespace(states={'agent_1': dict(speed=0.01)})
    creep = driver.ramp['creep_m_s2']
    # the rate band around a noisy measured -0.96 m/s^2 gave -0.66; every term wants to go: it asks the creep value
    record = dict(terms=dict(free=1.5), ceiling=2.)
    assert driver._pull_away(env, 'agent_1', -0.66, record)[0] == creep
    # a term that holds it (a stopped leader, the junction hold) keeps the request
    for terms in (dict(free=1.5, idm=-0.4), dict(free=1.5, ramp_hold=0.1)):
        assert driver._pull_away(env, 'agent_1', -0.66, dict(terms=terms, ceiling=2.))[0] == -0.66
    # nor past the environment's ceiling, nor for a moving car
    assert driver._pull_away(env, 'agent_1', -0.66, dict(record, ceiling=0.2))[0] == -0.66
    env.states['agent_1']['speed'] = 1.
    assert driver._pull_away(env, 'agent_1', -0.66, record)[0] == -0.66


def test_the_no_slot_hold_beats_v3s_pull_away_floor_while_a_main_car_is_close():
    driver = _bare()
    driver._why = {'agent_15': dict(hold=True, to_conflict_m=1.29, next_s=2.4)}
    # agent_15 in fz-nwloop-24-s1 at 240.9 s: held 1.3 m short of the point, v3's floor gave 0.6
    record = dict(terms=dict(free=1.8, idm=1.8, ramp_hold=-237.5), a=0.6, ceiling=2., pull_away=True)
    request, out = driver._held('agent_15', 0.6, record)
    assert request == -4.5 and out['held_from'] == 0.6
    # the next main-road car far off: v3's creep lets it in (holding always left cars standing 32 s)
    driver._why['agent_15']['next_s'] = 6.
    assert driver._held('agent_15', 0.6, record)[0] == 0.6
    # a hold with its slot still ahead (no stream recorded) always holds
    driver._why['agent_15'] = dict(hold=True, early=2.)
    assert driver._held('agent_15', 0.6, record)[0] == -4.5
    # the layer's side and plan terms, and v3's own terms, keep v3's floor (they deadlocked without it)
    for terms in (dict(free=1.8, side=-113.4), dict(free=1.8, ramp=0.01), dict(free=1.8, idm=-0.2)):
        assert driver._held('agent_15', 0.6, dict(record, terms=terms))[0] == 0.6
    assert driver._held('agent_15', 0.6, dict(record, pull_away=False))[0] == 0.6


def _smooth_after(driver, previous, request):
    class Env:
        time = 1.0
    driver._last_request = {'agent_0': (0.9, previous)}
    return driver._smooth(Env(), 'agent_0', request, dict(terms=dict(free=request, landing=5.)))[0]


def test_v09_smoothing_holds_braking_but_v10_lets_it_ease_off_and_slows_only_rises_above_zero():
    from traffic.ramp_driver import RAMP_V10, RAMP_V11
    v09, v10 = _bare(), _bare()
    v10.ramp = dict(RAMP, **RAMP_V10)
    # out of braking at -2.6 m/s^2 with only the free-road term left: v09 rises 0.05 a decision, v10 goes to 0 at once
    assert math.isclose(_smooth_after(v09, -2.6, 1.8), -2.55)
    assert math.isclose(_smooth_after(v10, -2.6, 1.8), 0.)
    assert math.isclose(_smooth_after(v10, -2.6, -1.0), -1.0)
    # above zero both slow the rise (the PhysX cruise fix)
    assert math.isclose(_smooth_after(v09, 0.4, 1.8), 0.45)
    assert math.isclose(_smooth_after(v10, 0.4, 1.8), 0.45)
    assert RAMP['smooth_below_zero'] and RAMP['dilemma_m_s2'] is None
    assert RAMP_V11['dilemma_at_point'] and RAMP_V11['dilemma_min_m_s'] == 8. and RAMP_V11['dilemma_m_s2'] == 4.5


def test_the_ramp_driver_ids_are_registered_with_the_pool():
    pytest.importorskip('gymnasium')
    from experiments import hivemind_pool as H
    for name in ('rule:hivemind-v09-ramp', 'rule:hivemind-v10-ramp', 'rule:hivemind-v11-ramp',
                 'rule:hivemind-v12-ramp', 'rule:hivemind-v13-ramp'):
        assert name in H.DRIVERS


def test_after_line_accelerates_to_the_cap_then_holds_it():
    from traffic.ramp_driver import after_line
    t, v = after_line(2., 12., 1.5, 20.)              # 12 m from 2 m/s at 1.5: v^2 = 4 + 36
    assert math.isclose(v, math.sqrt(40.)) and math.isclose(t, (math.sqrt(40.) - 2.) / 1.5)
    t, v = after_line(18., 100., 1.5, 20.)            # reaches 20 m/s after 25.3 m, then cruises
    run = (400. - 324.) / 3.
    assert v == 20. and math.isclose(t, 2. / 1.5 + (100. - run) / 20.)


def test_v12_plans_its_slowing_before_the_line_and_never_brakes_into_it():
    from traffic.ramp_driver import RAMP_V12, choose_line, profile, after_line
    s = dict(RAMP, **RAMP_V12)
    stream = [(6.0, 20., 5., 'main_1'), (9.0, 20., 5., 'main_2')]
    found = choose_line(80., 70., 15., 20., stream, 5., None, s)
    assert found is not None
    cost, T, a0, slot, v2, vc = found
    t2, arrive = after_line(vc, 10., s['after_m_s2'], 20.)
    assert math.isclose(arrive, v2) and T > t2
    _, a_end, _, _ = profile(70., 15., vc, T - t2)
    assert a_end >= -s['line_brake_m_s2'] - 1e-9


def test_v12_past_the_line_keeps_a_slot_only_its_full_acceleration_reaches():
    from traffic.ramp_driver import RAMP_V12, past_line
    s = dict(RAMP, **RAMP_V12)
    # 10 m to go at 5 m/s at 1.4 m/s^2: 1.63 s, inside the slot between m1 (gone by 1.5 s) and m2 (8 m/s, at 1.95 s)
    assert past_line(10., 5., 20., [(0., 10., 5., 'm1'), (3.6, 8., 5., 'm2')], 5., None, s)[3] == ('m1', 'm2')
    # a faster rear car closing on a 7.3 m/s arrival leaves no room
    assert past_line(10., 5., 20., [(0., 10., 5., 'm1'), (3.6, 20., 5., 'm2')], 5., None, s) is None
    assert past_line(10., 5., 20., [(3.0, 10., 5., 'm1')], 5., None, s) is None


def test_keeps_up_follows_the_rising_reference():
    from traffic.ramp_driver import keeps_up
    s = dict(RAMP, keep_margin_m_s=1.5)
    assert keeps_up(10., 1.5, 1.5, 6., 0., (10., 20., 1.5), s)        # accelerating with it
    assert not keeps_up(10., 0.4, 0.4, 6., 0., (10., 20., 1.5), s)    # 0.4 m/s^2 against 1.5: behind by 2.2 at 2 s
    assert keeps_up(10., 0.4, 0.4, 6., 5., (10., 18., 1.5), s) is False
    assert keeps_up(10., 0.4, 0.4, 6., 0., None, s)


def test_v12_does_not_smooth_a_pull_away_under_15_m_s():
    from traffic.ramp_driver import RAMP_V12

    class Env:
        time = 1.0
        states = {'agent_0': dict(speed=3.)}
    driver = _bare()
    driver.ramp = dict(RAMP, **RAMP_V12)
    driver._last_request = {'agent_0': (0.9, 0.2)}
    assert driver._smooth(Env(), 'agent_0', 1.5, dict(terms=dict(free=1.5, landing=5.)))[0] == 1.5
    Env.states['agent_0']['speed'] = 20.
    driver._last_request = {'agent_0': (0.9, 0.2)}
    assert math.isclose(driver._smooth(Env(), 'agent_0', 1.5, dict(terms=dict(free=1.5, landing=5.)))[0], 0.25)
    assert RAMP_V12['urgent_rate_m_s2'] < .5 and RAMP['line_plan'] is False and RAMP['keep_window_s'] == 0.
