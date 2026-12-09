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
    driver._yield_at = {}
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
                 'rule:hivemind-v12-ramp', 'rule:hivemind-v13-ramp', 'rule:hivemind-v14-ramp',
                 'rule:hivemind-v15-ramp', 'rule:hivemind-v16-ramp', 'rule:hivemind-v17-ramp',
                 'rule:hivemind-v18-ramp', 'rule:hivemind-v19-ramp', 'rule:hivemind-v20-ramp'):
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


# v14-ramp: planning for SUMO's zipper rule ------------------------------------------------------------------------
def test_the_zipper_planning_is_off_for_the_drivers_before_v14():
    from traffic.ramp_driver import RAMP_V12, RAMP_V14, _front_cap
    for key in ('zip_rear_s', 'zip_front_s', 'zip_keep_m', 'zip_brake_weight', 'run_up_m_s2', 'over_front_m_s'):
        assert RAMP[key] is None and key not in RAMP_V12 and RAMP_V14[key] is not None
    assert {k: v for k, v in RAMP_V14.items() if k in RAMP_V12 and k != 'give_max_s'} == \
        {k: v for k, v in RAMP_V12.items() if k != 'give_max_s'}
    assert RAMP_V14['give_max_s'] == 2. and dict(RAMP, **RAMP_V12)['give_max_s'] == 3.
    assert _front_cap(20., 12., RAMP) == 20.                         # v09 to v13: at any speed up to the target


def test_travelled_run_and_speed_on_follow_their_profiles():
    from traffic.ramp_driver import run, speed_on, travelled
    # 10 m/s, acceleration 1 falling to 0 over 4 s: 12 m/s and 45.3 m at 4 s, then steady
    assert math.isclose(speed_on(10., 1., 0., 4., 4.), 12.) and math.isclose(speed_on(10., 1., 0., 4., 9.), 12.)
    assert math.isclose(travelled(10., 1., 0., 4., 4.), 40. + 8. - 16. / 6.)
    assert math.isclose(travelled(10., 1., 0., 4., 6.), 40. + 8. - 16. / 6. + 24.)
    assert travelled(10., 1., 0., 0., 2.) == 20. and speed_on(10., 1., 0., 0., 2.) == 10.
    a0, a_end, _, _ = profile(87.5, 15., 20., 5.)
    assert math.isclose(travelled(15., a0, a_end, 5., 5.), 87.5) and math.isclose(speed_on(15., a0, a_end, 5., 5.), 20.)
    # 10 m/s at 2 m/s^2 up to 14: 11 m in the first second, at the cap after 2 s
    assert math.isclose(run(10., 2., 14., 1.), 11.) and math.isclose(run(10., 2., 14., 3.), 24. + 14.)
    assert run(14., 2., 14., 2.) == 28. and run(10., 0., 14., 2.) == 20.


def test_in_order_keeps_the_place_sumo_gives_at_a_zipper():
    from traffic.ramp_driver import RAMP_V14, in_order
    s = dict(RAMP, **RAMP_V14)
    remaining = lambda t: 80. - 15. * t                      # this car: 80 m from the conflict point at 15 m/s
    assert in_order(remaining, 'f', 'r', None, s) and in_order(remaining, 'f', 'r', {}, s)
    # the front car comes within the zone at 1 s (this car then 65 m away): it must be 3 m or more nearer
    assert in_order(remaining, 'f', 'r', {'f': (1., 60., 20.)}, s)
    assert not in_order(remaining, 'f', 'r', {'f': (1., 63., 20.)}, s)
    # the rear car must be 3 m or more further, and with the arrival speed given, the room to slow to it as well
    assert in_order(remaining, 'f', 'r', {'r': (1., 70., 20.)}, s)
    assert not in_order(remaining, 'f', 'r', {'r': (1., 66., 20.)}, s)
    assert not in_order(remaining, 'f', 'r', {'r': (1., 70., 20.)}, s, speed=15.)        # 25 / 3 = 8.3 m more
    assert in_order(remaining, 'f', 'r', {'r': (1., 77., 20.)}, s, speed=15.)
    # a rear car already within the zone and 0.6 m behind: too close to take the place, close enough to keep it
    near = {'r': (0., 80.6, 20.)}
    assert not in_order(remaining, 'f', 'r', near, s) and in_order(remaining, 'f', 'r', near, s, kept=True)
    assert not in_order(remaining, 'f', 'r', {'r': (0., 80.4, 20.)}, s, kept=True)
    assert not in_order(remaining, 'f', 'r', near, dict(s, zip_keep_m=None), kept=True)


def test_a_plan_arrives_little_faster_than_the_car_ahead_of_its_slot():
    from traffic.ramp_driver import RAMP_V14, _front_cap
    s = dict(RAMP, **RAMP_V14)
    assert _front_cap(20., 12., s) == 14. and _front_cap(20., 19., s) == 20. and _front_cap(20., None, s) == 20.
    assert slots([(2., 12., 5., 'a'), (6., 20., 5., 'b')], 5., s)[1][6] == 12.
    # 150 m out at 12 m/s behind a 12 m/s car, the road behind it open: the line plan arrives at 14 m/s, not 17
    from traffic.ramp_driver import choose_line
    found = choose_line(150., 100., 12., 20., [(3., 12., 5., 'a')], 5., None, s)
    assert found[3] == ('a', None) and found[4] == pytest.approx(14.)
    assert choose_line(150., 100., 12., 20., [(3., 12., 5., 'a')], 5., None, dict(s, over_front_m_s=None))[4] > 17.


def test_rear_brake_is_what_an_idm_driver_would_brake_behind_the_plan():
    from traffic.ramp_driver import RAMP_V14, rear_brake
    s = dict(RAMP, **RAMP_V14)
    order = {'r': (0., 120., 20.)}
    # at its speed and 40 m ahead of it (27.5 m clear, more than the 24.5 m an IDM driver wants at 20 m/s): none
    assert rear_brake(lambda t: 80. - 20. * t, lambda t: 20., 'r', order, 5., s, 4.) == 0.
    # 5 m/s slower: it closes, and the braking asked grows as the plan runs on, up to the cap
    slow = rear_brake(lambda t: 80. - 15. * t, lambda t: 15., 'r', order, 5., s, 2.)
    slower = rear_brake(lambda t: 80. - 15. * t, lambda t: 15., 'r', order, 5., s, 4.)
    assert 0. < slow < slower <= s['zip_brake_cap_m_s2']
    assert rear_brake(lambda t: 80. - 15. * t, lambda t: 15., 'r', {'r': (0., 90., 20.)}, 5., s, 5.) == 6.
    # no car behind in the order, or the cost off: nothing
    assert rear_brake(lambda t: 80. - 15. * t, lambda t: 15., 'x', order, 5., s, 4.) == 0.
    assert rear_brake(lambda t: 80. - 15. * t, lambda t: 15., 'r', order, 5., RAMP, 4.) == 0.


def test_v14_runs_up_to_the_ramps_speed_ahead_of_a_faster_car_behind():
    from traffic.ramp_driver import RAMP_V14, choose_line
    s = dict(RAMP, **RAMP_V14)
    # 150 m from the merge point at 15 m/s, the line 100 m on; a 25 m/s car comes within the zone at 6 s, 100 m out
    stream, order = [(1., 25., 5., 'm1'), (10., 25., 5., 'm2')], {'m2': (6., 100., 25.)}
    plain = choose_line(150., 100., 15., 20.1, stream, 5., None, dict(s, run_up_m_s2=None), order=order)
    found = choose_line(150., 100., 15., 20.1, stream, 5., None, s, order=order)
    assert plain[3] == found[3] == ('m1', 'm2') and found[5] == pytest.approx(20.1)
    assert found[2] in s['run_up_m_s2'] and found[0] < plain[0]       # the run-up asks less braking of m2
    # without the order (no zipper, or the car not yet in reach) the plans are the same
    assert choose_line(150., 100., 15., 20.1, stream, 5., None, s)[:2] == \
        choose_line(150., 100., 15., 20.1, stream, 5., None, dict(s, run_up_m_s2=None))[:2]


def test_a_ramp_entry_counts_as_a_zipper_only_where_the_live_scene_marked_it():
    from traffic.ramp_driver import RampMerge

    class Graph:
        yield_entries = {'ramp_0': dict(target='main_0', via=':n_0', zipper=True), 'other_0': dict(target='side_0')}

    class Env:
        graph = Graph()

    assert RampMerge._zipper(Env(), 'main_0')['via'] == ':n_0'
    assert RampMerge._zipper(Env(), 'side_0') is None and RampMerge._zipper(Env(), 'elsewhere_0') is None
    assert RampMerge._zipper(object(), 'main_0') is None


# v15-ramp: the ramp's own order, and the chosen slot held ----------------------------------------------------------
def test_v15s_changes_are_off_for_the_drivers_before_it():
    from traffic.ramp_driver import RAMP_V14, RAMP_V15
    assert RAMP['ramp_order'] is False and RAMP['commit'] is False and RAMP['commit_final_s'] == 0.
    assert RAMP['yield_match'] is False and RAMP['yield_one'] is False and RAMP['make_room'] is False
    assert RAMP['yield_gap_s'] == 1.5 and RAMP['yield_gap_m'] == 2.5        # the environment's own following bound
    for key in ('ramp_order', 'commit', 'commit_final_s', 'yield_match', 'yield_one', 'yield_gap_s', 'make_room'):
        assert key not in RAMP_V14
    assert RAMP_V15['ramp_order'] and RAMP_V15['commit'] and RAMP_V15['yield_match'] and RAMP_V15['yield_one']
    assert not dict(RAMP, **RAMP_V15)['make_room']
    changed = {k for k in RAMP_V15 if RAMP_V15[k] != dict(RAMP, **RAMP_V14).get(k)}
    assert changed == {'ramp_order', 'commit', 'keep_margin', 'commit_final_s', 'yield_match', 'yield_one',
                       'yield_gap_s'}
    assert 'floor_s' not in RAMP                 # set per plan, never a setting


def test_the_kept_slot_carries_on_when_its_pair_changes():
    from traffic.ramp_driver import successor
    windows = slots([(2., 12., 5., 'a'), (6., 20., 5., 'b'), (9., 20., 5., 'c')], 5., RAMP)
    assert successor(None, windows) is None
    assert successor(('a', 'b'), windows) == ('a', 'b')                      # the same pair
    assert successor(('a', 'x'), windows) == ('a', 'b')                      # its rear car changed: the same front car
    assert successor(('x', 'c'), windows) == ('b', 'c')                      # its front car changed: the same rear car
    assert successor(('x', 'y'), windows) is None                            # both gone
    assert successor((None, None), windows) is None
    # a car came between the pair: the half that holds the planned arrival, or is nearest to it
    between = slots([(2., 12., 5., 'a'), (4., 20., 5., 'n'), (6., 20., 5., 'b')], 5., RAMP)
    assert successor(('a', 'b'), between, 3.2) == ('a', 'n')
    assert successor(('a', 'b'), between, 5.0) == ('n', 'b')
    # the open slot behind the last car, once another car follows it
    assert successor(('b', None), slots([(6., 20., 5., 'b'), (9., 20., 5., 'c')], 5., RAMP)) == ('b', 'c')


def test_no_slot_starts_before_the_car_ahead_on_the_ramp_arrives():
    stream = [(2., 12., 5., 'a'), (6., 20., 5., 'b')]
    plain = slots(stream, 5., RAMP)
    floored = slots(stream, 5., dict(RAMP, floor_s=4.))
    assert [w[2] for w in plain][:2] == [-math.inf, pytest.approx(2. + 5. / 12. + 1.)]
    assert [w[2] for w in floored] == [4., 4., plain[2][2]]
    # the first slot now ends before it starts: no plan can take it
    assert floored[0][3] < floored[0][2]
    assert choose(100., 15., 20., stream, 5., None, dict(RAMP, floor_s=4.))[1] >= 4.


def test_the_stream_leaves_out_the_car_behind_on_the_ramp_and_floors_on_the_car_ahead():
    import types
    lanes = dict(ramp_0=200., main_0=400., shared_0=300.)

    def distances(lane, position, route):
        return {'ramp_0': {'ramp_0': -position, 'shared_0': 200. - position},
                'main_0': {'main_0': -position, 'shared_0': 400. - position}}[lane]

    def car(lane, position, speed):
        return dict(lane_id=lane, lane_position=position, speed=speed, length=5., route=None)

    env = types.SimpleNamespace(time=10., graph=types.SimpleNamespace(distances=distances, lanes=lanes), states={
        'agent_1': car('ramp_0', 100., 15.), 'agent_2': car('ramp_0', 60., 15.),     # agent_2 behind agent_1
        'agent_3': car('ramp_0', 150., 10.), 'sumo_1': car('main_0', 330., 20.)})    # agent_3 ahead of it

    def stream(**settings):
        driver = _bare()
        driver.ramp.update(conflict_m=0., **settings)
        driver._dist_time, driver._ramp_plan = None, {}
        return driver, driver._stream(env, 'agent_1', 'shared_0')

    driver, found = stream()
    assert [item[3] for item in found] == ['sumo_1', 'agent_3', 'agent_2']
    assert driver._ahead == [] and driver._earliest(driver.ramp, 20.) is None
    driver, found = stream(ramp_order=True)
    assert [item[3] for item in found] == ['sumo_1', 'agent_3']                    # the car behind follows; not a slot
    # agent_3, 50 m from the point at 10 m/s with no plan: the soonest it can be there, at full acceleration
    # (1.4 m/s^2 to 20 m/s), not the 5 s its speed now would take
    from traffic.ramp_driver import after_line
    soonest = after_line(10., 50., driver.ramp['after_m_s2'], 20.)[0]
    assert driver._ahead == [(50., 10., None)] and driver._earliest(driver.ramp, 20.) == pytest.approx(soonest)
    assert 3. < soonest < 5.
    # with a plan of its own, the car ahead arrives when its plan says
    driver = _bare()
    driver.ramp.update(conflict_m=0., ramp_order=True)
    driver._dist_time, driver._ramp_plan = None, {'agent_3': dict(t=10., T=7.5)}
    driver._stream(env, 'agent_1', 'shared_0')
    assert driver._earliest(driver.ramp, 20.) == pytest.approx(7.5)


def test_a_main_road_car_giving_way_to_one_ramp_car_is_not_asked_by_the_next():
    import types
    lanes = dict(ramp_0=200., main_0=400., shared_0=300.)

    def distances(lane, position, route):
        return {'ramp_0': {'ramp_0': -position, 'shared_0': 200. - position},
                'main_0': {'main_0': -position, 'shared_0': 400. - position}}[lane]

    def car(lane, position, speed):
        return dict(lane_id=lane, lane_position=position, speed=speed, length=5., route=None)

    env = types.SimpleNamespace(time=10., graph=types.SimpleNamespace(distances=distances, lanes=lanes), states={
        'agent_1': car('ramp_0', 100., 15.), 'agent_5': car('main_0', 330., 20.)})   # agent_5: 3.5 s from the point

    def stream(waits, **settings):
        driver = _bare()
        driver.ramp.update(conflict_m=0., **settings)
        driver._dist_time, driver._ramp_plan = None, {}
        driver._yield_at = dict(agent_5=waits)
        (t, _, _, vehicle, give), = driver._stream(env, 'agent_1', 'shared_0')
        assert vehicle == 'agent_5'
        return t, give

    free = stream((10., 16., 'agent_9'))                    # the setting off: its speed now, and it can be asked
    assert free[0] == pytest.approx(3.5) and free[1] > 0.
    # giving way to agent_9 until 16 s: it arrives then at the soonest, and gives no more time
    assert stream((10., 16., 'agent_9'), yield_one=True) == (pytest.approx(6.), 0.)
    assert stream((10., 12., 'agent_9'), yield_one=True) == (pytest.approx(3.5), 0.)
    # the ramp car it is giving way to still sees it as before, and so does anyone once the note is old
    assert stream((10., 16., 'agent_1'), yield_one=True) == pytest.approx(free)
    assert stream((9.5, 16., 'agent_9'), yield_one=True) == pytest.approx(free)


def test_v15_keeps_its_slot_near_the_arrival_whatever_another_would_cost():
    # 120 m out at 20 m/s, cars due at 4 s and 9 s: the slot between them is free of cost. The slot behind the
    # second car, once held, is given up for it at v14's margin and at v15's, but not at the margin the driver sets
    # within `commit_final_s` of the planned arrival
    from traffic.ramp_driver import RAMP_V15
    stream = [(4., 20., 5., 'a'), (9., 20., 5., 'b')]
    assert choose(120., 20., 20., stream, 5., None, RAMP)[3] == ('a', 'b')
    assert choose(120., 20., 20., stream, 5., ('b', None), RAMP)[3] == ('a', 'b')
    assert choose(120., 20., 20., stream, 5., ('b', None), dict(RAMP, keep_margin=RAMP_V15['keep_margin']))[3] == ('a', 'b')
    assert choose(120., 20., 20., stream, 5., ('b', None), dict(RAMP, keep_margin=math.inf))[3] == ('b', None)


def test_a_main_road_car_makes_room_only_where_the_environment_allows_the_change(monkeypatch):
    import types
    from traffic import highway_flow_context
    lanes = dict(main_0=400., shared_0=300., ramp_0=200.)

    def distances(lane, position, route):
        return {'main_0': {'main_0': -position, 'shared_0': 400. - position},
                'ramp_0': {'ramp_0': -position, 'shared_0': 200. - position}}[lane]

    def car(lane, position, speed):
        return dict(lane_id=lane, lane_position=position, speed=speed, length=5., route=None)

    neighbors = dict(left=dict(front=None, rear=None))
    env = types.SimpleNamespace(time=10., graph=types.SimpleNamespace(distances=distances, lanes=lanes),
                                states={'agent_1': car('main_0', 200., 20.), 'agent_2': car('ramp_0', 80., 15.)},
                                _context=lambda agent: dict(lane_exists=dict(left=True), neighbors=neighbors))
    reach = dict(reachable=True)
    monkeypatch.setattr(highway_flow_context, 'flow_context', lambda graph, state, states: dict(
        corridors=dict(left=dict(lane_id='main_1', route=reach))))

    def room(record=None, **settings):
        driver = _bare()
        driver.ramp.update(conflict_m=0., **settings)
        driver._dist_time = None
        # the ramp car's plan: at the point 9 s from now, ahead of agent_1 (200 m away at 20 m/s: 10 s)
        driver._ramp_plan = {'agent_2': dict(t=10., T=9., lane='shared_0', behind=('agent_1',))}
        return driver._make_room(env, 'agent_1', dict(mask=[0, 1, 1]) if record is None else record)

    assert room() is None                                                    # off for every driver so far
    found = room(make_room=True)
    assert found['for_car'] == 'agent_2' and found['to_conflict_m'] == 200. and found['after_s'] == 1.
    assert room(dict(mask=[0, 1, 0]), make_room=True) is None                # the environment's mask refuses it
    assert room(dict(mask=[0, 1, 1], lane=-1), make_room=True) is None       # already changing for its own reasons
    assert room(dict(mask=[0, 1, 1], mandatory=0), make_room=True) is None
    assert room(make_room=True, room_far_m=150.) is None                     # too early
    assert room(make_room=True, room_near_m=250.) is None                    # too late
    assert room(make_room=True, room_window_s=.5) is None                    # it arrives well after the ramp car
    reach['reachable'] = False
    assert room(make_room=True) is None                                      # the left lane does not go its way
    reach['reachable'] = True
    neighbors['left'] = dict(front=None, rear=dict(bumper_gap_m=3., relative_speed_m_s=8.))
    assert room(make_room=True) is None                                      # v05's safety test on the car behind


# giving way on the main road: back at the ramp car's speed at the merge point -----------------------------------
def _ease(distance, v, arrive, vt):
    """Drive `ease_in` to the point in 0.1 s steps: (time, speed there, lowest speed, hardest braking)."""
    from traffic.ramp_driver import ease_in
    t, low, hardest = 0., v, 0.
    while distance > 0. and t < 60.:
        a, _ = ease_in(distance, v, arrive - t, vt) if arrive - t > .1 else (None, None)
        if a is None:
            a = min(1.5, (max(v, vt) - v) / .1)              # nothing asked: back to its speed
        elif a is False:
            a = max(-3., 2. * (distance - v * (arrive - t)) / (arrive - t) ** 2)
        hardest = min(hardest, a)
        v = max(0., v + a * .1)
        distance -= v * .1
        t += .1
        low = min(low, v)
    return t, v, low, hardest


def test_a_car_giving_way_is_back_at_speed_when_it_reaches_the_point():
    from traffic.ramp_driver import ease_in
    # 200 m out at 20 m/s (10 s away), asked to be there 2 s later: one steady braking would cross at
    # 2 x 200 / 12 - 20 = 13.3 m/s, the slowest moment of its drive. Eased in, it dips and is back near 20 m/s
    t, v, low, hardest = _ease(200., 20., 12., 20.)
    assert 11.9 <= t <= 12.5 and v >= 18. and low >= 15. and hardest >= -1.5 - 1e-9
    # it needs nothing when it would be late enough anyway, and holds its speed until it has to brake
    assert ease_in(100., 20., 4.5, 20.) == (None, None)
    assert ease_in(300., 25., 14., 20.)[0] == 0.
    # slower than the car it gives way to, with time in hand: it holds, then gains speed
    t, v, low, hardest = _ease(120., 15., 7., 20.)
    assert t >= 6.9 and v >= 19. and hardest >= -1e-9
    # asked for more than it can ease into (60 m out, 2 s to lose): no profile, and the steady braking stands
    assert ease_in(60., 20., 5., 20.) == (False, None)
    # in between, it arrives slower rather than braking harder: 86 m out at 19.2 m/s, 2.3 s to lose
    t, v, low, hardest = _ease(86., 19.2, 6.8, 20.)
    assert t >= 6.7 and v > 2. * 86. / 6.8 - 19.2 + 2.


def test_the_yield_term_matches_the_ramp_car_only_when_asked_to():
    import types
    lanes = dict(main_0=400., shared_0=300., ramp_0=200.)

    def distances(lane, position, route):
        return {'main_0': {'main_0': -position, 'shared_0': 400. - position},
                'ramp_0': {'ramp_0': -position, 'shared_0': 200. - position}}[lane]

    state = dict(lane_id='main_0', lane_position=200., speed=20., length=5., route=None, allowed_speed=25.)
    env = types.SimpleNamespace(time=10., graph=types.SimpleNamespace(distances=distances, lanes=lanes),
                                states={'agent_1': state})

    def term(**settings):
        driver = _bare()
        driver.ramp.update(conflict_m=0., **settings)
        driver._dist_time = None
        # the ramp car's plan: at the point 10.5 s from now at 20 m/s, ahead of agent_1 (200 m away at 20 m/s)
        driver._ramp_plan = {'agent_2': dict(t=10., T=10.5, lane='shared_0', behind=('agent_1',), length=5.,
                                             speed=18., vf=20.)}
        return driver._yield_term(env, 'agent_1', state)

    # the steady rule: at the point 10.5 + 5 / 18 + 1 s from now
    arrive = 10.5 + 5. / 18. + 1.
    assert term() == pytest.approx(2. * (200. - 20. * arrive) / arrive ** 2)
    # matched: the environment's following gap behind the ramp car's rear at 20 m/s, 2.5 m + 1.5 s, so it is to be
    # there later still, and it brakes sooner and harder now to be back at speed there
    matched = term(yield_match=True)
    assert -1.5 - 1e-9 <= matched < term()
    # nothing asked of a car that is far enough behind anyway
    state['lane_position'] = 100.
    assert term(yield_match=True) is None and term() is not None and term() > 0.


# v16-ramp: who counts as giving way, an eased approach, the last seconds of a kept slot --------------------------------
def _marks(slot, position, **settings):
    """Whether `_yield_term` marks agent_1 (on the main road, `position` m along it at 20 m/s) as giving way to
    agent_2, a ramp car whose plan merges into `slot` with agent_1 somewhere behind it."""
    import types
    lanes = dict(main_0=400., shared_0=300., ramp_0=200.)

    def distances(lane, position, route):
        return {'main_0': {'main_0': -position, 'shared_0': 400. - position}}[lane]

    state = dict(lane_id='main_0', lane_position=position, speed=20., length=5., route=None, allowed_speed=25.)
    env = types.SimpleNamespace(time=10., graph=types.SimpleNamespace(distances=distances, lanes=lanes),
                                states={'agent_1': state})
    driver = _bare()
    driver.ramp.update(conflict_m=0., yield_match=True, yield_one=True, **settings)
    driver._dist_time = None
    driver._ramp_plan = {'agent_2': dict(t=10., T=10.5, lane='shared_0', behind=('agent_3', 'agent_1'), length=5.,
                                         speed=18., vf=20., slot=slot)}
    term = driver._yield_term(env, 'agent_1', state)
    return term, driver._yield_at.get('agent_1')


def test_only_the_slots_rear_car_and_cars_asked_to_slow_count_as_giving_way():
    assert RAMP['yield_rear_only'] is False
    # 300 m out at 20 m/s: 15 s away, well behind a ramp car due in 10.5 s, and not the rear car of its slot. v15
    # marks it all the same, and `_stream` then gives the next ramp car none of its 2 s
    term, mark = _marks(('agent_0', 'agent_3'), 100.)
    assert term is None and mark is not None and mark[2] == 'agent_2'
    term, mark = _marks(('agent_0', 'agent_3'), 100., yield_rear_only=True)
    assert term is None and mark is None
    # the slot's own rear car is marked even when it need not slow yet
    term, mark = _marks(('agent_0', 'agent_1'), 100., yield_rear_only=True)
    assert term is None and mark is not None and mark[2] == 'agent_2'
    # and a car further back while it is asked to slow
    term, mark = _marks(('agent_0', 'agent_3'), 200., yield_rear_only=True)
    assert term is not None and term < 0. and mark is not None


def test_v16_is_v15_with_the_narrower_mark_and_nothing_else():
    from traffic.ramp_driver import NAME_V16, RAMP_V15, RAMP_V16, RampMergeV16
    assert NAME_V16 == 'rule:hivemind-v16-ramp' and RampMergeV16.__init__.__kwdefaults__['name'] == NAME_V16
    assert {k for k in RAMP_V16 if RAMP_V16[k] != dict(RAMP, **RAMP_V15).get(k)} == {'yield_rear_only'}
    assert RAMP_V16['yield_rear_only'] is True
    # tried on the same seeds and not kept: both stay off, also in v16
    for key in ('ease_m_s2', 'commit_closing_m_s2'):
        assert RAMP[key] is None and key not in RAMP_V16


def test_ease_to_line_solves_the_steady_speed_for_an_arrival_time():
    from traffic.ramp_driver import after_line, ease_to_line
    # 106.1 m from the merge point at 15.64 m/s, the line 96.8 m on, to arrive in 7.4 s (driving on: under 7 s)
    u, t1, v = ease_to_line(106.1, 96.8, 15.64, 20.8, 1.4, 1.0, 7.4, 1.5)
    assert u == pytest.approx(14.15, abs=.02) and v == pytest.approx(15.04, abs=.02)
    slowing = (15.64 - u) / 1.0
    used = 15.64 * slowing - .5 * slowing ** 2
    assert t1 == pytest.approx(slowing + (96.8 - used) / u)
    t2, v2 = after_line(u, 106.1 - 96.8, 1.4, 20.8)
    assert t1 + t2 == pytest.approx(7.4, abs=1e-6) and v2 == pytest.approx(v)
    # sooner than driving on allows, or later than the slowest speed it can reach before the line: no profile
    assert ease_to_line(106.1, 96.8, 15.64, 20.8, 1.4, 1.0, 6.0, 1.5) is None
    assert ease_to_line(106.1, 30., 15.64, 20.8, 1.4, 1.0, 20., 1.5) is None


def test_the_eased_approach_is_tried_only_when_set():
    from traffic.ramp_driver import RAMP_V15, choose_line
    s = dict(RAMP, **RAMP_V15)
    # a main-road car at the point in 7 s: behind it, the constant-jerk profile brakes at 1.5 m/s^2 now
    stream = [(7.0, 26., 5., 'm1'), (30., 26., 5., 'm2')]
    plain = choose_line(106.1, 96.8, 15.64, 20.8, stream, 5., None, s)
    eased = choose_line(106.1, 96.8, 15.64, 20.8, stream, 5., None, dict(s, ease_m_s2=(1.0, 2.0)))
    assert plain[3] == eased[3] == ('m1', 'm2') and plain[1] == pytest.approx(eased[1])
    assert plain[2] < -1.5 and eased[2] == -1.0 and eased[0] < plain[0]          # the same slot, braking 1.0
    # ahead of that car when it comes later: the eased approach changes nothing
    stream[0] = (9.0, 26., 5., 'm1')
    assert choose_line(106.1, 96.8, 15.64, 20.8, stream, 5., None, s) ==         choose_line(106.1, 96.8, 15.64, 20.8, stream, 5., None, dict(s, ease_m_s2=(1.0, 2.0)))


def _follow(**changes):
    from traffic.ramp_driver import RAMP_V16
    return dict(RAMP, **dict(RAMP_V16, yield_follow=True, yield_early=True, **changes))


def test_follow_room_is_the_gap_the_following_bound_needs_while_the_car_ahead_speeds_up():
    from traffic.ramp_driver import follow_room
    s = _follow()
    # at the same speed: the bound's own gap, 2.5 m + 1.5 s, and the spare room
    assert follow_room(20.1, 20.1, s) == pytest.approx(2.5 + 1.5 * 20.1 + s['yield_room_m'])
    # 60 mph behind 45 mph: drive it. The car ahead gains 1.0 m/s^2, this car holds its speed, and the bound's
    # headroom 0.5 (gap - 2.5 - 1.5 v) - (v - vL) never goes under zero, and comes within the spare room of it
    v, pace, lead = 26.8, 20.1, s['yield_lead_m_s2']
    gap, ahead, least = follow_room(v, pace, s), pace, math.inf
    for _ in range(100):
        least = min(least, .5 * (gap - 2.5 - 1.5 * v) - (v - ahead))
        gap += (ahead - v) * .1 + .5 * lead * .01 if ahead < v else 0.
        ahead = min(v, ahead + lead * .1)
    assert 0. <= least <= .5 * s['yield_room_m'] + .05
    assert follow_room(v, pace, s) == pytest.approx(69.1, abs=.1)        # 2.6 s at 60 mph
    # the car ahead is not expected to speed up: 2 s of the whole speed difference
    assert follow_room(v, pace, dict(s, yield_lead_m_s2=0.)) == pytest.approx(2.5 + 1.5 * v + 2. * (v - pace) + 2.)


def test_a_car_with_time_in_hand_slows_now_at_the_least_braking():
    from traffic.ramp_driver import RAMP_V16, ease_in
    old, new = dict(RAMP, **RAMP_V16), _follow()
    # 288 m out at 60 mph, to be at 45 mph no sooner than 11.5 s from now (seed 73, agent_4, 139.0 s)
    assert ease_in(288., 26.8, 11.47, 20.1, old) == (0., 20.1)           # v16: it brakes later
    a, low = ease_in(288., 26.8, 11.47, 20.1, new)
    assert low == 20.1 and a == pytest.approx(-(26.8 ** 2 - 20.1 ** 2) / (2. * 288.))     # steadily, all the way
    assert 2. * 288. / (26.8 + 20.1) > 11.47                             # which is late enough
    # with less road it slows to 45 mph and holds it: there at 11.47 s exactly
    a, low = ease_in(250., 26.8, 11.47, 20.1, new)
    slowing = (26.8 - 20.1) / -a
    assert low == 20.1 and slowing < 11.47
    assert (26.8 ** 2 - 20.1 ** 2) / (2. * -a) + 20.1 * (11.47 - slowing) == pytest.approx(250.)
    # v16 let a faster car that arrives late enough drive on at its speed; now it is to be at the speed asked
    assert ease_in(350., 26.8, 11.47, 20.1, old) == (None, None)
    a, low = ease_in(350., 26.8, 11.47, 20.1, new)
    assert low == 20.1 and -0.5 < a < 0.
    # and a car no faster than asked is treated as before
    assert ease_in(350., 20.3, 11.47, 20.1, new) == ease_in(350., 20.3, 11.47, 20.1, old) == (None, None)


def test_a_car_of_ours_takes_its_place_behind_a_ramp_car_at_the_speed_that_costs_it_least():
    from traffic.ramp_driver import ease_in, follow_room, yield_aim
    s = _follow()
    # the ramp car's rear passes the point in 10.25 s at 45 mph; our car is 288 m out at 60 mph
    a, when, vt = yield_aim(288., 26.8, 10.25, 20.1, 26.5, s)
    assert a < 0. and 20.1 < vt < 26.5                                   # it slows now and arrives faster than 45 mph
    assert when == pytest.approx(10.25 + follow_room(vt, 20.1, s) / vt)  # the bound's room behind the ramp car
    _, low = ease_in(288., 26.8, when, vt, s)
    assert low > 22.4                                                    # it never goes under 50 mph (v16: 42 mph)
    # far enough back already: nothing asked
    assert yield_aim(350., 26.8, 10.25, 20.1, 26.5, s)[0] is None
    # no faster than the ramp car: v15's rule, `yield_gap_s` behind it at its speed
    a, when, vt = yield_aim(150., 19., 6., 20.1, 26.5, s)
    assert vt == 20.1 and when == pytest.approx(6. + (2.5 + s['yield_gap_s'] * 20.1) / 20.1)
    assert a == ease_in(150., 19., when, 20.1, s)[0]
    # the ramp car will not speed up (its slot's front car is close): the cap keeps our car to that speed
    assert yield_aim(288., 26.8, 10.25, 20.1, 22.1, s)[2] <= 22.1


def test_the_acc_model_eases_the_following_term_behind_a_car_that_is_speeding_up():
    from traffic import v15_rule_expert as v3
    from traffic.ramp_driver import acc_term
    s = _follow(follow_cah='ours')
    idm = v3.idm_interaction(26.8, 20.1, 62.)
    assert idm == pytest.approx(-2.84, abs=.01)                          # 62 m behind a car 15 mph slower
    # that car gains 1.4 m/s^2: the heuristic's braking is none (1.4 - 6.7^2 / (2 x 62) = +1.04), the term -0.9
    cah = 1.4 - 6.7 ** 2 / (2. * 62.)
    assert acc_term(idm, 26.8, 20.1, 1.4, 62., s) == pytest.approx(
        .01 * idm + .99 * (cah + 2. * math.tanh((idm - cah) / 2.)))
    assert acc_term(idm, 26.8, 20.1, 1.4, 62., s) == pytest.approx(-0.90, abs=.02)
    # at a steady speed it eases less, and never above the heuristic itself
    steady = acc_term(idm, 26.8, 20.1, 0., 62., s)
    assert idm < steady < -(6.7 ** 2) / (2. * 62.)
    # the car ahead brakes: the heuristic is the harder of the two, IDM's own term stands
    assert acc_term(-.5, 26.8, 26.8, -3., 30., s) == -.5
    # where IDM is the milder it stands; a stopped car ahead divides by nothing
    assert acc_term(1.5, 20., 25., 1., 80., s) == 1.5
    assert math.isfinite(acc_term(-9., 10., 0., 0., 20., s))


def test_only_the_idm_term_is_eased_and_only_where_it_set_the_request():
    import types
    from traffic import v15_rule_expert as v3
    from traffic.ramp_driver import RampMerge, acc_term
    driver = _bare()
    env = types.SimpleNamespace(states={'agent_1': dict(speed=26.8),
                                        'agent_2': dict(speed=20.1, acceleration=1.4),
                                        'sumo_1': dict(speed=20.1, acceleration=1.4)})
    idm = round(v3.idm_interaction(26.8, 20.1, 62.), 4)
    eased = acc_term(idm, 26.8, 20.1, 1.4, 62., dict(driver.ramp, follow_cah='ours'))
    def decided(leader, terms=None, request=-1.3, a=-1.0):
        record = dict(terms=dict(dict(free=.01, idm=idm, bound=.4), **(terms or {})), a=a, ceiling=2.,
                      pull_away=False, leaders=[('own', leader, 62.)])
        return driver._relaxed(env, 'agent_1', request, record)
    assert decided('agent_2')[0] == -1.3                                 # off: v16 as it was
    driver.ramp['follow_cah'] = 'ours'
    request, record = decided('agent_2')
    assert request == pytest.approx(eased, abs=1e-3) and record['terms']['idm'] == pytest.approx(eased, abs=1e-3)
    assert record['idm_plain'] == idm and record['relaxed_from'] == -1.3 and record['terms']['bound'] == .4
    # the bound still holds: with its term at -2 the request stays under it (the rate band from -1.0: -1.3)
    assert decided('agent_2', dict(bound=-2.))[0] == -1.3
    # behind a SUMO car only with 'all'
    assert decided('sumo_1')[0] == -1.3
    driver.ramp['follow_cah'] = 'all'
    assert decided('sumo_1')[0] == pytest.approx(eased, abs=1e-3)
    # a request that something after compose set is left alone, and so is a record whose leaders do not give its term
    assert decided('agent_2', request=-4.5)[0] == -4.5
    env.states['agent_2']['speed'] = 26.
    assert decided('agent_2')[0] == -1.3
    assert RampMerge._relaxed is not None


def test_a_plan_counts_what_it_really_asks_of_a_car_of_ours_behind_its_slot():
    from traffic.ramp_driver import asked_of, follow_room
    s = _follow()
    # the rear car at 60 mph would pass the point 2 s after a 45 mph arrival at T = 8: `rear_s` (1 s) asks nothing
    unasked = 8. + 2. - s['rear_s']
    assert asked_of(8., unasked, .5, 'agent_3', 26.8, 20.1, s) == 0.
    assert asked_of(8., unasked, .5, 'sumo_9', 26.8, 20.1, dict(s, own_need=True)) == 0.
    # `own_need`: it needs 2.6 s behind to keep its speed, and has 2 s: 0.58 s asked
    need = follow_room(26.8, 20.1, s) / 26.8
    assert asked_of(8., unasked, .5, 'agent_3', 26.8, 20.1, dict(s, own_need=True)) == pytest.approx(need - 2.)


def test_a_car_of_ours_takes_its_place_from_the_ramp_cars_plan_and_not_from_the_projection(monkeypatch):
    import types
    from traffic import hivemind_driver as H
    lanes = dict(main_0=400., shared_0=300., ramp_0=200.)

    def distances(lane, position, route):
        return {'main_0': {'main_0': -position, 'shared_0': 400. - position},
                'ramp_0': {'ramp_0': -position, 'shared_0': 200. - position}}[lane]

    # 288 m before the point at 60 mph; the ramp car's plan: at the point in 10 s at 45 mph, ahead of agent_1
    state = dict(lane_id='main_0', lane_position=112., speed=26.8, length=5., route=None, allowed_speed=27.1)
    env = types.SimpleNamespace(time=10., graph=types.SimpleNamespace(distances=distances, lanes=lanes),
                                states={'agent_1': state})
    plan = dict(t=10., T=10., lane='shared_0', behind=('agent_1',), slot=(None, 'agent_1'), length=5., speed=20.1,
                vf=20.1, front=None)
    leaders = [(40., 20.1, 0., 'agent_2', 'shared_0', 90.), (30., 25., 0., 'sumo_1', 'shared_0', 50.)]
    monkeypatch.setattr(H.RuleExpert, 'projections', lambda self, env, agent: (list(leaders), []))

    def driver(**settings):
        d = _bare()
        d.ramp.update(conflict_m=0., yield_match=True, yield_one=True, **settings)
        d._dist_time, d._ramp_plan = None, {'agent_2': dict(plan)}
        d._alongside = lambda env, agent: None
        return d

    old, new = driver(), driver(yield_follow=True, yield_early=True)
    # v16: time in hand, nothing asked yet (0.0), and v3's projection of the ramp car stays among its leaders
    assert old._yield_calc(env, 'agent_1', state)[0] == 0. and old._yield_calc(env, 'agent_1', state)[2] == set()
    assert [leader[3] for leader in old.projections(env, 'agent_1')[0]] == ['agent_2', 'sumo_1']
    # now: it slows at once, gently, to arrive faster than the ramp car with the bound's room, and the projection of
    # that car is left out (the SUMO car's stays)
    term, latest, followed = new._yield_calc(env, 'agent_1', state)
    assert -1.5 <= term < 0. and followed == {'agent_2'} and latest[1] == 'agent_2'
    assert latest[0] > 10. + 5. / 20.1 + (2.5 + 1.5 * 20.1) / 20.1
    assert new._yield_at == {}                                           # working it out changes nothing
    assert [leader[3] for leader in new.projections(env, 'agent_1')[0]] == ['sumo_1']
    assert new._yield_term(env, 'agent_1', state) == term and new._yield_at['agent_1'][2] == 'agent_2'
    # the ramp car arrives 1 s behind its slot's front car, which does 47 mph: it will not speed up past that car,
    # so our car is to come down to its speed (at most `over_front_m_s` over the front car's)
    new._ramp_plan['agent_2']['front'] = (1., 21.)
    assert new._yield_calc(env, 'agent_1', state)[1][0] < latest[0]
    # a car with a ramp plan of its own keeps v15's rule for its leaders
    new._ramp_plan['agent_1'] = dict(plan, behind=('sumo_1',))
    assert [leader[3] for leader in new.projections(env, 'agent_1')[0]] == ['agent_2']


def test_a_line_plan_leaves_the_following_bounds_gap_behind_its_front_car():
    from traffic.ramp_driver import RAMP_V16, choose_line, front_wait
    old = dict(RAMP, **RAMP_V16)
    old = dict(old, front_s=old['zip_front_s'])                          # 0.8 s at a zipper
    new = dict(old, front_bound_m_s=1.)
    assert front_wait(23.2, 19.85, old) == 0.
    # 44 mph behind a car at 52 mph (seed 88, agent_4): the bound asks 2.5 + 1.5 v + 2 (v - vL) = 25.6 m, and with
    # 1 m/s to spare 27.6 m, which is 1.19 s behind that car; 0.8 s was 18.6 m
    assert new['front_s'] + front_wait(23.2, 19.85, new) == pytest.approx(27.6 / 23.2, abs=.01)
    # a front car 15 mph faster pulls away: `front_s` is enough; one at the same speed needs the full 1.5 s and more
    assert front_wait(26.8, 20.1, new) == 0.
    assert new['front_s'] + front_wait(20.1, 20.1, new) == pytest.approx((2.5 + 1.5 * 20.1 + 2.) / 20.1)
    assert front_wait(None, 20.1, new) == 0.                             # an open road ahead
    # the plan: a main-road car passes the point in 9 s at 52 mph, the next one long after. Arriving at 45 mph the
    # old plan is 0.8 s and a car length behind it; the new one waits for the bound's gap
    stream = [(9., 23.2, 5., 'm1'), (40., 23.2, 5., 'm2')]
    before = choose_line(202., 193., 20.1, 20.4, stream, 5., None, old)
    after = choose_line(202., 193., 20.1, 20.4, stream, 5., None, new)
    assert before[3] == after[3] == ('m1', 'm2')
    assert before[1] == pytest.approx(9. + 5. / 23.2 + .8, abs=.11)
    assert after[1] >= 9. + 5. / 23.2 + .8 + front_wait(23.2, after[4], new) - 1e-9 and after[1] > before[1] + .2


def test_v17_ramp_is_v16_ramp_with_the_plan_followed_early_and_nothing_else():
    from traffic.ramp_driver import NAME_V17, RAMP_V16, RAMP_V17, RampMergeV17
    assert NAME_V17 == 'rule:hivemind-v17-ramp' and RampMergeV17.__init__.__kwdefaults__['name'] == NAME_V17
    changed = {k for k in RAMP_V17 if RAMP_V17[k] != dict(RAMP, **RAMP_V16).get(k)}
    assert changed == {'yield_follow', 'yield_early', 'follow_cah', 'own_need', 'front_bound_m_s'}
    assert RAMP_V17['follow_cah'] == 'ours' and RAMP_V17['front_bound_m_s'] == 0.
    # every one of them is off in the settings the earlier drivers are built from
    for key in changed:
        assert not RAMP[key] and key not in RAMP_V16


def test_v18_ramp_is_v17_ramp_keeping_to_the_pace_of_the_stream_and_nothing_else():
    from traffic.ramp_driver import NAME_V18, RAMP_V17, RAMP_V18, RampMergeV18
    assert NAME_V18 == 'rule:hivemind-v18-ramp' and RampMergeV18.__init__.__kwdefaults__['name'] == NAME_V18
    assert {k for k in RAMP_V18 if RAMP_V18[k] != dict(RAMP, **RAMP_V17).get(k)} == {'pace_over_m_s'}
    assert RAMP_V18['pace_over_m_s'] == .5
    # off in the settings every earlier driver is built from, and its other values are the base ones
    assert RAMP['pace_over_m_s'] is None and 'pace_over_m_s' not in RAMP_V17
    assert (RAMP['pace_range_m'], RAMP['pace_gain_per_s'], RAMP['pace_ease_m_s2'], RAMP['pace_min_m_s']) ==         (250., .5, .3, 20.)


def test_v19_ramp_is_v18_ramp_reading_the_pace_420_m_ahead_and_nothing_else():
    from traffic.ramp_driver import NAME_V19, RAMP_V18, RAMP_V19, RampMergeV19
    assert NAME_V19 == 'rule:hivemind-v19-ramp' and RampMergeV19.__init__.__kwdefaults__['name'] == NAME_V19
    assert {k for k in RAMP_V19 if RAMP_V19[k] != dict(RAMP, **RAMP_V18).get(k)} == {'pace_range_m'}
    assert RAMP_V19['pace_range_m'] == 420. and RAMP_V19['pace_over_m_s'] == RAMP_V18['pace_over_m_s'] == .5
    assert dict(RAMP, **RAMP_V18)['pace_range_m'] == 250.             # v18-ramp keeps the view it was confirmed with


def test_v20_ramp_is_v19_ramp_kept_to_the_floor_speed_under_a_slow_stream_and_nothing_else():
    from traffic.ramp_driver import NAME_V20, RAMP_V19, RAMP_V20, RampMergeV20
    assert NAME_V20 == 'rule:hivemind-v20-ramp' and RampMergeV20.__init__.__kwdefaults__['name'] == NAME_V20
    assert {k for k in RAMP_V20 if RAMP_V20[k] != dict(RAMP, **RAMP_V19).get(k)} == {'pace_floor_cap'}
    assert RAMP_V20['pace_floor_cap'] is True and RAMP_V20['pace_range_m'] == RAMP_V19['pace_range_m'] == 420.
    assert RAMP['pace_floor_cap'] is False and 'pace_floor_cap' not in RAMP_V19      # off in every earlier driver


def test_under_a_slow_stream_the_pace_term_can_keep_a_car_to_the_floor_speed():
    # step 14 of documentation/merge-slowdowns-v01.md: in a run's first minute the stream is under pace_min_m_s
    import types
    driver = _bare()
    driver._distances = lambda env, agent: {'main_0': -100.}
    cars = dict(agent_1=dict(lane_id='main_0', lane_position=100., speed=25.),
                slow=dict(lane_id='main_0', lane_position=400., speed=19.9))      # 300 m ahead, under 20 m/s
    env, state = types.SimpleNamespace(states=cars), cars['agent_1']
    driver.ramp.update(pace_over_m_s=.5, pace_range_m=420.)
    assert not driver.ramp['pace_floor_cap'] and driver._pace_term(env, 'agent_1', state) is None    # off: no rule
    driver.ramp['pace_floor_cap'] = True
    assert driver._pace_term(env, 'agent_1', state) == -.3                       # 25 against 20 + 0.5: eased off
    # a bound on its acceleration below the floor speed, so a start from low speed is not held to the slow car
    assert driver._pace_term(env, 'agent_1', dict(state, speed=12.)) == pytest.approx(.5 * (20.5 - 12.))
    cars['slow']['speed'] = 5.                                                    # a queue: still the floor speed
    assert driver._pace_term(env, 'agent_1', dict(state, speed=12.)) == pytest.approx(.5 * (20.5 - 12.))
    cars['slow']['speed'] = 23.                                                   # a stream at speed: as before
    assert driver._pace_term(env, 'agent_1', dict(state, speed=23.)) == pytest.approx(.5 * (23.5 - 23.))
    env.states = dict(agent_1=state)                                              # an empty road: no rule
    assert driver._pace_term(env, 'agent_1', state) is None


def test_the_pace_term_holds_a_car_to_the_slowest_car_ahead_on_its_own_way():
    import types
    driver = _bare()
    driver._distances = lambda env, agent: {'main_0': -100., 'shared_0': 300.}   # 100 m along main_0, 400 m long
    cars = dict(agent_1=dict(lane_id='main_0', lane_position=100., speed=26.8),
                near=dict(lane_id='main_0', lane_position=250., speed=23.5),      # 150 m ahead
                slow=dict(lane_id='shared_0', lane_position=20., speed=22.),      # 320 m ahead: out of range
                behind=dict(lane_id='main_0', lane_position=40., speed=21.),      # behind it
                beside=dict(lane_id='main_1', lane_position=150., speed=20.5))    # not on its way
    env = types.SimpleNamespace(states=cars)
    state = cars['agent_1']
    assert driver.ramp['pace_over_m_s'] is None and driver._pace_term(env, 'agent_1', state) is None    # off
    driver.ramp['pace_over_m_s'] = .5
    # 26.8 m/s against 23.5 + 0.5: half the 2.8 m/s over a second would be -1.4, eased to -0.3
    assert driver._pace_term(env, 'agent_1', state) == -driver.ramp['pace_ease_m_s2'] == -.3
    # under that pace it is an upper bound on the acceleration: half the speed still to gain a second
    assert driver._pace_term(env, 'agent_1', dict(state, speed=23.)) == pytest.approx(.5 * (23.5 + .5 - 23.))
    # the slowest car in range counts, not the nearest
    cars['slow']['lane_position'] = -60.                                           # 240 m ahead now
    assert driver._pace_term(env, 'agent_1', dict(state, speed=22.)) == pytest.approx(.5 * (22. + .5 - 22.))
    # a stream under pace_min_m_s (a start, a queue) is left to the following terms
    cars['slow']['speed'] = 19.9
    assert driver._pace_term(env, 'agent_1', state) is None
    # and so is an empty road
    env.states = dict(agent_1=state, behind=cars['behind'], beside=cars['beside'])
    assert driver._pace_term(env, 'agent_1', state) is None


def test_the_entry_check_can_ask_for_a_hole_nobody_has_to_open():
    import types
    lanes = dict(ramp_0=200., main_0=400., shared_0=300.)

    def distances(lane, position, route):
        return {'ramp_0': {'ramp_0': -position, 'shared_0': 200. - position},
                'main_0': {'main_0': -position, 'shared_0': 400. - position}}[lane]

    def car(lane, position, speed):
        return dict(lane_id=lane, lane_position=position, speed=speed, length=5., route=None)

    env = types.SimpleNamespace(time=10., graph=types.SimpleNamespace(distances=distances, lanes=lanes), states={
        'agent_1': car('ramp_0', 100., 15.), 'agent_5': car('main_0', 330., 20.)})

    def give(**settings):
        driver = _bare()
        driver.ramp.update(conflict_m=0., **settings)
        driver._dist_time, driver._ramp_plan = None, {}
        (_, _, _, vehicle, seconds), = driver._stream(env, 'agent_1', 'shared_0')
        return seconds

    assert give() > 0.                                     # a car of ours on the main road can be asked for time
    assert give(no_give=True) == 0.                        # the entry check's setting: it is not asked
    # with no give, the hole ends `rear_s` and this car's length before the car behind arrives: 2.2 s, not 1.0 s
    stream = [(2., 20., 5., 'a', 0.), (8., 20., 5., 'b', 0.)]
    assert slots(stream, 5., dict(RAMP, rear_s=2.2))[1][3] == pytest.approx(8. - 2.2 - 5. / 20.)
    assert slots(stream, 5., RAMP)[1][3] == pytest.approx(8. - 1.0 - 5. / 20.)


def test_entry_settings_hold_for_the_entry_check_alone():
    import types
    driver = _bare()
    driver.ramp.update(line_plan=True, conflict_m=0.)
    driver._ramp_plan, seen = {}, []
    driver._distances = lambda env, agent: {'shared_0': 150.}
    driver._cap = lambda env, state, lane: 20.
    driver._reach_cap = lambda env, state, distance: 20.
    driver._plan = lambda env, agent, state, lane, distance, line=None: (
        seen.append((driver.ramp['rear_s'], driver.ramp.get('no_give'), driver.ramp['keep_window_s'])) or (None, []))
    env = types.SimpleNamespace(time=10., states={}, graph=types.SimpleNamespace(
        lanes=dict(ramp_0=dict(length=200.)), yield_entries=dict(ramp_0=dict(target='shared_0'))))
    before = dict(driver.ramp)
    assert driver.entry_cost(env, 'agent_1', 'ramp_0', 5., 19., ('ramp', 'shared')) == math.inf      # no plan
    assert driver.entry_cost(env, 'agent_1', 'ramp_0', 5., 19., ('ramp', 'shared'),
                             settings=dict(rear_s=2.2, no_give=True)) == math.inf
    assert seen == [(before['rear_s'], None, 0.), (2.2, True, 0.)]
    assert driver.ramp == before and env.states == {}       # the driver's own settings are back, the car is not placed
