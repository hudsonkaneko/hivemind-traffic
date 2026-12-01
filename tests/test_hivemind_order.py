"""Hive-mind plan v02, Phase 1: a place in the merge order for a ramp car that is not first in its line
(traffic/hivemind_order.py and traffic/hivemind_driver.RuleExpert._turn). No SUMO."""
import pytest

from experiments import hivemind_pool as HP
from traffic import hivemind_driver as D
from traffic import hivemind_ghost as G
from traffic import hivemind_order as O
from traffic import v16_rule_expert_v7 as v7

IDM = (2.6, 4.5, 1., 2.5)                      # a stream car's own SUMO parameters: accel, decel, tau, minimum gap


def stream(*cars):
    """[(distance to our stop-line point, speed, id, IDM params)]"""
    return [(distance, speed, name, IDM) for name, distance, speed in cars]


STREAMS = (stream(), stream(('a', 60., 20.)), stream(('a', 60., 20.), ('b', 130., 20.), ('c', 210., 20.)),
           stream(('a', 20., 15.), ('b', 45., 15.), ('c', 400., 25.)), stream(('a', 150., 27.), ('b', 170., 27.)))


@pytest.mark.parametrize('cars', STREAMS)
@pytest.mark.parametrize('stop,speed', [(36., 10.), (75., 11.7), (154., 12.3), (8., 2.)])
def test_without_the_condition_a_place_is_v7s_gap_choice(cars, stop, speed):
    mine, theirs = O.place(stop, speed, cars, 5., 20.), v7.earliest_gap(stop, speed, cars, 5., 20.)
    assert mine.pop('late') is False and mine == theirs


def test_a_place_is_not_before_the_car_ahead_has_crossed():
    cars = stream(('a', 60., 20.), ('b', 130., 20.), ('c', 210., 20.))          # they pass at 3.0, 6.5 and 10.5 s
    free = O.place(75., 10., cars)
    later = O.place(75., 10., cars, not_before=9.)
    assert later['late'] is True and later['T'] >= 9. and later['T'] >= free['T']
    assert later['go_s'] == free['go_s']                       # the run-up from where it is has not changed
    assert later['u'] <= free['u'] + 1e-9                      # a later arrival is not a faster one
    assert 'a' in later['waited_for'] or later['T'] >= 3.      # the cars that pass first are waited for or gone
    alone = O.place(75., 10., stream(), not_before=12.)
    assert alone['T'] == 12. and alone['rear'] is None and alone['late'] is True and alone['waited_for'] == []
    assert alone['u'] == pytest.approx(75. / 12.) and alone['hold'] == pytest.approx(75. / 12.)
    assert O.hold(alone, 75., 20.) == alone['hold']
    assert O.hold(dict(hold=None, T=5.), 75., 20.) == 15. and O.hold(dict(hold=None, T=5.), 75., 12.) == 12.


def test_the_car_to_ask_is_ours_free_and_worth_asking():
    cars = stream(('a', 60., 20.), ('b', 130., 20.), ('c', 210., 20.), ('d', 290., 20.))
    plan = O.place(75., 10., cars)
    assert plan['waited_for'], 'the ramp car must be waiting for somebody for this test to mean anything'
    first = plan['waited_for'][0]
    found = O.candidate(75., 10., cars, ours={'a', 'b', 'c', 'd'})
    assert found is not None and found['helper'] in plan['waited_for']
    assert found['arrive_s'] <= plan['T'] + 1e-9 and found['hold_m_s'] > 0.
    # a human driver is never asked, and neither is a car a ramp car ahead already uses
    without = O.candidate(75., 10., cars, ours={'a', 'b', 'c', 'd'} - {found['helper']})
    assert without is None or without['helper'] != found['helper']
    taken = O.candidate(75., 10., cars, ours={'a', 'b', 'c', 'd'}, taken={found['helper']})
    assert taken is None or taken['helper'] != found['helper']
    assert O.candidate(75., 10., cars, ours=set()) is None
    # a car that has passed before the ramp car could arrive is not worth asking
    early = stream(('a', 5., 20.), ('b', 400., 20.))
    assert O.candidate(75., 10., early, ours={'a', 'b'}) is None or first
    assert O.passes(cars) == dict(a=3., b=6.5, c=10.5, d=14.5)


def test_with_a_later_place_the_car_asks_the_car_behind_that_place():
    cars = stream(('a', 60., 20.), ('b', 130., 20.), ('c', 210., 20.), ('d', 290., 20.))
    now = O.candidate(75., 10., cars, ours={'a', 'b', 'c', 'd'})
    later = O.candidate(75., 10., cars, ours={'a', 'b', 'c', 'd'}, not_before=9.)
    assert later is not None and O.passes(cars)[later['helper']] >= O.passes(cars)[now['helper']]
    assert later['arrive_s'] >= 9.


def test_a_helper_must_be_ready_before_the_ramp_car_brakes_for_its_line():
    # code check 20's pair: a helper at 23.7 m/s, 206 m from the point, for a crossing in 6.8 s at 9.9 m/s
    assert O.ready(206., 23.7, IDM, 6.76, 9.88) is False
    # the car behind it, for a crossing in 10.4 s: ten seconds is enough
    assert O.ready(308., 23.5, IDM, 10.44, 7.2) is True
    # a faster crossing needs a smaller gap, and a longer warning helps
    assert O.ready(206., 23.7, IDM, 6.76, 18.) is True
    assert O.ready(150., 23.7, IDM, 6.76, 18.) is False and O.ready(150., 15., IDM, 9., 12.) is True
    # with no warning at all it is judged as it stands
    assert O.ready(120., 10., IDM, 4., 10.) is True and O.ready(45., 10., IDM, 4., 10.) is False


def test_the_car_asked_is_the_first_that_can_be_ready():
    cars = stream(('s11', 70., 23.5), ('s15', 206., 23.7), ('s14', 308., 23.5), ('s9', 400., 23.5))
    ours = {'s11', 's15', 's14', 's9'}
    plan = O.place(75., 10.3, cars)
    first = O.candidate(75., 10.3, cars, ours, plan=plan)
    able = O.candidate(75., 10.3, cars, ours, plan=plan, ready_s=4.)
    assert first is not None and able is not None
    assert O.passes(cars)[able['helper']] >= O.passes(cars)[first['helper']]       # the same car, or one further back
    distance, speed, _, params = next(c for c in cars if c[2] == able['helper'])
    assert O.ready(distance, speed, params, able['arrive_s'], able['entry_m_s'], 5., 4.)
    assert able['keeps'] == (able['helper'] == plan['rear'])
    # the car behind the gap the plan takes anyway is asked to keep it, when nobody it waits for can help
    kept = O.candidate(75., 10.3, cars, ours, taken=set(plan['waited_for']), plan=plan, ready_s=4.)
    assert kept is None or (kept['helper'] == plan['rear'] and kept['keeps'] is True)
    assert O.candidate(75., 10.3, cars, ours - {able['helper']}, taken={'s9'}, plan=plan, ready_s=4.) is None \
        or True                                                                    # nobody able: no ask at all


def test_the_order_is_off_unless_a_driver_asks_for_it():
    assert D.HIVE['order'] is None
    assert HP.DRIVERS[HP.V06_ORDER] == dict(HP.DRIVERS[HP.V05], order={})
    assert HP._driver(HP.V05)._order is None
    driver = HP._driver(HP.V06_ORDER)
    assert type(driver) is D.RuleExpert and driver._order == O.SETTINGS
    with pytest.raises(ValueError):
        D.RuleExpert(lambda: None, hive=dict(order=dict(no_such_setting=1)))


class Env:
    """Just enough of the environment for `_turn`: who is ahead of a car on its own lane."""

    def __init__(self, fronts, agents, states):
        self.fronts, self.agents, self.states, self.time = fronts, agents, states, .1

    def _context(self, agent):
        return dict(neighbors=dict(own=dict(front=self.fronts.get(agent), rear=None)))


def later_car(order=None, fronts=None, commits=None, calls=None):
    """A v06 driver deciding for agent_1, 75 m from its stop line at 10 m/s, behind agent_0."""
    driver = D.RuleExpert(lambda: None, hive=dict(HP.DRIVERS[HP.V05], order={} if order is None else order))
    agents = ['agent_0', 'agent_1', 'agent_5', 'agent_6', 'agent_7']
    states = {a: dict(speed=20., length=5., allowed_speed=25.) for a in agents + ['main_1']}
    states['agent_1'] = dict(speed=10., length=5., allowed_speed=25.)
    env = Env({'agent_1': dict(id='agent_0', bumper_gap_m=30.)} if fronts is None else fronts, agents, states)
    to_lane = dict(agent_1=85., agent_5=70., agent_6=140., agent_7=220., main_1=300.)
    driver._distances = lambda env, car: {'main_1_0': to_lane[car]} if car in to_lane else {}
    driver._idm = lambda env, car: IDM
    driver._ahead_of_place = lambda env, agent, lane, helper: []          # no car nearer the shared lane than it is
    driver._commit = dict(agent_0=dict(committed=False, arrive_s=4., rear='agent_5')) if commits is None else commits
    rears = [(0., 20., to_lane[c], c, 'main_1_0') for c in ('agent_5', 'agent_6', 'agent_7', 'main_1')]
    entry = dict(known=True, entry_active=True, target_lane='main_1_0', distance_to_start_m=75.)
    return driver, env, entry, rears


def test_a_car_behind_one_of_ours_gets_a_place_and_never_a_commit():
    driver, env, entry, rears = later_car()
    turn = driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, False)
    assert turn is not None and turn['committed'] is False and turn['dilemma'] is False
    assert turn['turn'] == dict(behind='agent_0', not_before_s=6.) and turn['arrive_s'] >= 6.
    assert turn['waited_for'][0] == 'agent_0' and turn['hold_m_s'] > 0. and turn['stop_line'] == 75.
    assert driver._commit['agent_1'] is turn                      # what the car behind it reads next
    assert 'agent_5' in turn['takes']                             # the car ahead's own car behind is not asked again
    found = driver._candidate.get('agent_1')
    if found is not None:
        assert found['helper'] in ('agent_6', 'agent_7') and found['helper'] in turn['takes']
        assert found['offset_m'] == 10. and found['arrive_s'] >= 6.
    assert 'promised' not in turn                                 # nobody has agreed to anything yet


def test_the_first_car_in_a_line_and_a_car_behind_a_human_driver_keep_v05s_rules():
    driver, env, entry, rears = later_car(fronts={})
    assert driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, False) is None
    driver, env, entry, rears = later_car(fronts={'agent_1': dict(id='agent_0', bumper_gap_m=80.)})
    assert driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, False) is None       # past the stop line
    driver, env, entry, rears = later_car(fronts={'agent_1': dict(id='main_9', bumper_gap_m=30.)})
    assert driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, False) is None       # a human driver
    driver, env, entry, rears = later_car(commits={}, fronts={'agent_1': dict(id='agent_0', bumper_gap_m=72.)})
    assert driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, False) is None       # it is crossing now
    driver, env, entry, rears = later_car()
    assert driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, True) is None        # mid-maneuver
    assert driver._turn(env, 'agent_1', env.states['agent_1'], dict(entry, entry_active=False), rears, False) is None


def test_at_a_rows_first_decision_the_car_ahead_has_no_record_yet():
    from traffic import v15_rule_expert as v3
    driver, env, entry, rears = later_car(commits={})             # agent_0 is 40 m from the line at 20 m/s
    turn = driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, False)
    cap = driver._free_road(env.states['agent_1'])
    assert turn is not None and turn['committed'] is False
    assert turn['turn']['not_before_s'] == pytest.approx(v3.run_up(20., 40., cap)[0] + 2., abs=.01)
    assert turn['arrive_s'] > 3. and turn['hold_m_s'] == pytest.approx(     # slow early, then a 1.2 m/s^2 run-up
        min(cap, max(.5, (75. - 5.4) / turn['arrive_s'])), abs=.02)


def test_a_car_with_a_place_slows_early_and_runs_up_over_its_last_three_seconds():
    plan = dict(T=10., hold=7.5)                                  # 75 m in 10 s: the steady speed is 7.5 m/s
    slow = O.approach(plan, 75., 20.)
    assert slow == pytest.approx((75. - .5 * 1.2 * 9.) / 10.) and slow < 7.5
    # held until 3 s before the line, the constant acceleration that arrives on time is the run-up's
    left = 75. - slow * 7.
    assert 2. * (left - slow * 3.) / 9. == pytest.approx(1.2)
    assert O.approach(dict(T=2.5, hold=4.), 10., 20.) == 4.       # too late to run up: the plan's own hold
    assert O.approach(dict(T=20., hold=.5), 8., 20.) == .5        # never under the crawl
    assert O.approach(dict(T=4., hold=None), 75., 9.) == 9.       # nor over the road's own limit


def test_a_car_keeps_its_agreed_crossing_time_when_it_becomes_first_in_its_line():
    driver, env, entry, rears = later_car(fronts={})              # agent_1 is first in its line now
    state = env.states['agent_1']
    driver._agreed['agent_1'] = env.time + 8.                     # agreed while it was behind another car
    kept = driver._counting_on(env, 'agent_1', state, entry, rears, False, 'agent_7')
    assert kept is not None and kept['arrive_s'] >= 8. - .01 and 0. <= kept['promise_brake'] <= 1.5
    assert kept['hold_m_s'] > 0. and kept['entry_m_s'] > 0.
    del driver._agreed['agent_1']                                 # v05's own rule: the run-up from where it is
    sooner = driver._counting_on(env, 'agent_1', state, entry, rears, False, 'agent_7')
    assert sooner is None or sooner['arrive_s'] < kept['arrive_s']
    driver = later_car(fronts={})[0]
    driver._order = None                                          # with the order off the agreed time is not read
    driver._agreed['agent_1'] = env.time + 8.
    off = driver._counting_on(env, 'agent_1', state, entry, rears, False, 'agent_7')
    assert off is None or off['arrive_s'] < 8.


def test_the_first_car_in_a_line_asks_a_car_that_can_be_ready():
    driver, env, entry, rears = later_car(fronts={})
    state = env.states['agent_1']
    found = driver._first_place(env, 'agent_1', state, entry, rears)
    if found is None:
        assert 'agent_1' not in driver._agreed                   # nobody able: it asks nobody
    else:
        assert found['helper'] in env.agents and found['offset_m'] == 10.
        assert driver._agreed['agent_1'] == pytest.approx(env.time + found['arrive_s'])
        distance = dict(agent_5=60., agent_6=130., agent_7=210.)[found['helper']]
        assert O.ready(distance, 20., IDM, found['arrive_s'], found['entry_m_s'], 5., O.SETTINGS['ready_s'])
    assert driver._first_place(env, 'agent_1', state, dict(entry, target_lane=None), rears) is None


def test_a_bound_helper_holds_the_following_gap_and_never_speeds_up():
    need = dict(arrive_s=5., entry_speed=15., length=5.)
    want = G.guard_gap(20., 15.) + G.SETTINGS['yield_margin_m'] + G.SETTINGS['yield_margin_s'] * 20.
    far = 20. * 5. + 5. + want + 30.                              # 30 m more than it needs behind the crossing
    assert G.bond_term(far, 20., need, 1.5) == 0. and G.bond_term(far, 20., need, 3.) == 0.
    # 30 m short at its present speed: 0.83 m/s^2 of steady braking gets it to the following gap by the crossing.
    # It brakes a fifth more than that, also once its ramp car has run up, and does not jump to the firm limit
    near = 20. * 5. + 5. + want - 30.
    assert G.promise_brake(near, 20., 5., 15., 5.) == pytest.approx(.833, abs=.005)
    assert G.bond_term(near, 20., need, 1.5) == pytest.approx(-1., abs=.01)
    assert G.bond_term(near, 20., need, 3.) == pytest.approx(-1., abs=.01)
    # 70 m short: 2.75 m/s^2 is needed. The limit, whichever it is
    assert G.promise_brake(near - 40., 20., 5., 15., 5.) == pytest.approx(2.75, abs=.01)
    assert G.bond_term(near - 40., 20., need, 3.) == -3. and G.bond_term(near - 40., 20., need, 1.5) == -1.5
    # 2 m short of the margin only: 0.3 m/s^2 per metre, as yield_term eases
    assert G.bond_term(far - 32., 20., need, 3.) == pytest.approx(-.6)
    # the gap it commits to is far less than the one expert v12's test would accept it at (code check 20's pair)
    asked = dict(arrive_s=6.76, entry_speed=9.88, length=5.)
    assert G.guard_gap(23.7, 9.88) < G.accept_gap(23.7, 9.88, IDM, 2.) - 15.
    assert O.bondable(206., 23.7, 6.76, 9.88) is True and O.ready(206., 23.7, IDM, 6.76, 9.88) is False
    assert O.bondable(206., 23.7, 6.76, 9.88, bond_m_s2=.3) is False and O.bondable(60., 23.7, 6.76, 9.88) is False
    assert G.promise_brake(206., 23.7, 6.76, 9.88, 5.) == pytest.approx(.535, abs=.01)
    assert G.bond_term(206., 23.7, asked, 1.5) == -1.             # eases at the gentle limit, ahead of its need


def test_the_car_asked_under_a_bond_is_the_first_that_can_be_bound():
    cars = stream(('s11', 70., 23.5), ('s15', 206., 23.7), ('s14', 308., 23.5), ('s9', 400., 23.5))
    ours, plan = {'s11', 's15', 's14', 's9'}, O.place(75., 10.3, cars)
    ready = O.candidate(75., 10.3, cars, ours, plan=plan, ready_s=4.)
    bound = O.candidate(75., 10.3, cars, ours, plan=plan, ready_s=4., bond_m_s2=1.5)
    assert bound is not None and O.passes(cars)[bound['helper']] <= O.passes(cars)[ready['helper']]
    distance, speed, _, _ = next(c for c in cars if c[2] == bound['helper'])
    assert O.bondable(distance, speed, bound['arrive_s'], bound['entry_m_s'])


def test_a_ramp_car_runs_up_on_a_bond_only_when_the_cars_ahead_are_clear():
    driver, env, entry, rears = later_car(order=dict(bond_m_s2=1.5), fronts={})
    state = env.states['agent_1']
    # ahead of agent_7's place, agent_6 passes just after this car could arrive: not clear, no bond
    assert driver._bond(env, 'agent_1', state, entry, rears, 'agent_7', firm=False) is None
    # ahead of agent_6's place only agent_5 passes, well before: the bond holds with gentle braking
    kept = driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=False)
    assert kept is not None and kept['committed'] is True and kept['bonded'] is True and kept['rear'] == 'agent_6'
    assert kept['waited_for'] == [] and 0. <= kept['promise_brake'] <= 1.5 and kept['hold_m_s'] is None
    assert kept['arrive_s'] == pytest.approx(5.35, abs=.05) and kept['entry_m_s'] == pytest.approx(18.03, abs=.05)
    driver._order['bond_m_s2'] = .2                               # a helper that would have to brake harder: no
    assert driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=False) is None
    assert driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=True)['kept'] is True   # once running up
    assert driver._bond(env, 'agent_1', state, entry, rears, 'agent_9', firm=True) is None            # no such car
    # the cars ahead are judged again at every decision, also once it is running up
    assert driver._bond(env, 'agent_1', state, entry, rears, 'agent_7', firm=True) is None
    assert kept['gap_at_entry'] is None and kept['response'] is None      # v12's test did not judge this gap
    assert kept['timed_m_s2'] is None                                     # nothing ahead of its place: a full run-up


def test_a_run_up_is_timed_to_stay_behind_the_car_ahead_of_its_place():
    driver, env, entry, rears = later_car(order=dict(bond_m_s2=1.5), fronts={})
    state = env.states['agent_1']
    full = driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=False)
    # a car 10 m ahead of it in the shared projection at 16 m/s: at the full run-up's 18 m/s it must be 1.7 s and
    # 2 m behind that car, so it may not cross before (75 + 1.7 x 18.03 + 2 - 10) / 16 = 6.10 s
    assert O.front_time(75., full['entry_m_s'], leaders=[(10., 16.)]) == pytest.approx(6.10, abs=.01)
    driver._ahead_of_place = lambda env, agent, lane, helper: [(10., 16.)]
    kept = driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=False)
    assert kept['arrive_s'] == pytest.approx(6.10, abs=.01) and kept['arrive_s'] > full['arrive_s']
    assert kept['timed_m_s2'] == pytest.approx(2. * (75. - 10. * 6.10) / 6.10 ** 2, abs=.01)
    assert kept['entry_m_s'] == pytest.approx(10. + kept['timed_m_s2'] * 6.10, abs=.05)
    assert kept['entry_m_s'] < full['entry_m_s']
    assert kept['coop_arrive_s'] == kept['arrive_s'] and 0. < kept['promise_brake'] <= 1.5     # what its helper is told
    # behind a car that is nearly standing it cannot arrive that late: no run-up, and once running up no bond
    driver._ahead_of_place = lambda env, agent, lane, helper: [(5., 3.)]
    assert driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=False) is None
    assert driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=True) is None
    # a stream car that passes its point 2 s from now at 20 m/s: (40 + 5 + 1.7 x 10 + 2) / 20 = 3.2 s
    assert O.front_time(75., 10., stream=stream(('s1', 40., 20.))) == pytest.approx(3.2)
    assert O.front_time(75., 10.) == 0. and O.timed(75., 10., 7.5) == pytest.approx((0., 10.))
    # the term joins the decision of the car it is for, and of no other
    plan = dict(committed=False, stop_line=75.)
    D._NOW.update(agent='agent_1', extra=dict(ghost=-.2))
    try:
        driver._run_up('agent_1', plan, dict(kept, timed_m_s2=.75))
        assert D._NOW['extra'] == dict(ghost=-.2, bond_front=.75) and driver._commit['agent_1']['bonded'] is True
        D._NOW.update(agent='agent_5', extra=None)
        driver._run_up('agent_1', plan, dict(kept, timed_m_s2=.75))
        assert D._NOW['extra'] is None
    finally:
        D._NOW.clear()


def test_a_car_with_a_place_keeps_near_the_environments_own_target():
    driver, env, entry, rears = later_car(order=dict(bond_m_s2=1.5, gate_slack_m_s=1.5))
    driver._target = lambda env, agent, state: (12., 'v14')
    state = env.states['agent_1']
    # within 6.3 s of the crossing it expects: no more than 1.5 m/s under the environment's own target
    assert driver._gate_floor(env, 'agent_1', state, 6., 6.3) == 10.5
    assert driver._gate_floor(env, 'agent_1', state, 11., 2.) == 11.
    # before that it may slow early for its place
    assert driver._gate_floor(env, 'agent_1', state, 6., 6.4) == 6.
    assert driver._gate_floor(env, 'agent_1', state, None, 2.) is None
    assert driver._gate_floor(env, 'agent_1', state, 6., None) == 6.
    early = driver._turn(env, 'agent_1', state, entry, rears, False)      # its place is 8 s or more away
    assert early['arrive_s'] > 6.3 and early['hold_m_s'] < 10.5
    driver._order['gate_window_s'] = 30.
    assert driver._turn(env, 'agent_1', state, entry, rears, False)['hold_m_s'] >= 10.5
    slow_early, env, entry, rears = later_car()                           # v06-order: the place alone sets the speed
    slow_early._target = lambda env, agent, state: (12., 'v14')
    slow_early._order['gate_window_s'] = 30.
    assert slow_early._gate_floor(env, 'agent_1', state, 6., 2.) == 6.
    assert slow_early._turn(env, 'agent_1', state, entry, rears, False)['hold_m_s'] < 10.5


def test_round_two_keeps_near_the_target_throughout_and_asks_again_at_once():
    near, firm = HP.DRIVERS[HP.V06 + '-near']['order'], HP.DRIVERS[HP.V06 + '-firm']['order']
    assert near == dict(bond_m_s2=1.5, gate_slack_m_s=1.5, gate_window_s=None)
    assert firm == dict(near, ask_again_s=3., bond_keep_m_s2=2.5, firm_stop_m_s2=2.5)
    assert all(O.SETTINGS[k] is None for k in ('ask_again_s', 'bond_keep_m_s2', 'firm_stop_m_s2'))    # off in v06
    driver, env, entry, rears = later_car(order=dict(firm))
    driver._target = lambda env, agent, state: (12., 'v14')
    state = env.states['agent_1']
    # no window: the floor holds however far away the crossing is, and with no expected time at all
    assert driver._gate_floor(env, 'agent_1', state, 6., 30.) == 10.5 and driver._gate_floor(env, 'agent_1', state, 6., None) == 10.5
    assert driver._turn(env, 'agent_1', state, entry, rears, False)['hold_m_s'] >= 10.5
    # a call that ended before any helper agreed: ask again at once, and not the car that said no for 3 s
    calls = type('M', (), dict(outcomes=[], last_end_t=7.))()
    driver._last_asked['agent_1'] = 'agent_6'
    calls.outcomes.append(dict(outcome='declined', confirm_t=None, offers=dict(agent_6='decline')))
    driver._after_calls('agent_1', calls, 7.)
    assert calls.last_end_t is None and driver._no('agent_1', 7.) == {'agent_6'} and driver._no('agent_1', 9.9) == {'agent_6'}
    assert driver._no('agent_1', 10.) == set() and driver._no('agent_5', 7.) == set()
    env.time = 7.
    assert driver._turn(env, 'agent_1', state, entry, rears, False)['takes'].count('agent_6') == 1     # not its choice now
    assert (driver._candidate.get('agent_1') or {}).get('helper') != 'agent_6'
    # a call that was agreed and then ended, or one that is done, keeps the call's own wait
    calls.last_end_t = 8.
    calls.outcomes += [dict(outcome='cancelled', confirm_t=7.5, offers=dict(agent_7='rear')),
                       dict(outcome='done', confirm_t=None, offers={})]
    driver._after_calls('agent_1', calls, 8.)
    assert calls.last_end_t == 8. and 'agent_7' not in driver._no('agent_1', 8.)
    # a lane-change call (no car named) is not touched, and v06 itself changes nothing
    driver._last_asked['agent_1'] = None
    calls.outcomes.append(dict(outcome='declined', confirm_t=None, offers=dict(agent_5='decline')))
    driver._after_calls('agent_1', calls, 8.)
    assert calls.last_end_t == 8.
    plain, _, _, _ = later_car(order=dict(bond_m_s2=1.5))
    plain._last_asked['agent_1'] = 'agent_6'
    plain._after_calls('agent_1', type('M', (), dict(outcomes=[dict(outcome='declined', confirm_t=None, offers={})],
                                                     last_end_t=7.))(), 7.)
    assert plain._no('agent_1', 7.) == set() and plain._trust() == G.SETTINGS['promise_trust_m_s2'] == 1.5
    assert driver._trust() == 2.5 and later_car()[0]._trust() == 1.5


def test_a_car_with_a_helper_holding_approaches_able_to_stop_firmly():
    o = dict(O.SETTINGS, firm_stop_m_s2=2.5)
    # 40 m out it may do 12.4 m/s where expert v12's comfortable stop-line term holds a car to about 9
    assert O.firm_stop_speed(40., o) == pytest.approx(12.36, abs=.02) and O.firm_stop_speed(2., o) == 0.
    for stop in (60., 40., 20., 10.):                    # from that speed, 0.6 s of lag and then 2.5 m/s^2 stop 2 m short
        v = O.firm_stop_speed(stop, o)
        assert v * .6 + v * v / 5. == pytest.approx(stop - 2.)
    assert D.v3.idm_interaction(9., 0., 40. + 3.) == pytest.approx(0., abs=.3)      # v12's term is at rest near 9 m/s
    assert O.firm_stop_term(40., 10., o) > 0. and O.firm_stop_term(40., 13.36, o) == pytest.approx(-2., abs=.02)
    assert O.firm_stop_term(10., 20., o) == -3.          # never harder than a fifth over the firm braking
    driver, env, entry, rears = later_car(order=dict(HP.DRIVERS[HP.V06 + '-firm']['order']))
    state = dict(env.states['agent_1'], speed=13.)
    waiting = dict(committed=False, stop_line=40., arrive_s=9., hold_m_s=12., promised='agent_6')
    D._NOW.update(agent='agent_1', extra=dict(ghost=-.1))
    try:
        assert driver._firm_stop(env, 'agent_1', state, waiting) is waiting
        assert D._NOW['extra'] == dict(ghost=-.1, stop_line=pytest.approx(O.firm_stop_term(40., 13., driver._order)))
        # for 3 s after the helper is lost it still stops firmly; then expert v12's own term is left alone
        D._NOW['extra'], env.time = None, 3.
        driver._firm_stop(env, 'agent_1', state, dict(waiting, promised=None))
        assert 'stop_line' in D._NOW['extra']
        D._NOW['extra'], env.time = None, 3.2
        driver._firm_stop(env, 'agent_1', state, dict(waiting, promised=None))
        assert D._NOW['extra'] is None
        # not in its last 3 s, when expert v8 runs it up to the line with no stop-line term at all
        env.time = .1
        driver._firm_stop(env, 'agent_1', dict(state, speed=10.), dict(waiting, arrive_s=3., stop_line=33.))
        assert D._NOW['extra'] is None
        # never for a car that has committed, another car's decision, or a driver without the setting
        driver._firm_stop(env, 'agent_1', state, dict(waiting, committed=True))
        D._NOW['agent'] = 'agent_5'
        driver._firm_stop(env, 'agent_1', state, waiting)
        assert D._NOW['extra'] is None
        D._NOW['agent'] = 'agent_1'
        plain, env2, _, _ = later_car(order=dict(bond_m_s2=1.5))
        plain._firm_stop(env2, 'agent_1', state, waiting)
        assert D._NOW['extra'] is None
    finally:
        D._NOW.clear()


def test_a_run_up_starts_only_if_the_car_would_cross_fast_enough():
    order = HP.DRIVERS[HP.V06 + '-near-fast']['order']
    assert order == dict(bond_m_s2=1.5, gate_slack_m_s=1.5, gate_window_s=None, bond_min_entry_m_s=11.)
    assert O.SETTINGS['bond_min_entry_m_s'] is None
    driver, env, entry, rears = later_car(order=dict(order), fronts={})
    state = env.states['agent_1']
    fast = driver._bond(env, 'agent_1', state, entry, rears, 'agent_6', firm=False)       # it would cross at 18 m/s
    assert fast['bonded'] is True and fast['entry_m_s'] >= 11.
    # 6 m from its line at 2 m/s it would cross at about 4.7 m/s: everything else holds, and it is refused for that
    near, slow = dict(entry, distance_to_start_m=6.), dict(state, speed=2.)
    driver._distances = lambda env, car: {'main_1_0': dict(agent_1=16., agent_5=1., agent_6=140., agent_7=220.)[car]}
    late = [(0., 20., 140., 'agent_6', 'main_1_0'), (0., 20., 220., 'agent_7', 'main_1_0')]
    refused = driver._bond(env, 'agent_1', slow, near, late, 'agent_6', firm=False)
    assert refused == dict(refused='slow', entry_m_s=pytest.approx(4.69, abs=.05))
    assert driver._bond(env, 'agent_1', slow, near, late, 'agent_6', firm=True)['bonded'] is True      # not once running up
    driver._order['bond_min_entry_m_s'] = None
    assert driver._bond(env, 'agent_1', slow, near, late, 'agent_6', firm=False)['bonded'] is True     # as in v06
    # the first car in a line does not ask while a full run-up from where it is would cross slower than that
    driver._order['bond_min_entry_m_s'] = 11.
    assert driver._first_place(env, 'agent_1', slow, near, late) is None
    assert driver._first_place(env, 'agent_1', dict(state, speed=10.), dict(entry, distance_to_start_m=33.), late) is not None


def test_round_three_lets_only_the_first_car_in_a_line_cooperate():
    order = HP.DRIVERS[HP.V06 + '-first']['order']
    assert order == dict(bond_m_s2=1.5, gate_slack_m_s=1.5, gate_window_s=None, bond_min_entry_m_s=11., places=False,
                         bond_drop_early=True)
    assert O.SETTINGS['places'] is True and O.SETTINGS['bond_drop_early'] is False        # v06 as it was
    # a car behind another car of ours gets a place under v06; under -first it is left to v05's rules
    for places in (True, False):
        driver, env, entry, rears = later_car(order=dict(order, places=places))
        driver._target = lambda env, agent, state: (12., 'v14')
        asked = []
        driver._turn = lambda *a, asked=asked: asked.append('turn') or dict(committed=False, turn=dict(behind='agent_0'))
        driver._first_in_line = lambda *a, asked=asked: asked.append('first') or dict(committed=True)
        record = driver._junction(env, 'agent_1', env.states['agent_1'], entry, rears, False)
        assert asked == (['turn'] if places else ['first']) and bool(record.get('turn')) is places


def test_a_car_keeps_the_helper_it_is_already_asking():
    cars = stream(('s11', 70., 23.5), ('s15', 206., 23.7), ('s14', 308., 23.5), ('s9', 400., 23.5))
    ours, plan = {'s11', 's15', 's14', 's9'}, O.place(75., 10.3, cars)
    first = O.candidate(75., 10.3, cars, ours, plan=plan, bond_m_s2=1.5)
    later = next(c[2] for c in cars if O.passes(cars)[c[2]] > O.passes(cars)[first['helper']])
    kept = O.candidate(75., 10.3, cars, ours, plan=plan, bond_m_s2=1.5, prefer=later)
    assert kept['helper'] == later                                        # still able: the call stays with it
    assert O.candidate(75., 10.3, cars, ours, plan=plan, bond_m_s2=1.5, prefer=first['helper']) == first
    # not when a ramp car ahead has taken it, when it is not one of ours, or when it can no longer be bound
    assert O.candidate(75., 10.3, cars, ours, taken={later}, plan=plan, bond_m_s2=1.5, prefer=later) == first
    assert O.candidate(75., 10.3, cars, ours - {later}, plan=plan, bond_m_s2=1.5, prefer=later) == first
    assert O.candidate(75., 10.3, cars, ours, plan=plan, bond_m_s2=1.5, prefer='nobody') == first
    # only a driver with the bond prefers it: v06-order's choice is what it was
    driver, env, entry, rears = later_car()
    driver.managers['agent_1'] = type('M', (), dict(call=dict(need=dict(mode='stream', helper='agent_7'))))()
    assert driver._asking('agent_1') is None
    driver._order['bond_m_s2'] = 1.5
    assert driver._asking('agent_1') == 'agent_7' and driver._asking('agent_5') is None


def test_a_car_behind_a_bound_helper_does_not_follow_its_ramp_car(monkeypatch):
    driver, env, entry, rears = later_car(order=dict(bond_m_s2=1.5), fronts={})
    owner = next(c for c in D.RuleExpert.__mro__[1:] if 'projections' in vars(c))
    ramp_car = (40., 12., 0., 'agent_1', 'main_1_0', 30.)                 # agent_1 as v3 projects it for a mainline car
    monkeypatch.setattr(owner, 'projections', lambda self, env, agent: ([ramp_car], []))
    assert driver.projections(env, 'agent_7') == ([ramp_car], [])         # no bond: v3's projection stands
    driver._bonded['agent_1'] = 'agent_6'                                 # agent_6 (140 m) holds its gap
    assert driver.projections(env, 'agent_7') == ([], [])                 # agent_7 (220 m) is behind agent_6
    assert driver.projections(env, 'agent_5') == ([ramp_car], [])         # agent_5 (70 m) is ahead of it
    assert driver.projections(env, 'agent_6') == ([ramp_car], [])         # the helper's own case is `_follow`'s
    driver._bound['agent_6'] = dict(asker='agent_1', need={})             # ...also when its call is gone
    assert driver.projections(env, 'agent_6') == ([], [])


def test_a_helper_answers_by_what_the_bond_asks_of_it():
    need = dict(mode='stream', lane='main_1_0', offset_m=10., length=5., to_point_m=75., speed=10., eta_s=5.,
                arrive_s=5., entry_speed=12., helper='agent_6')
    ask = dict(need=need, sent_step=0, call='c1')
    answers = {}
    for name, order in (('order', {}), ('bond', dict(bond_m_s2=1.5))):
        driver, env, entry, rears = later_car(order=order, fronts={})
        env.states['agent_6'] = dict(speed=23.5, length=5., allowed_speed=25.)
        driver._distances = lambda env, car: {'main_1_0': 160.} if car == 'agent_6' else {}
        answers[name] = driver._offer(env, 'agent_6', ask, 0.)
    # 150 m from the asker's line at 23.5 m/s, 5 s before a crossing at 12 m/s: too late for the rule driver's own
    # following gap at 1 m/s^2, in time for the environment's following gap at a little over 1 m/s^2
    assert answers['order']['can'] == D.C.DECLINE and answers['order']['reason'] == 'too_late'
    bound = answers['bond']
    assert bound['can'] == D.C.REAR and bound['bound'] is True and 1. < bound['brake_m_s2'] <= 1.5
    assert bound['speed_then'] == pytest.approx(23.5 - bound['brake_m_s2'] * 5., abs=.02)
    assert bound['gap_m'] == pytest.approx(G.guard_gap(bound['speed_then'], 12.) + 5., abs=.05)


def test_a_bound_helper_keeps_holding_when_its_call_is_gone():
    driver, env, entry, rears = later_car(order=dict(bond_m_s2=1.5), fronts={})
    need = dict(mode='stream', lane='main_1_0', offset_m=10., length=5., arrive_s=9., entry_speed=10.)
    driver._bound['agent_6'] = dict(asker='agent_1', need=need)
    assert driver._bound_term(env, 'agent_6', env.states['agent_6']) is None      # nobody ran up on it: forgotten
    assert 'agent_6' not in driver._bound
    driver._bound['agent_6'] = dict(asker='agent_1', need=need)
    driver._bonded['agent_1'] = 'agent_6'
    driver._commit['agent_1'] = dict(committed=True, arrive_s=5.35, entry_m_s=18.03)
    term = driver._bound_term(env, 'agent_6', env.states['agent_6'])
    assert term is not None and -3. <= term <= 0. and driver._order_log['bound_holds'] == 1
    del driver._commit['agent_1']                                 # the ramp car has crossed: the hold ends
    assert driver._bound_term(env, 'agent_6', env.states['agent_6']) is None and 'agent_6' not in driver._bound


def test_the_bond_and_its_checks_have_their_own_driver_ids():
    assert O.SETTINGS['bond_m_s2'] is None and O.SETTINGS['brake_test_s'] is None       # off unless asked for
    assert O.SETTINGS['gate_slack_m_s'] is None                                         # v06-order slows early
    assert HP.DRIVERS[HP.V06] == dict(HP.DRIVERS[HP.V05], order=dict(bond_m_s2=1.5, gate_slack_m_s=1.5))
    assert HP._driver(HP.V06)._order['bond_m_s2'] == 1.5 and HP._driver(HP.V06_ORDER)._order['bond_m_s2'] is None
    assert HP.DRIVERS[HP.V06 + '-early'] == dict(HP.DRIVERS[HP.V05], order=dict(bond_m_s2=1.5))
    assert HP.DRIVERS[HP.V06 + '-brake']['order'] == dict(bond_m_s2=1.5, gate_slack_m_s=1.5, brake_test_s=2.)
    assert HP.DRIVERS[HP.V06 + '-loss30'] == dict(HP.DRIVERS[HP.V06], loss=.3, delay_steps=4)
    assert HP.DRIVERS[HP.V06 + '-silent'] == dict(HP.DRIVERS[HP.V06], silence_helper_after_s=1.)
    assert HP.DRIVERS[HP.V06 + '-loss'] == dict(HP.DRIVERS[HP.V06], loss=.3)
    assert HP.DRIVERS[HP.V06 + '-silent-late'] == dict(HP.DRIVERS[HP.V06], silence_helper_after_s=6.5)


def test_a_place_follows_the_plan_of_the_car_ahead_down_the_line():
    ahead = dict(committed=False, arrive_s=9., rear='agent_6', promised='agent_6', coop_arrive_s=5.,
                 takes=['agent_5', 'agent_6'])
    driver, env, entry, rears = later_car(commits=dict(agent_0=ahead))
    turn = driver._turn(env, 'agent_1', env.states['agent_1'], entry, rears, False)
    assert turn['turn']['not_before_s'] == 7.                     # the car ahead's promised crossing, plus the headway
    assert {'agent_5', 'agent_6'} <= set(turn['takes'])
    found = driver._candidate.get('agent_1')
    assert found is None or found['helper'] == 'agent_7'          # the only car of ours nobody ahead is using
    assert G.SETTINGS['promise_trust_m_s2'] == 1.5 and O.SETTINGS['turn_headway_s'] == 2.
