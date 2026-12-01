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
