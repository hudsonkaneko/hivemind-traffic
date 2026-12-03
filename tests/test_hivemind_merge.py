"""The merge into a close line, its pure pieces (traffic/hivemind_merge.py): arithmetic only, no SUMO. The user,
December 3, 2026: "Yes, start it"."""
import math

import pytest

from traffic import hivemind_gaps as G
from traffic import hivemind_merge as M

S = dict(G.SETTINGS, enabled=True, merge=True, short_gap_s=.2, delay_s=.1)     # the close line's table, merge on


def test_the_merge_is_off_in_the_table():
    assert G.SETTINGS['merge'] is False


def test_the_gaps_of_a_place_and_of_its_hole():
    assert M.place_gap(17.5, S) == pytest.approx(6.75)                      # 2.5 + 0.2 s x 17.5 + 0.75
    assert M.hole_gap(17.5, 17.5, 4.8, S) == pytest.approx(18.3)            # a car's length and a place gap each side


def test_the_approach_is_proportional_near_the_place_and_a_steady_braking_beyond():
    inner = S['merge_approach_m_s2'] * S['merge_settle_s'] ** 2             # 1.575 m
    assert M.approach(0., S) == 0.
    assert M.approach(1., S) == pytest.approx(1. / 1.5) and M.approach(-1., S) == pytest.approx(-1. / 1.5)
    assert M.approach(inner - 1e-9, S) == pytest.approx(M.approach(inner + 1e-9, S))     # the two parts meet...
    slope = lambda e: (M.approach(e + 1e-6, S) - M.approach(e - 1e-6, S)) / 2e-6
    assert slope(inner - 1e-3) == pytest.approx(slope(inner + 1e-3), rel=1e-2)           # ...with the same slope
    assert M.approach(10., S) == pytest.approx(math.sqrt(2. * .7 * (10. - inner / 2.)))
    assert M.approach(-10., S) == pytest.approx(-M.approach(10., S))


def test_the_place_term_holds_its_gap_and_brakes_gently():
    want = M.place_gap(17.5, S)
    assert M.place_term(17.5, 17.5, 0., want, S) == pytest.approx(0.)                    # at its place: as the leader
    assert M.place_term(17.5, 17.5, -.5, want, S) == pytest.approx(-.5)                  # ...and as it plans
    assert M.place_term(17.5, 17.5, 0., want + 1., S) == pytest.approx(2. / 1.5)         # a metre back: it gains
    assert M.place_term(17.5, 17.5, 0., want - 10., S) == -S['merge_brake_m_s2']         # never harder than 1 m/s^2
    assert M.place_term(17.5, 17.5, 3., want + 20., S) == S['accel_m_s2']                # nor more than the car can
    assert M.place_term(17.5, 17.5, 0., 18.3, S, want_m=18.3) == pytest.approx(0.)       # the hole's own gap


def test_an_entering_car_is_described_at_the_lines_speed():
    run_up = 4.5 ** 2 / (2. * S['merge_run_up_m_s2'])                       # 8.4375 m lost going from 13 to 17.5 m/s
    position, speed = M.projected(-52., 13., 17.5, S)                       # on its ramp, 52 m before the lane
    assert speed == 17.5 and position == pytest.approx(-52. * 17.5 / 13. - run_up)
    assert M.projected(10., 13., 17.5, S)[0] == pytest.approx(10. - run_up)              # on the lane: the run-up only
    assert M.projected(-52., 18., 17.5, S) == (-52., 18.)                   # already at the line's speed: where it is


def test_the_lane_change_test_uses_the_close_gap_now_and_later():
    ok, checks = M.change_ok(17.5, (6.6, 17.5), (6.8, 17.5), S)
    assert ok and checks['front']['need_m'] == pytest.approx(6.) and checks['rear']['ok']     # 2.5 + 0.2 s x 17.5
    ok, checks = M.change_ok(17.5, (7., 17.3), (6.8, 17.5), S)              # closing on the car ahead
    assert not ok and checks['front']['gap_m'] >= checks['front']['need_m'] > checks['front']['later_m']
    ok, checks = M.change_ok(17.5, None, (6.8, 18.5), S)                    # the car behind is 1 m/s faster
    assert not ok and set(checks) == {'rear'} and checks['rear']['need_m'] == pytest.approx(10.2)


def test_the_place_test_is_only_for_the_agreed_car_behind_and_talking_cars():
    place, talking = dict(rear='r'), {'r', 'f'}
    front = dict(id='f', bumper_gap_m=6.6, relative_speed_m_s=0.)
    rear = dict(id='r', bumper_gap_m=6.8, relative_speed_m_s=0.)
    assert M.place_check(17.5, front, rear, place, talking, S)[0]
    assert M.place_check(17.5, front, None, place, talking, S) is None                   # no car behind
    assert M.place_check(17.5, front, dict(rear, id='x'), place, talking, S) is None     # not the one that agreed
    assert M.place_check(17.5, front, rear, place, {'f'}, S) is None                     # the car behind is silent
    assert M.place_check(17.5, front, rear, place, {'r'}, S) is None                     # the car ahead is silent
    assert M.place_check(17.5, None, rear, place, talking, S) == M.change_ok(17.5, None, (6.8, 17.5), S)
    closing = dict(rear, relative_speed_m_s=1.)
    assert M.place_check(17.5, front, closing, place, talking, S) == \
        M.change_ok(17.5, (6.6, 17.5), (6.8, 18.5), S)


def test_talking_means_fresh_both_ways():
    ages = {('a', 'b'): .1, ('b', 'a'): .1, ('a', 'c'): .1, ('c', 'a'): .5, ('a', 'd'): .1, ('d', 'a'): .1}
    age = lambda listener, sender: ages.get((listener, sender))
    assert M.talking('a', {'a', 'b', 'c', 'e'}, age, S) == {'b'}    # c hears a only stale; d is not ours; e is unheard


def test_a_helper_offers_the_place_at_the_close_gap():
    ghost = dict(time_gap_s=1.5, min_gap_m=2.5, help_brake_m_s2=2., headway_s=1., other=7)
    offer = M.offer_settings(ghost, dict(speed=17.5), S)
    assert offer['other'] == 7 and offer['time_gap_s'] == .2 and offer['help_brake_m_s2'] == 1.
    assert offer['min_gap_m'] == pytest.approx(3.25) and offer['headway_s'] == pytest.approx(.75 / 17.5)


def test_the_bumper_gap_is_along_the_direction_of_travel():
    behind = dict(x=0., y=0., angle=180.)                                   # heading south, as the I-110 lanes run
    assert M.bumper_gap(behind, dict(x=0., y=-10., length=4.8)) == pytest.approx(5.2)
    assert M.bumper_gap(behind, dict(x=3.2, y=-10., length=4.8)) == pytest.approx(5.2)       # a lane over: the same
    assert M.bumper_gap(dict(x=0., y=0., angle=90.), dict(x=10., y=0.)) == pytest.approx(5.2)  # east, usual length
    assert M.bumper_gap(behind, dict(x=0., y=2., length=4.8)) < 0.                           # behind it: negative
