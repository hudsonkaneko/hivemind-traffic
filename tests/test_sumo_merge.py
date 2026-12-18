"""Merging while moving (traffic/sumo_merge.py, traffic/sumo_link.py LinkBrakeWish): the arithmetic, the two rules
against a fake SUMO, and a slow car on an ending lane beside a faster line of hivemind cars in SUMO itself."""
import os
import subprocess
from types import SimpleNamespace

import pytest

from traffic import sumo_link as K
from traffic import sumo_merge as M

LEFT = M.LEFT
BLOCKED = M.WANTS[LEFT] | M.STRATEGIC | M.BLOCKED_BY_FOLLOWER[LEFT]
WANTS_ONLY = M.WANTS[LEFT] | M.STRATEGIC


# ------------------------------------------------------------------------------------------------ arithmetic
def test_legal_speed_is_sumos_measured_lane_change_rule():
    room = M.PACT['room_m']
    # equal speeds: the follower's time gap x speed (8 m at 0.4 s, 29.5 m at 1.5 s, both at 45 mph, measured)
    assert M.legal_speed(8. + room, 20., .4) == pytest.approx(20., abs=.05)
    assert M.legal_speed(29.5 + room, 19.67, 1.5) == pytest.approx(19.67, abs=.1)
    # a follower at 62 mph behind a car at 37 mph: legal from 104 m (measured)
    assert M.legal_speed(104., 16.5, .4) == pytest.approx(27.7, abs=.3)
    assert M.legal_speed(30. + room, 16.5, .4) == pytest.approx(20., abs=.5)
    # too close even at the asking car's speed: only the time gap counts, and no room is no speed
    assert M.legal_speed(5. + room, 20., .4) == pytest.approx(12.5)
    assert M.legal_speed(room, 20., .4) == 0.
    # more road behind the asking car never lowers it
    speeds = [M.legal_speed(g, 16.5, .4) for g in range(4, 130, 3)]
    assert speeds == sorted(speeds)


def test_a_car_yields_only_if_it_can_be_slow_enough_before_it_is_beside_the_asking_car():
    assert M.can_yield(60., 27.7, 16.5, .4)                   # 62 mph, 60 m behind a car at 37 mph: 2 m/s^2 is enough
    assert not M.can_yield(30., 27.7, 16.5, .4)               # 30 m behind: it would end up beside it, so it goes by
    assert M.can_yield(104., 27.7, 16.5, .4)                  # already legal
    assert M.can_yield(6., 16.5, 16.5, .4)                    # no faster than the asking car: it can drop back
    assert not M.can_yield(100., 20., 0., .4)                 # nobody is slowed to a crawl for a standing car


def test_the_lowest_wish_is_kept():
    env = SimpleNamespace()
    M.wish(env, 'a', 20.)
    M.wish(env, 'a', 18.)
    M.wish(env, 'a', 19.)
    assert env.speed_wishes == {'a': 18.}


def test_eta_is_time_at_the_lanes_limit_after_speeding_up():
    assert M.eta(100., 20., 20., 1.5) == pytest.approx(5.)
    assert M.eta(100., 25., 20., 1.5) == pytest.approx(4.)    # over the limit: at its own speed
    # 10 -> 20 m/s at 1.5 m/s^2 takes 6.67 s and 100 m; then 100 m at 20 m/s
    assert M.eta(200., 10., 20., 1.5) == pytest.approx(10. / 1.5 + 5.)
    assert M.eta(50., 10., 20., 1.5) == pytest.approx((-10. + (100. + 150.) ** .5) / 1.5)
    assert M.eta(30., 0., 20., 0.) == pytest.approx(10.)      # a standing car is ranked at the queue speed


def test_slots_only_move_a_hivemind_car_behind_a_car_from_the_other_road():
    s = M.SLOTS
    hive = {'h1', 'h2', 'h3'}
    # r arrives first from the ramp; h1 0.2 s later on the main road; h2 0.5 s behind h1 in its line
    out = M.slots([(5.0, 100., 'r', 'ramp', 20.), (5.2, 104., 'h1', 'main', 20.), (5.7, 114., 'h2', 'main', 20.)], hive)
    headway = (M.CAR_M + s['min_gap_m']) / 20. + s['regular_gap_s']
    assert out == {'h1': (pytest.approx(5.0 + headway), 'r')}  # h2 follows h1 by car-following, not by a slot
    # behind a hivemind car the slot is the link gap
    out = M.slots([(5.0, 100., 'h3', 'ramp', 20.), (5.2, 104., 'h1', 'main', 20.)], hive)
    assert out['h1'][0] == pytest.approx(5.0 + (M.CAR_M + s['min_gap_m']) / 20. + s['link_gap_s'])
    # a regular car is never given a slot; nor a car at the junction, nor one with room already
    assert M.slots([(5.0, 100., 'h1', 'ramp', 20.), (5.2, 104., 'r', 'main', 20.)], hive) == {}
    assert M.slots([(0.4, 8., 'r', 'ramp', 20.), (0.5, 10., 'h1', 'main', 20.)], hive) == {}
    assert M.slots([(5.0, 100., 'r', 'ramp', 20.), (7.5, 150., 'h1', 'main', 20.)], hive) == {}
    # two cars pushed back in a row keep their order and a slot each
    out = M.slots([(5.0, 100., 'h3', 'ramp', 20.), (5.1, 102., 'h1', 'main', 20.), (5.2, 104., 'h2', 'ramp', 20.)], hive)
    assert out['h1'][1] == 'h3' and out['h2'][1] == 'h1' and out['h2'][0] > out['h1'][0] > 5.0


# ------------------------------------------------------------------------------------------- against a fake SUMO
class _Cars:
    def __init__(self, wants=None, best=None, leaders=None):
        self.wants, self.best, self.leaders = wants or {}, best or {}, leaders or {}
        self.tau, self.sent, self.mode = {}, {}, {}

    def getLaneChangeState(self, car, side):
        return (self.wants.get((car, side), 0), 0)

    def getBestLanes(self, car):
        return self.best.get(car, ())

    def getLeader(self, car, dist):
        return self.leaders.get(car)

    def getTau(self, car):
        return self.tau.get(car, 1.5)

    def setTau(self, car, tau):
        self.tau[car] = tau

    def getSpeedMode(self, car):
        return self.mode.get(car, 31)

    def setSpeedMode(self, car, mode):
        self.mode[car] = mode

    def setSpeed(self, car, speed):
        self.sent[car] = speed


def _road(cars, positions, hive, regular=()):
    """Three lanes e_0..e_2 of 500 m fed by up_0..up_2 (100 m) through junction lanes of 10 m.
    positions: car -> (lane, front bumper position, speed)."""
    lanes = {}
    for i in range(3):
        lanes[f'e_{i}'] = dict(length=500., edge='e')
        lanes[f'up_{i}'] = dict(length=100., edge='up')
        lanes[f':j_{i}'] = dict(length=10., edge=':j')
    graph = SimpleNamespace(lanes=lanes, links={f'up_{i}': [f'e_{i}'] for i in range(3)},
                            bindings={f':j_{i}': (f'up_{i}', f'e_{i}') for i in range(3)})
    states = {car: dict(lane_id=lane, lane_position=pos, speed=speed) for car, (lane, pos, speed) in positions.items()}
    env = SimpleNamespace(conn=SimpleNamespace(vehicle=cars), graph=graph, states=states, time=0.)
    legs = SimpleNamespace(hive=frozenset(hive), all_cars=frozenset(hive) | frozenset(regular))
    return env, legs


def _behind(gap, position=300.):
    return position - M.CAR_M - gap


def test_cars_behind_on_the_wanted_lane_keep_to_the_legal_speed_or_go_by_first():
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {
        'ask': ('e_0', 300., 16.5),
        'far': ('e_1', _behind(70.), 27.7),          # can be slow enough in time: eases off
        'near': ('e_1', _behind(20.), 27.7),         # cannot: goes by first, untouched
        'mid': ('e_1', _behind(45.), 18.),           # already slow enough: takes the link gap, no speed wish
        'human': ('e_1', _behind(55.), 27.7),        # no link
        'beyond': ('e_1', _behind(150.), 27.7),      # out of reach
        'other': ('e_2', _behind(70.), 27.7),        # not the lane it wants
    }, hive=['ask', 'far', 'near', 'mid', 'beyond', 'other'], regular=['human'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    s = pact.s
    assert set(pact.pacts) == {'far', 'near', 'mid'}
    assert pact.pacts['far']['yields'] and pact.pacts['mid']['yields'] and not pact.pacts['near']['yields']
    assert set(env.speed_wishes) == {'far'}
    assert env.speed_wishes['far'] == pytest.approx(27.7 - s['ease_m_s2'] * M.DT)     # eased, never a hard brake
    assert env.speed_wishes['far'] < 27.7
    assert cars.tau == {'mid': s['link_tau_s']} and env.tau_holds == {'mid': s['link_tau_s']}
    assert pact.helping == {'far': 'ask', 'mid': 'ask'} and pact.jobs == {'ask': True}      # the view's role colours
    assert pact.counts['pact_yields'] == 2 and pact.counts['pact_goes_by_first'] == 1
    pact.release()
    assert env.tau_holds == {} and pact.pacts == {}


def test_a_time_gap_the_pact_took_stays_held_long_enough_for_close_following_to_see_it():
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 300., 16.5), 'mid': ('e_1', _behind(45.), 16.5)}, hive=['ask', 'mid'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    assert env.tau_holds == {'mid': pact.s['link_tau_s']}
    cars.wants.clear()                               # the asking car gives up at once
    held = 0
    for k in range(1, 40):
        env.time = k * M.DT
        pact.tick()
        held += 'mid' in env.tau_holds
    assert pact.s['hold_s'] / M.DT - 3 <= held <= 2 * pact.s['hold_s'] / M.DT + 3      # well over 0.5 s, then let go
    assert env.tau_holds == {} and not pact.mine


def test_the_legal_speed_is_the_target_not_the_asking_cars_speed():
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 300., 16.5), 'far': ('e_1', _behind(70.), 27.7)}, hive=['ask', 'far'])
    pact = M.MergePact(env, legs, 1)
    speed = 27.7
    for _ in range(40):                              # the asking car keeps its speed; the car behind obeys each wish
        pact.tick()
        speed = env.speed_wishes.pop('far', speed)
        gap = pact.pacts['far']['gap']
        env.states['far'] = dict(lane_id='e_1', lane_position=_behind(gap), speed=speed)
    tau = pact.pacts['far']['tau']
    assert 16.5 < speed <= M.legal_speed(gap, 16.5, tau) + 1e-6     # a few m/s off, not down to the asking car's speed
    assert gap > tau * speed + speed * (speed - 16.5) / M.PACT['two_root_ab']        # SUMO's rule holds: it may go in


def test_a_car_in_the_junction_before_the_wanted_lane_is_found():
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 30., 16.5), 'up': ('up_1', 60., 24.), 'in': (':j_1', 4., 24.)},
                      hive=['ask', 'up', 'in'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    assert pact.pacts['in']['gap'] == pytest.approx(30. + 10. - 4. - M.CAR_M - (24. - 16.5) * M.DT)
    assert pact.pacts['up']['gap'] == pytest.approx(30. + 10. + 100. - 60. - M.CAR_M - (24. - 16.5) * M.DT)


def test_only_a_car_whose_route_needs_the_lane_asks_and_a_regular_car_only_of_the_all_variant():
    positions = {'ask': ('e_0', 300., 16.5), 'far': ('e_1', _behind(70.), 27.7)}
    # a wish to change lane that is not for the route (say, to go faster) is nobody's business
    cars = _Cars(wants={('ask', LEFT): BLOCKED & ~M.STRATEGIC})
    env, legs = _road(cars, positions, hive=['ask', 'far'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    assert pact.pacts == {} and not env.__dict__.get('speed_wishes')
    # a regular car that asks
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, positions, hive=['far'], regular=['ask'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    assert pact.pacts == {}
    everyone = M.MergePactAll(env, legs, 1)
    everyone.tick()
    assert set(everyone.pacts) == {'far'} and 'far' in env.speed_wishes
    assert cars.tau == {}                            # no link gap towards a car without the link
    # the silent variant counts and commands nothing
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, positions, hive=['ask', 'far'])
    silent = M.MergePactSilent(env, legs, 1)
    silent.tick()
    assert silent.counts['pact_ease_steps'] == 1 and not env.__dict__.get('speed_wishes') and cars.tau == {}


def test_the_lane_beyond_starts_as_soon_as_the_route_needs_two_lanes():
    best = (('e_0', 200., 0., 2, False, ()), ('e_1', 300., 0., 1, False, ()), ('e_2', 5000., 0., 0, True, ()))
    positions = {'ask': ('e_0', 300., 16.5), 'two': ('e_2', _behind(70.), 27.7), 'one': ('e_1', _behind(70.), 27.7)}
    cars = _Cars(wants={('ask', LEFT): WANTS_ONLY}, best={'ask': best})           # free to take the first lane
    env, legs = _road(cars, positions, hive=['ask', 'one', 'two'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    assert set(pact.pacts) == {'two'} and 'two' in env.speed_wishes
    # one lane to go and free to take it: nothing to do
    cars = _Cars(wants={('ask', LEFT): WANTS_ONLY}, best={'ask': (('e_0', 200., 0., 1, False, ()),)})
    env, legs = _road(cars, positions, hive=['ask', 'one', 'two'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    assert pact.pacts == {}


def test_once_the_asking_car_is_in_the_pair_is_sumos():
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 300., 16.5), 'far': ('e_1', _behind(70.), 27.7)}, hive=['ask', 'far'])
    pact = M.MergePact(env, legs, 1)
    pact.tick()
    assert 'far' in env.speed_wishes
    env.speed_wishes.clear()
    cars.wants.clear()
    env.states['ask'] = dict(lane_id='e_1', lane_position=301.6, speed=16.5)
    pact.tick()
    assert not env.speed_wishes


def test_a_car_that_yields_and_still_ends_up_beside_the_asking_car_goes_by_after_all():
    """Seen at the I-10 lane drop (seeds 1 and 2 of the fixed build's check, its last three full stops): SUMO slowed
    the asking car, to let the car behind go by, while that car eased off to let it in. They slowed side by side
    until both stood, and the hivemind cars behind them queued."""
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 300., 16.5), 'far': ('e_1', _behind(70.), 27.7)}, hive=['ask', 'far'])
    pact = M.MergePactDropBack(env, legs, 1)
    pact.tick()
    assert pact.pacts['far']['yields'] and 'far' in env.speed_wishes
    # the asking car has been slowed to 10 m/s; the yielding car is down to 12 m/s and 2 m short of beside it
    env.states['ask']['speed'] = 10.
    env.states['far'].update(lane_position=_behind(2.), speed=12.)
    env.speed_wishes.clear()
    _ticks(pact, env, 3)                                      # the next decision: beside it, but only just
    assert pact.pacts['far']['yields'] and pact.counts['pact_yields_given_up'] == 0
    for _ in range(int(pact.s['beside_s'] / M.DT) + 3):      # ...and still beside it and faster a second later
        env.states['far'].update(lane_position=_behind(2.), speed=12.)
        env.speed_wishes.clear()
        _ticks(pact, env, 1)
    assert pact.pacts['far']['yields'] is False and pact.counts['pact_yields_given_up'] == 1
    assert 'far' not in env.speed_wishes and pact.helping == {}
    # beside it but the slower of the two: it is dropping back already, and goes on
    env.states['far'].update(lane_position=_behind(2.), speed=9.)
    _ticks(pact, env, 3)
    assert pact.pacts['far']['yields'] and env.speed_wishes['far'] < 9.
    assert pact.counts['pact_yields_given_up'] == 1


def _ticks(pact, env, n):
    for _ in range(n):
        env.time = round(env.time + M.DT, 1)
        pact.tick()


def test_an_asking_car_paced_by_a_regular_car_drops_back_behind_it_and_then_follows_it():
    """Seen in the view: a regular car beside the asking car at its speed for 75 s; the asking car stood at the
    end of its lane. Only hivemind cars can be made to yield, so the asking car lets the regular car go by."""
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 300., 25.), 'pacer': ('e_1', 295., 24.6)}, hive=['ask'], regular=['pacer'])
    pact = M.MergePactDropBack(env, legs, 1)
    s = pact.s
    pact.tick()
    assert 'ask' not in env.__dict__.get('speed_wishes', {}) and not pact.back        # not at once: it may pass
    _ticks(pact, env, int(s['back_after_s'] / M.DT) + 3)
    assert pact.back['ask']['speed'] == pytest.approx(24.6 - s['back_dv_m_s'])
    assert env.speed_wishes['ask'] == pytest.approx(25. - s['back_ease_m_s2'] * M.DT)    # eased, never a hard brake
    assert pact.counts['pact_drops_back'] == 1
    # the regular car is past, a following distance ahead: no faster than it, until SUMO lets the asking car in
    env.states['ask']['speed'] = 26.
    env.states['pacer']['lane_position'] = 300. + M.CAR_M + cars.getTau('ask') * 24.6 + s['room_m'] + 5.
    env.speed_wishes.clear()
    _ticks(pact, env, 3)
    assert pact.back['ask']['speed'] == pytest.approx(24.6)
    assert env.speed_wishes['ask'] == pytest.approx(26. - s['back_ease_m_s2'] * M.DT)
    # ...and once SUMO no longer calls it blocked the pact lets go
    cars.wants.clear()
    env.speed_wishes.clear()
    _ticks(pact, env, int(s['hold_s'] / M.DT) + 4)
    env.speed_wishes.clear()                                  # (the link clears the wishes every step)
    _ticks(pact, env, 1)
    assert not pact.back and not pact.blocked and 'ask' not in env.speed_wishes


def test_it_does_not_drop_back_for_a_hivemind_car_that_makes_the_room_or_in_a_queue():
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 300., 16.5), 'mid': ('e_1', _behind(30.), 16.5)}, hive=['ask', 'mid'])
    pact = M.MergePactDropBack(env, legs, 1)
    _ticks(pact, env, 40)
    assert pact.pacts['mid']['yields'] and not pact.back
    cars = _Cars(wants={('ask', LEFT): BLOCKED})                         # a queue: the order is SUMO's
    env, legs = _road(cars, {'ask': ('e_0', 300., 5.), 'pacer': ('e_1', 297., 5.)}, hive=['ask'], regular=['pacer'])
    pact = M.MergePactDropBack(env, legs, 1)
    _ticks(pact, env, 40)
    assert 'ask' not in env.__dict__.get('speed_wishes', {})
    # near the lane's end (SUMO calls the change urgent) it does not ease off for the regular car either: SUMO
    # slows that car for it, and both easing off for each other ended with both standing
    cars = _Cars(wants={('ask', LEFT): BLOCKED | M.URGENT})
    env, legs = _road(cars, {'ask': ('e_0', 300., 25.), 'pacer': ('e_1', 295., 24.6)}, hive=['ask'], regular=['pacer'])
    pact = M.MergePactDropBack(env, legs, 1)
    _ticks(pact, env, 40)
    assert not pact.back and 'ask' not in env.__dict__.get('speed_wishes', {})


def test_a_regular_car_that_asks_is_given_more_road_than_sumos_rule():
    """A regular driver in the sandbox may want up to 1 / 0.8 of SUMO's gap (lcAssertive 0.8 to 1.3): at SUMO's own
    figure the hivemind car held back from 75 m away and the regular car still stood at the end of its lane."""
    def wish_of(asker_is_regular):
        cars = _Cars(wants={('ask', LEFT): BLOCKED})
        env, legs = _road(cars, {'ask': ('e_0', 300., 16.5), 'far': ('e_1', _behind(70.), 22.)},
                          hive=['far'] if asker_is_regular else ['far', 'ask'], regular=['ask'] if asker_is_regular else [])
        pact = M.MergePactDropBack(env, legs, 1)
        cars.tau['far'] = 1.5
        pact.s['hold_m'] = 0.                                # no link gap in either case: only the margin differs
        pact.s['ease_m_s2'] = 50.                            # ...and show the target, not the easing
        pact.tick()
        return env.speed_wishes.get('far'), pact.s
    regular, s = wish_of(True)
    linked, _ = wish_of(False)
    gap = 70. + (16.5 - 22.) * M.DT                           # one step nearer by the time the wish is made
    assert regular == pytest.approx(M.legal_speed(gap / s['regular_margin'], 16.5, 1.5, s))
    assert linked == pytest.approx(M.legal_speed(gap, 16.5, 1.5, s)) and regular < linked


def test_a_car_that_yields_close_behind_the_asking_car_goes_no_faster_than_it():
    """The legal speed is the edge of SUMO's rule. A car that keeps to it while something else still blocks the
    asking car closes on it until the room is the least SUMO takes; when SUMO then slows the asking car for the end
    of its lane, the edge falls faster than the car behind may ease off (the two hivemind cars that stood at the
    I-10 lane end: 22 m apart, the one behind 3 mph faster). The candidate's car keeps the room it has."""
    def after(cls, asker_speed=18.5, gap=22., speed=19.9, secs=10.):
        cars = _Cars(wants={('ask', LEFT): BLOCKED})
        env, legs = _road(cars, {'ask': ('e_0', 300., asker_speed), 'mate': ('e_1', _behind(gap), speed)},
                          hive=['ask', 'mate'])
        pact = cls(env, legs, 1)
        for _ in range(int(secs / M.DT)):            # the asking car stays blocked and keeps its speed
            pact.tick()
            speed = M.wishes_of(env).pop('mate', speed)
            gap = pact.pacts['mate']['gap']
            env.states['mate'] = dict(lane_id='e_1', lane_position=_behind(gap), speed=speed)
        return speed, gap, pact
    s = M.PACT
    least = s['link_tau_s'] * 18.5 + s['room_m']                                   # 10.9 m
    speed, gap, pact = after(M.MergePactAhead)
    assert pact.pacts['mate']['yields'] and pact.pacts['mate']['tau'] == s['link_tau_s']
    assert gap < least + 4. and speed > 18.5 and pact.counts['pact_pace_steps'] == 0       # on the edge, still closing
    speed, gap, pact = after(M.MergePactPace)
    assert speed == pytest.approx(18.5) and gap > 21. and pact.counts['pact_pace_steps'] > 0   # the room is kept
    assert gap - s['room_m'] > 2. * s['link_tau_s'] * 18.5                         # twice what SUMO's rule takes
    # ...only near the asking car (a car far behind keeps to the legal speed, a few mph off, as in release v8)
    far, near = after(M.MergePactPace, gap=100., speed=27.7, secs=1.), after(M.MergePactAhead, gap=100., speed=27.7, secs=1.)
    assert far[:2] == near[:2] and far[2].counts['pact_pace_steps'] == 0
    # ...and not behind a car in a queue: there the legal speed alone holds
    slow, same = after(M.MergePactPace, asker_speed=5., speed=12., gap=40., secs=3.), \
        after(M.MergePactAhead, asker_speed=5., speed=12., gap=40., secs=3.)
    assert slow[:2] == same[:2] and slow[0] > 5. and slow[2].counts['pact_pace_steps'] == 0


def test_the_legal_speed_is_worked_out_with_the_braking_figure_sumo_has_for_the_car():
    """SUMO's IDM works 2 x sqrt(accel x decel) out once, when a driver type is made; a hivemind car is made with a
    regular driver's draw and set to the AV type's values afterwards, so SUMO's rule for the road behind an asking
    car still has the draw's figure. Release v8's pact takes the AV type's for every car; the candidate takes the
    car's own, from the type it was made with."""
    def wish_of(cls, made=None):
        cars = _Cars(wants={('ask', LEFT): BLOCKED})
        env, legs = _road(cars, {'ask': ('e_0', 300., 16.5), 'far': ('e_1', _behind(70.), 22.)}, hive=['ask', 'far'])
        if made:
            cars.getTypeID = lambda car: f'careful.{car}@{car}'                    # the made type, '@', the car
            env.conn.vehicletype = SimpleNamespace(getAccel=lambda kind: made[kind][0], getDecel=lambda kind: made[kind][1])
        pact = cls(env, legs, 1)
        pact.s['ease_m_s2'] = 50.                            # show the target, not the easing
        pact.tick()
        return M.wishes_of(env).get('far'), pact
    gap, tau = 70. + (16.5 - 22.) * M.DT, 1.5                # too far back for the link gap: its own time gap
    av = M.legal_speed(gap, 16.5, tau)
    assert M.PACT['own_k'] is False and M.PACT['two_root_ab'] == pytest.approx(2. * 3. ** .5)
    wish, pact = wish_of(M.MergePactAhead, made={'careful.far': (1.2, 1.8)})
    assert pact.pacts['far']['tau'] == tau
    assert wish == pytest.approx(av) and not pact.k_of                             # release v8's figure: the AV type's
    wish, pact = wish_of(M.MergePactOwn, made={'careful.far': (1.2, 1.8)})
    k = 2. * (1.2 * 1.8) ** .5
    assert wish == pytest.approx(M.legal_speed(gap, 16.5, tau, k=k)) and wish < av - .3     # the car's own: slower
    assert pact.k_of == {'far': pytest.approx(k)} and pact.counts['pact_own_k_found'] == 1
    assert gap - M.PACT['room_m'] >= tau * wish + wish * (wish - 16.5) / k - 1e-6            # SUMO's rule for THIS car
    wish, _ = wish_of(M.MergePactOwn, made={'careful.far': (2.0, 3.5)})
    assert wish is None                                      # a car made to brake hard is slow enough already
    wish, pact = wish_of(M.MergePactOwn)                      # no type to be found: the AV type's figure
    assert wish == pytest.approx(av) and pact.k_of == {'far': None} and pact.counts['pact_own_k_unknown'] == 1


def _funnel(cars, positions, hive, regular=()):
    """A road of three lanes that runs out: a (150 m; a_0 and a_1 lead into b_0, a_2 into b_1), b (80 m), c (35 m).
    c_0 leads to an exit of 100 m and nowhere on, c_1 to 2 km of road. `far` is a road of three lanes elsewhere."""
    lanes = {}
    for edge, n, length in (('a', 3, 150.), ('b', 2, 80.), ('c', 2, 35.), ('exit', 1, 100.), ('on', 1, 2000.),
                            ('far', 3, 500.)):
        for i in range(n):
            lanes[f'{edge}_{i}'] = dict(length=length, edge=edge, index=i, internal=False)
    links = dict({lane: [] for lane in lanes}, a_0=['b_0'], a_1=['b_0'], a_2=['b_1'], b_0=['c_0'], b_1=['c_1'],
                 c_0=['exit_0'], c_1=['on_0'])
    graph = SimpleNamespace(lanes=lanes, links=links, bindings={})
    states = {car: dict(lane_id=lane, lane_position=pos, speed=speed) for car, (lane, pos, speed) in positions.items()}
    env = SimpleNamespace(conn=SimpleNamespace(vehicle=cars), graph=graph, states=states, time=0.)
    legs = SimpleNamespace(hive=frozenset(hive), all_cars=frozenset(hive) | frozenset(regular))
    return env, legs


def test_a_lane_that_leads_nowhere_beside_one_that_goes_on_is_found_once_at_its_last_stretch():
    env, legs = _funnel(_Cars(), {}, hive=[])
    assert M.lane_ends(env.graph) == {'c_0': 'c_1'}          # not b_0 or a_0, which lead into it; not `far` or the exit
    assert M.MergePactAll(env, legs, 1).early == set()        # release v8 does not look for them
    assert M.MergePactAhead(env, legs, 1).early == {'a', 'b', 'c'}
    assert M.MergePact(env, legs, 1, dict(early_m=100.)).early == {'b', 'c'}     # roads that END within 100 m of it


def test_before_a_lane_that_ends_a_car_asks_for_every_lane_its_route_needs_while_sumo_says_nothing():
    """What SUMO's lane-change state leaves out during the first of two lane changes, the route says."""
    two_to_go = (('a_0', 150., 0., 2, False, ()), ('a_1', 150., 0., 1, False, ()), ('a_2', 5000., 0., 0, True, ()))
    positions = {'ask': ('a_0', 60., 17.), 'one': ('a_1', _behind(30., 60.), 24.), 'two': ('a_2', _behind(35., 60.), 24.5)}
    cars = _Cars(best={'ask': two_to_go})                    # no wish in SUMO's state at all
    env, legs = _funnel(cars, positions, hive=['ask', 'one', 'two'])
    release = M.MergePactAll(env, legs, 1)
    release.tick()
    assert release.pacts == {} and not env.__dict__.get('speed_wishes')
    ahead = M.MergePactAhead(env, legs, 1)
    ahead.tick()
    assert set(ahead.pacts) == {'one', 'two'} and ahead.counts['pact_asks_ahead_of_time'] == 1
    assert all(pact['asker'] == 'ask' for pact in ahead.pacts.values())
    # a regular car is asked for as well (the pact is release v8's for everyone, with its room for a regular car)
    env, legs = _funnel(_Cars(best={'ask': two_to_go}), positions, hive=['one', 'two'], regular=['ask'])
    ahead = M.MergePactAhead(env, legs, 1)
    assert ahead.s['for_regular'] and ahead.s['regular_margin'] == M.CORRECTIONS['regular_margin']
    ahead.tick()
    assert set(ahead.pacts) == {'one', 'two'}
    # a car whose route goes on in its own lane asks nothing
    stays = (('a_2', 5000., 0., 0, True, ()),)
    env, legs = _funnel(_Cars(best={'ask': stays}), dict(positions, ask=('a_2', 60., 17.)), hive=['ask', 'one', 'two'])
    ahead = M.MergePactAhead(env, legs, 1)
    ahead.tick()
    assert ahead.pacts == {} and ahead.counts['pact_asks_ahead_of_time'] == 0
    # ...and on a road that is not before such a lane SUMO's state is the only guide, as in release v8
    elsewhere = (('far_0', 500., 0., 2, False, ()), ('far_1', 500., 0., 1, False, ()), ('far_2', 5000., 0., 0, True, ()))
    positions = {'ask': ('far_0', 60., 17.), 'one': ('far_1', _behind(30., 60.), 24.), 'two': ('far_2', _behind(35., 60.), 24.5)}
    env, legs = _funnel(_Cars(best={'ask': elsewhere}), positions, hive=['ask', 'one', 'two'])
    ahead = M.MergePactAhead(env, legs, 1)
    ahead.tick()
    assert ahead.pacts == {}
    cars = _Cars(wants={('ask', LEFT): WANTS_ONLY}, best={'ask': elsewhere})
    env, legs = _funnel(cars, positions, hive=['ask', 'one', 'two'])
    ahead = M.MergePactAhead(env, legs, 1)
    ahead.tick()
    assert set(ahead.pacts) == {'two'}                       # free to take the first lane: only the one beyond


def test_the_link_sends_the_lowest_wish_and_never_a_higher_speed():
    cars = _Cars()
    states = {'h': dict(speed=20., lane_id='e_0', lane_position=50.), 'up': dict(speed=20., lane_id='e_0', lane_position=250.),
              'r': dict(speed=20., lane_id='e_1', lane_position=50.)}
    env = SimpleNamespace(conn=SimpleNamespace(vehicle=cars), states=states, time=0.)
    legs = SimpleNamespace(hive=frozenset(['h', 'up']))
    link = K.LinkBrakeWish(env, legs, 1)
    M.wish(env, 'h', 19.9)
    M.wish(env, 'h', 19.8)
    M.wish(env, 'up', 25.)                           # would be a command to speed up: dropped
    M.wish(env, 'r', 10.)                            # not a hivemind car: no link to send it over
    link.tick()
    assert cars.sent == {'h': 19.8} and link.counts['wish_steps'] == 1
    assert cars.mode['h'] & 1 and not cars.mode['h'] & K.MAX_DECEL_BIT          # SUMO's safe speed stays on
    assert env.speed_wishes == {}
    # the wish ends: the braking is wound down over the next steps, then the car is SUMO's alone again
    for _ in range(10):
        link.tick()
        assert cars.sent['h'] == -1 or 19.8 <= cars.sent['h'] < 20.
    assert cars.sent['h'] == -1 and cars.mode['h'] == 31 and not link.held


def _after_one_step_of_emergency_braking(layer, braking=9., speed=12.):
    """A hivemind car 8 m behind a hivemind leader that brakes at `braking` for one step and is then gone (it took
    the zipper, it changed lane). (the follower's speed each step, the braking it was sent each step.)"""
    cars = _Cars(leaders={'h': ('lead', 8.)})
    states = {'h': dict(speed=speed, lane_id='e_0', lane_position=50.),
              'lead': dict(speed=speed, lane_id='e_0', lane_position=62.8)}
    env = SimpleNamespace(conn=SimpleNamespace(vehicle=cars), states=states, time=0.)
    link = layer(env, SimpleNamespace(hive=frozenset(['h', 'lead'])), 1)
    link.tick()                                              # the link has both cars' speeds
    states['lead']['speed'] -= braking * M.DT
    speeds, sent, last = [], [], None
    for k in range(40):
        cars.sent.pop('h', None)
        link.tick()
        was = states['h']['speed']
        last = cars.sent.get('h', last)
        if cars.sent.get('h', -1) >= 0:
            states['h']['speed'] = cars.sent['h']            # SUMO does as told (its own speed would be higher)
        speeds.append(states['h']['speed'])
        sent.append((states['h']['speed'] - was) / M.DT)
        if k == 0:
            cars.leaders.clear()                             # the leader is out of its lane
    assert last == -1 and not link.held                      # handed back to SUMO in the end
    return speeds, sent


def test_a_let_off_after_copied_emergency_braking_does_not_stand_the_car():
    """Seen in the first check of v8's fixes (seed 1, t=643 and t=1017): a leader braked at SUMO's 9 m/s^2 for a
    step at a zipper, the follower copied it, and v7's let-off at 4 m/s^3 braked it for 2 s more, to a halt on an
    open road. The candidate's link takes at most `let_off_dv` off in a let-off; v7's and v8's are as they were."""
    speeds, sent = _after_one_step_of_emergency_braking(K.LinkBrakeEase)
    assert sent[0] == pytest.approx(-9.) and min(speeds) < 3.          # v7: 12 m/s -> under 7 mph
    assert sum(1 for a in sent[1:] if a < 0.) >= 20                    # ...over 2 s of let-off
    speeds, sent = _after_one_step_of_emergency_braking(K.LinkBrakeWishShort)
    dv = K.LinkBrakeWishShort.SETTINGS['let_off_dv']
    assert sent[0] == pytest.approx(-9.)                               # the copy itself is unchanged
    assert speeds[0] - min(speeds) <= dv + 1e-6 and min(speeds) > 9.   # the let-off: at most 1.5 m/s more
    assert sum(1 for a in sent[1:] if a < 0.) <= 4
    steps = [b - a for a, b in zip(sent[1:4], sent[2:5])]              # one rate for all of it
    assert steps[0] == pytest.approx(steps[1])
    # braking that v7's rate lets off within the bound is let off exactly as in v7
    for braking in (2., 3.4):
        assert _after_one_step_of_emergency_braking(K.LinkBrakeWishShort, braking) == \
            _after_one_step_of_emergency_braking(K.LinkBrakeEase, braking)
    assert _after_one_step_of_emergency_braking(K.LinkBrakeWish) == _after_one_step_of_emergency_braking(K.LinkBrakeEase)


def test_release_v8_is_without_the_corrections_and_the_candidate_arm_swaps_three_layers():
    """Release v8's classes are as its 2,000-car check ran them; the corrections are classes of their own, in an arm
    of their own (av-v8-next), so that the two run on identical traffic."""
    from experiments import sumo_sweep as S
    assert (M.PACT['back_after_s'], M.PACT['beside_s'], M.PACT['regular_margin']) == (None, None, 1.)
    assert not M.ZipperSlots.same_road and 'let_off_dv' not in K.LinkBrakeWish.SETTINGS
    assert (M.MergePactAll.name, M.ZipperSlots.name, K.LinkBrakeWish.name) == (
        'sumo-merge-pact-all-v03', 'sumo-zipper-slots-v01', 'sumo-link-brake-wish-v01')
    assert (M.MergePactDropBack.name, M.ZipperSlotsLanes.name, K.LinkBrakeWishShort.name) == (
        'sumo-merge-pact-all-v04', 'sumo-zipper-slots-v02', 'sumo-link-brake-wish-v02')
    assert S.ARMS[S.V8_NEXT] == (S.ARMS[S.V8].replace(':MergePactAll+', ':MergePactDropBack+')
                                 .replace(':ZipperSlots+', ':ZipperSlotsLanes+')
                                 .replace(':LinkBrakeWish+', ':LinkBrakeWishShort+'))
    assert S.V8_NEXT not in S.RELEASE_ARMS
    # ...and so are the two candidates that thirty seeds led to: release v8 with one layer swapped, each
    assert (M.PACT['early_m'], M.ROOM, M.AHEAD) == (None, dict(regular_margin=1.3), dict(regular_margin=1.3, early_m=300.))
    assert S.ARMS[S.V8_ROOM] == S.ARMS[S.V8].replace(':MergePactAll+', ':MergePactRoom+')
    assert S.ARMS[S.V8_AHEAD] == S.ARMS[S.V8].replace(':MergePactAll+', ':MergePactAhead+')
    assert not {S.V8_ROOM, S.V8_AHEAD} & set(S.RELEASE_ARMS)
    assert (M.MergePactRoom.name, M.MergePactAhead.name) == ('sumo-merge-pact-room-v01', 'sumo-merge-pact-ahead-v01')
    # ...and the two after them: the same with each car's own braking figure in the legal speed, or with a car that
    # yields close behind the asking car no faster than it
    assert M.OWN == dict(M.AHEAD, own_k=True) and M.PACT['pace_m'] is None and M.PACE == dict(M.AHEAD, pace_m=M.PACT['hold_m'])
    assert S.ARMS[S.V8_OWN] == S.ARMS[S.V8].replace(':MergePactAll+', ':MergePactOwn+')
    assert S.ARMS[S.V8_PACE] == S.ARMS[S.V8].replace(':MergePactAll+', ':MergePactPace+')
    assert not {S.V8_OWN, S.V8_PACE} & set(S.RELEASE_ARMS)
    assert (M.MergePactOwn.name, M.MergePactPace.name) == ('sumo-merge-pact-own-v01', 'sumo-merge-pact-pace-v01')
    assert M.OWN_PACE == dict(M.OWN, pace_m=M.PACT['hold_m']) and S.V8_OWN_PACE not in S.RELEASE_ARMS
    assert S.ARMS[S.V8_OWN_PACE] == S.ARMS[S.V8].replace(':MergePactAll+', ':MergePactOwnPace+')
    # the pact of release v8 does not drop back where the candidate's does (the test above)
    cars = _Cars(wants={('ask', LEFT): BLOCKED})
    env, legs = _road(cars, {'ask': ('e_0', 300., 25.), 'pacer': ('e_1', 295., 24.6)}, hive=['ask'], regular=['pacer'])
    for cls, drops in ((M.MergePactAll, False), (M.MergePactDropBack, True)):
        env.__dict__.pop('speed_wishes', None)
        pact = cls(env, legs, 1)
        assert pact.s['for_regular'] and (pact.s['back_after_s'] is not None) == drops
        _ticks(pact, env, 40)
        assert bool(pact.back) == drops


def test_zipper_slots_ease_the_line_car_that_would_arrive_too_soon():
    lanes = {'main_0': dict(length=300., edge='main', internal=False), 'ramp_0': dict(length=300., edge='ramp', internal=False),
             ':z_0': dict(length=10., edge=':z', internal=True), ':z_1': dict(length=10., edge=':z', internal=True),
             'out_0': dict(length=500., edge='out', internal=False)}
    graph = SimpleNamespace(lanes=lanes, links={'main_0': ['out_0'], 'ramp_0': ['out_0']},
                            bindings={':z_0': ('main_0', 'out_0'), ':z_1': ('ramp_0', 'out_0')})
    merges = M.merges_of(graph)
    if not merges:
        pytest.skip('the fake graph is not what traffic.sumo_zipper reads')
    cars = _Cars()
    cars.getRoute = lambda car: ('main', 'out')
    cars.getRouteIndex = lambda car: 0
    states = {'r': dict(lane_id='ramp_0', lane_position=200., speed=20.),       # arrives first
              'h': dict(lane_id='main_0', lane_position=196., speed=20.)}       # 0.2 s later, in a line
    env = SimpleNamespace(conn=SimpleNamespace(vehicle=cars, lane=SimpleNamespace(getMaxSpeed=lambda lane: 20.)),
                          graph=graph, states=states, time=0.)
    legs = SimpleNamespace(hive=frozenset(['h']))
    zipper = M.ZipperSlots(env, legs, 1)
    zipper.tick()
    assert zipper.helping == {'h': 'r'}
    assert env.speed_wishes == {'h': pytest.approx(20. - M.SLOTS['ease_m_s2'] * M.DT)}
    assert zipper.counts['slots_made'] == 1


def test_two_lanes_of_one_road_that_zip_together_get_slots_too():
    """The west join of the sandbox network: lanes 1 and 2 of one road zip into one lane (SUMO link state Z).
    A pair of one road with a minor link is a lane that ends: the pact's, not a zipper."""
    lanes = {f'a_{i}': dict(length=300., edge='a', internal=False) for i in range(4)}
    lanes.update({'out_0': dict(length=500., edge='out', internal=False), 'out_1': dict(length=500., edge='out', internal=False),
                  ':z_0': dict(length=10., edge=':z', internal=True), ':z_1': dict(length=10., edge=':z', internal=True),
                  ':z_2': dict(length=10., edge=':z', internal=True), ':z_3': dict(length=10., edge=':z', internal=True)})
    graph = SimpleNamespace(lanes=lanes, links={'a_0': ['out_0'], 'a_1': ['out_0'], 'a_2': ['out_1'], 'a_3': ['out_1']},
                            bindings={':z_0': ('a_0', 'out_0'), ':z_1': ('a_1', 'out_0'),
                                      ':z_2': ('a_2', 'out_1'), ':z_3': ('a_3', 'out_1')})
    state = {'a_0': 'm', 'a_1': 'M', 'a_2': 'Z', 'a_3': 'Z'}
    lane_api = SimpleNamespace(getMaxSpeed=lambda lane: 20.,
                               getLinks=lambda lane: [(graph.links[lane][0], True, True, True, '', state[lane], 's', 10.)])
    assert M.merges_of(graph) == {}                                    # not a merge of two roads
    assert M.same_road_zippers(graph, lane_api) == {'out_1': ['a_2', 'a_3']}
    assert M.same_road_zippers(graph, None) == {}                      # no SUMO to ask: none, not an error
    cars = _Cars()
    cars.getRoute = lambda car: ('a', 'out')
    cars.getRouteIndex = lambda car: 0
    states = {'r': dict(lane_id='a_3', lane_position=200., speed=20.),       # arrives first
              'h': dict(lane_id='a_2', lane_position=196., speed=20.),       # 0.2 s later, beside it
              'x': dict(lane_id='a_0', lane_position=196., speed=20.)}       # on the lane that ends: not a zipper
    env = SimpleNamespace(conn=SimpleNamespace(vehicle=cars, lane=lane_api), graph=graph, states=states, time=0.)
    zipper = M.ZipperSlotsLanes(env, SimpleNamespace(hive=frozenset(['h', 'x'])), 1)
    zipper.tick()
    assert zipper.helping == {'h': 'r'}
    assert env.speed_wishes == {'h': pytest.approx(20. - M.SLOTS['ease_m_s2'] * M.DT)}


# ------------------------------------------------------------------------------------------------ in SUMO itself
AV = ('carFollowModel="IDM" length="4.8" minGap="2.5" accel="1.5" decel="2.0" emergencyDecel="9" sigma="0" '
      'speedFactor="1" speedDev="0" actionStepLength="0.1" lcSpeedGain="0.5" lcAssertive="1.0"')


def _lane_drop(tmp, pact, spacing_m=40., stream=27., merger=16.5, secs=90):
    """A two-lane road whose right lane ends after 260 m. On it one car at 37 mph; beside and behind it a line of
    hivemind cars at 60 mph and the 0.4 s link gap, `spacing_m` apart. Returns what happened to them."""
    sumo = pytest.importorskip('sumo')
    libsumo = pytest.importorskip('libsumo')
    bin_ = os.path.join(sumo.SUMO_HOME, 'bin')
    (tmp / 'n.nod.xml').write_text('<nodes><node id="A" x="0" y="0"/><node id="B" x="860" y="0"/>'
                                   '<node id="C" x="1860" y="0"/></nodes>')
    (tmp / 'e.edg.xml').write_text('<edges><edge id="a" from="A" to="B" numLanes="2" speed="29.06"/>'
                                   '<edge id="b" from="B" to="C" numLanes="1" speed="29.06"/></edges>')
    (tmp / 'c.con.xml').write_text('<connections><connection from="a" to="b" fromLane="1" toLane="0"/></connections>')
    subprocess.run([os.path.join(bin_, 'netconvert'), '-n', str(tmp / 'n.nod.xml'), '-e', str(tmp / 'e.edg.xml'),
                    '-x', str(tmp / 'c.con.xml'), '-o', str(tmp / 'net.xml'), '--no-turnarounds', 'true'],
                   check=True, capture_output=True)
    cars = [('merger', 'slow', 0, 600., merger)]
    cars += [(f's{i}', 'line', 1, 660. - i * spacing_m, stream) for i in range(40) if 660. - i * spacing_m > 5.]
    rows = ''.join(f'<vehicle id="{c}" type="{t}" route="r" depart="0" departLane="{lane}" departPos="{pos:.1f}" '
                   f'departSpeed="{v}"/>\n' for c, t, lane, pos, v in sorted(cars, key=lambda car: -car[3]))
    (tmp / 'r.rou.xml').write_text(f'<routes><vType id="line" {AV} tau="0.4" maxSpeed="{stream * 1.06}"/>'
                                   f'<vType id="slow" {AV} tau="1.5" maxSpeed="{merger * 1.06}"/>'
                                   f'<route id="r" edges="a b"/>\n{rows}</routes>')
    libsumo.start([os.path.join(bin_, 'sumo'), '-n', str(tmp / 'net.xml'), '-r', str(tmp / 'r.rou.xml'),
                   '--step-length', '0.1', '--no-step-log', '--no-warnings', '--duration-log.disable',
                   '--time-to-teleport', '-1', '--collision.action', 'warn', '--lanechange.duration', '3.0'])
    try:
        v = libsumo.vehicle
        libsumo.simulationStep()
        ids = list(v.getIDList())
        assert len(ids) == len(cars)
        lanes = {lane: dict(length=libsumo.lane.getLength(lane), edge=libsumo.lane.getEdgeID(lane))
                 for lane in libsumo.lane.getIDList()}
        graph = SimpleNamespace(lanes=lanes, links={'a_0': [], 'a_1': ['b_0'], 'b_0': []}, bindings={})
        env = SimpleNamespace(conn=libsumo, graph=graph, states={}, time=0.)
        legs = SimpleNamespace(hive=frozenset(ids), all_cars=frozenset(ids))
        if pact == 'next':                                   # the candidate's classes (arm av-v8-next)
            layers = [M.MergePactDropBack(env, legs, 1), K.LinkBrakeWishShort(env, legs, 1)]
        elif pact:
            layers = [M.MergePact(env, legs, 1), K.LinkBrakeWish(env, legs, 1)]
        else:
            layers = [K.LinkBrakeEase(env, legs, 1)]
        slowest, hardest, moved_at, moved_speed, crashes = {}, 0., None, None, 0
        before = {}
        for k in range(secs * 10):
            libsumo.simulationStep()
            env.time = (k + 1) * .1
            env.states = {c: dict(speed=v.getSpeed(c), lane_id=v.getLaneID(c), lane_position=v.getLanePosition(c))
                          for c in v.getIDList()}
            crashes += libsumo.simulation.getCollidingVehiclesNumber()
            for layer in layers:
                layer.tick()
            for c, st in env.states.items():
                slowest[c] = min(slowest.get(c, 99.), st['speed'])
                if c in before and c != 'merger':
                    hardest = min(hardest, (st['speed'] - before[c]) / .1)
            before = {c: st['speed'] for c, st in env.states.items()}
            me = env.states.get('merger')
            if me and moved_at is None and me['lane_id'] != 'a_0':
                moved_at, moved_speed = env.time, me['speed']
            if me is None:
                break
        return SimpleNamespace(moved_at=moved_at, moved_speed=moved_speed, merger_slowest=slowest['merger'],
                               stopped=sorted(c for c, low in slowest.items() if low < .3),
                               line_slowest=min(low for c, low in slowest.items() if c != 'merger'),
                               line_hardest=hardest, crashes=crashes)
    finally:
        libsumo.close()


@pytest.mark.parametrize('spacing_m', [40., 25.])
def test_without_the_pact_the_car_on_the_ending_lane_stands_and_stops_the_line(tmp_path, spacing_m):
    out = _lane_drop(tmp_path, pact=False, spacing_m=spacing_m)
    assert out.crashes == 0
    assert 'merger' in out.stopped and len(out.stopped) > 5   # the stop this module is for: it and the line behind it
    assert out.moved_speed < 1.                               # it changes lane only from a standstill


@pytest.mark.parametrize('pact', [True, 'next'])
@pytest.mark.parametrize('spacing_m', [40., 25.])
def test_with_the_pact_it_goes_in_at_speed_and_nobody_stops(tmp_path, spacing_m, pact):
    out = _lane_drop(tmp_path, pact=pact, spacing_m=spacing_m)
    assert out.crashes == 0
    assert out.stopped == []
    assert out.moved_at < 15. and out.moved_speed > 13.       # in within seconds, still near its 37 mph
    assert out.merger_slowest > 12.
    assert out.line_slowest > 8.                              # the line slows; it does not stop
    assert out.line_hardest > -3.                             # and nobody in it brakes hard for the pact


def _two_lanes_to_cross(tmp, layer, behind_m, behind_speed, secs=40):
    """Three lanes, only the left one goes on, 256 m left (the I-10 ramp of the sandbox): one car at 38 mph on the
    right lane, one hivemind car on the left lane `behind_m` behind it. layer None: release v7's link alone."""
    sumo = pytest.importorskip('sumo')
    libsumo = pytest.importorskip('libsumo')
    bin_ = os.path.join(sumo.SUMO_HOME, 'bin')
    (tmp / 'n.nod.xml').write_text('<nodes><node id="A" x="0" y="0"/><node id="B" x="856" y="0"/>'
                                   '<node id="C" x="1856" y="0"/></nodes>')
    (tmp / 'e.edg.xml').write_text('<edges><edge id="a" from="A" to="B" numLanes="3" speed="29.06"/>'
                                   '<edge id="b" from="B" to="C" numLanes="1" speed="29.06"/></edges>')
    (tmp / 'c.con.xml').write_text('<connections><connection from="a" to="b" fromLane="2" toLane="0"/></connections>')
    subprocess.run([os.path.join(bin_, 'netconvert'), '-n', str(tmp / 'n.nod.xml'), '-e', str(tmp / 'e.edg.xml'),
                    '-x', str(tmp / 'c.con.xml'), '-o', str(tmp / 'net.xml'), '--no-turnarounds', 'true'],
                   check=True, capture_output=True)
    rows = ('<vehicle id="merger" type="slow" route="r" depart="0" departLane="0" departPos="600.0" departSpeed="17.15"/>\n'
            f'<vehicle id="through" type="line" route="r" depart="0" departLane="2" departPos="{600. - behind_m - 4.8:.1f}" '
            f'departSpeed="{behind_speed}"/>\n')
    (tmp / 'r.rou.xml').write_text(f'<routes><vType id="line" {AV} tau="0.4" maxSpeed="30"/>'
                                   f'<vType id="slow" {AV} tau="1.5" maxSpeed="30"/>'
                                   f'<route id="r" edges="a b"/>\n{rows}</routes>')
    libsumo.start([os.path.join(bin_, 'sumo'), '-n', str(tmp / 'net.xml'), '-r', str(tmp / 'r.rou.xml'),
                   '--step-length', '0.1', '--no-step-log', '--no-warnings', '--duration-log.disable',
                   '--time-to-teleport', '-1', '--collision.action', 'warn', '--lanechange.duration', '3.0'])
    try:
        v = libsumo.vehicle
        libsumo.simulationStep()
        ids = list(v.getIDList())
        assert sorted(ids) == ['merger', 'through']
        lanes = {lane: dict(length=libsumo.lane.getLength(lane), edge=libsumo.lane.getEdgeID(lane),
                            internal=lane.startswith(':'), index=int(lane.rsplit('_', 1)[1]))
                 for lane in libsumo.lane.getIDList()}
        graph = SimpleNamespace(lanes=lanes, links={'a_0': [], 'a_1': [], 'a_2': ['b_0'], 'b_0': []}, bindings={})
        env = SimpleNamespace(conn=libsumo, graph=graph, states={}, time=0.)
        legs = SimpleNamespace(hive=frozenset(ids), all_cars=frozenset(ids))
        layers = [layer(env, legs, 1), K.LinkBrakeWish(env, legs, 1)] if layer else [K.LinkBrakeEase(env, legs, 1)]
        slowest, moved_at, moved_speed, crashes = {}, None, None, 0
        for k in range(secs * 10):
            libsumo.simulationStep()
            env.time = (k + 1) * .1
            env.states = {c: dict(speed=v.getSpeed(c), lane_id=v.getLaneID(c), lane_position=v.getLanePosition(c))
                          for c in v.getIDList()}
            crashes += libsumo.simulation.getCollidingVehiclesNumber()
            for one in layers:
                one.tick()
            for c, st in env.states.items():
                slowest[c] = min(slowest.get(c, 99.), st['speed'])
            me = env.states.get('merger')
            if me and moved_at is None and me['lane_id'] not in ('a_0', 'a_1'):
                moved_at, moved_speed = env.time, me['speed']
        return SimpleNamespace(moved_at=moved_at, moved_speed=moved_speed, slowest=slowest, crashes=crashes,
                               asks_ahead=layers[0].counts.get('pact_asks_ahead_of_time', 0) if layer else 0)
    finally:
        libsumo.close()


@pytest.mark.parametrize('behind_m, behind_speed', [(62., 28.8), (45., 28.8), (30., 26.)])
def test_asked_ahead_of_time_the_car_with_two_lanes_to_cross_is_in_sooner_and_the_other_slows_less(
        tmp_path, behind_m, behind_speed):
    """With two lanes to cross, SUMO's state names the second lane only once the first change is done. Release v8's
    pact starts then; asked from the route, the car in the last lane starts 3 s earlier and has less to give."""
    runs = {}
    for name, layer in (('v7', None), ('v8', M.MergePactAll), ('ahead', M.MergePactAhead)):
        tmp = tmp_path / name
        tmp.mkdir()
        runs[name] = _two_lanes_to_cross(tmp, layer, behind_m, behind_speed)
        assert runs[name].crashes == 0
    v7, v8, ahead = runs['v7'], runs['v8'], runs['ahead']
    assert v8.asks_ahead == 0 and ahead.asks_ahead > 0
    assert ahead.moved_at < v8.moved_at - 1. < v7.moved_at             # in over a second sooner than release v8
    assert ahead.moved_at < 6. and ahead.moved_speed > 19.              # ...within seconds, faster than it started
    assert ahead.slowest['through'] > v8.slowest['through'] + .5        # the car that made the room slowed less
    assert min(ahead.slowest.values()) > 16. and min(v8.slowest.values()) > 15.    # and nobody came near a stop


def _ramp_mates(tmp, layer, made, gap_m=20., beside_speed=22., secs=30):
    """The two hivemind cars that stood at the I-10 lane end, alone on a road: three lanes, only the left one goes
    on. `asker` on the middle lane at 47 mph with 143 m of lane left; a car beside it on the left lane, a little
    faster, that it has to let by; its ramp `mate` on the left lane `gap_m` behind it. The mate's driver type is
    MADE with accel / decel `made` and set to the AV type's 1.5 / 2.0 at run time, as driver_traits.apply_av does
    to every hivemind car of the sandbox."""
    sumo = pytest.importorskip('sumo')
    libsumo = pytest.importorskip('libsumo')
    bin_ = os.path.join(sumo.SUMO_HOME, 'bin')
    (tmp / 'n.nod.xml').write_text('<nodes><node id="A" x="0" y="0"/><node id="B" x="856" y="0"/>'
                                   '<node id="C" x="1856" y="0"/></nodes>')
    (tmp / 'e.edg.xml').write_text('<edges><edge id="a" from="A" to="B" numLanes="3" speed="29.06"/>'
                                   '<edge id="b" from="B" to="C" numLanes="1" speed="29.06"/></edges>')
    (tmp / 'c.con.xml').write_text('<connections><connection from="a" to="b" fromLane="2" toLane="0"/></connections>')
    subprocess.run([os.path.join(bin_, 'netconvert'), '-n', str(tmp / 'n.nod.xml'), '-e', str(tmp / 'e.edg.xml'),
                    '-x', str(tmp / 'c.con.xml'), '-o', str(tmp / 'net.xml'), '--no-turnarounds', 'true'],
                   check=True, capture_output=True)
    pos = 856. - 143.
    rows = (f'<vehicle id="asker" type="line" route="r" depart="0" departLane="1" departPos="{pos:.1f}" departSpeed="20.8"/>\n'
            f'<vehicle id="beside" type="other" route="r" depart="0" departLane="2" departPos="{pos - 2.4:.1f}" '
            f'departSpeed="{beside_speed}"/>\n'
            f'<vehicle id="mate" type="made" route="r" depart="0" departLane="2" departPos="{pos - 4.8 - gap_m:.1f}" '
            f'departSpeed="20.8"/>\n')
    as_made = AV.replace('accel="1.5" decel="2.0"', f'accel="{made[0]}" decel="{made[1]}"')
    assert as_made != AV or made == (1.5, 2.0)
    (tmp / 'r.rou.xml').write_text(f'<routes><vType id="line" {AV} tau="0.4" maxSpeed="20.9"/>'
                                   f'<vType id="made" {as_made} tau="1.2" maxSpeed="20.9"/>'
                                   f'<vType id="other" {AV} tau="1.5" maxSpeed="{beside_speed + 1.5}"/>'
                                   f'<route id="r" edges="a b"/>\n{rows}</routes>')
    libsumo.start([os.path.join(bin_, 'sumo'), '-n', str(tmp / 'net.xml'), '-r', str(tmp / 'r.rou.xml'),
                   '--step-length', '0.1', '--no-step-log', '--no-warnings', '--duration-log.disable',
                   '--time-to-teleport', '-1', '--collision.action', 'warn', '--lanechange.duration', '3.0'])
    try:
        v = libsumo.vehicle
        libsumo.simulationStep()
        ids = ['asker', 'beside', 'mate']                    # (the mate is let onto the road a step after the others)
        v.setTau('mate', .4)                                 # the link gap behind its ramp mate
        v.setAccel('mate', 1.5)
        v.setDecel('mate', 2.0)
        assert (v.getAccel('mate'), v.getDecel('mate')) == (1.5, 2.0)             # what SUMO reports: the AV type's
        lanes = {lane: dict(length=libsumo.lane.getLength(lane), edge=libsumo.lane.getEdgeID(lane),
                            internal=lane.startswith(':'), index=int(lane.rsplit('_', 1)[1]))
                 for lane in libsumo.lane.getIDList()}
        graph = SimpleNamespace(lanes=lanes, links={'a_0': [], 'a_1': [], 'a_2': ['b_0'], 'b_0': []}, bindings={})
        env = SimpleNamespace(conn=libsumo, graph=graph, states={}, time=0.)
        legs = SimpleNamespace(hive=frozenset(['asker', 'mate']), all_cars=frozenset(ids))
        layers = [layer(env, legs, 1), K.LinkBrakeWish(env, legs, 1)]
        slowest, moved_at, crashes, mate_from = {}, None, 0, None
        for k in range(secs * 10):
            libsumo.simulationStep()
            env.time = (k + 1) * .1
            env.states = {c: dict(speed=v.getSpeed(c), lane_id=v.getLaneID(c), lane_position=v.getLanePosition(c))
                          for c in v.getIDList()}
            crashes += libsumo.simulation.getCollidingVehiclesNumber()
            for one in layers:
                one.tick()
            for c, st in env.states.items():
                slowest[c] = min(slowest.get(c, 99.), st['speed'])
            me = env.states.get('asker')
            if mate_from is None and 'mate' in env.states:
                mate_from = env.time
            if me and moved_at is None and me['lane_id'] not in ('a_0', 'a_1'):
                moved_at = env.time
        assert mate_from is not None and mate_from <= .5
        return SimpleNamespace(moved_at=moved_at, slowest=slowest, crashes=crashes, counts=dict(layers[0].counts))
    finally:
        libsumo.close()


def test_two_ramp_mates_slow_each_other_to_a_stand_unless_the_legal_speed_is_sumos_for_that_car(tmp_path):
    """The mate keeps to the legal speed while the asking car waits for the car beside it to go by. Worked out with
    the AV type's braking figure that speed is too fast for a car MADE as a gentle driver (accel 0.9, decel 1.3:
    SUMO still has 2 x sqrt(0.9 x 1.3) for it): SUMO goes on calling the change blocked, slows the asking car for
    the end of its lane, the mate eases off with it, and they stand side by side with the road open. With the car's
    own figure, or with the mate no faster than the asking car, the change goes through at 33 mph."""
    runs = {}
    for name, layer, made in (('ahead', M.MergePactAhead, (.9, 1.3)), ('own', M.MergePactOwn, (.9, 1.3)),
                              ('pace', M.MergePactPace, (.9, 1.3)), ('both', M.MergePactOwnPace, (.9, 1.3)),
                              ('as the AV type', M.MergePactAhead, (1.5, 2.0))):
        tmp = tmp_path / name.replace(' ', '-')
        tmp.mkdir()
        runs[name] = _ramp_mates(tmp, layer, made)
        assert runs[name].crashes == 0
    ahead, own, pace, av = (runs[name] for name in ('ahead', 'own', 'pace', 'as the AV type'))
    assert runs['both'].slowest['asker'] > 13. and runs['both'].moved_at < 6.
    assert ahead.slowest['asker'] < 1. and ahead.slowest['mate'] < 5. and ahead.moved_at > 12.     # both all but stand
    assert own.counts['pact_own_k_found'] >= 1 and own.slowest['asker'] > 13. and own.moved_at < 6.
    assert pace.counts['pact_pace_steps'] > 0 and pace.slowest['asker'] > 13. and pace.moved_at < 6.
    assert av.slowest['asker'] > 13. and av.moved_at < 6.     # a mate made as the AV type: release v8's figure is right

