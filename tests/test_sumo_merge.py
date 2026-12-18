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
        layers = [M.MergePact(env, legs, 1), K.LinkBrakeWish(env, legs, 1)] if pact else [K.LinkBrakeEase(env, legs, 1)]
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


@pytest.mark.parametrize('spacing_m', [40., 25.])
def test_with_the_pact_it_goes_in_at_speed_and_nobody_stops(tmp_path, spacing_m):
    out = _lane_drop(tmp_path, pact=True, spacing_m=spacing_m)
    assert out.crashes == 0
    assert out.stopped == []
    assert out.moved_at < 15. and out.moved_speed > 13.       # in within seconds, still near its 37 mph
    assert out.merger_slowest > 12.
    assert out.line_slowest > 8.                              # the line slows; it does not stop
    assert out.line_hardest > -3.                             # and nobody in it brakes hard for the pact
