"""Live loop test (traffic/live_loop.py): the layout, the lane-graph caches and a short live scene.

The caches only change speed: every call a live scene makes is checked against the lane graph's own methods.
Needs the I-110 network (outputs/highway-flow-rl/v02/network-screen-01/candidate/network.net.xml, kept out of Git)
and libsumo; skipped without them.
"""
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
NETWORK = ROOT / 'outputs/highway-flow-rl/v02/network-screen-01/candidate/network.net.xml'
pytestmark = pytest.mark.skipif(not NETWORK.exists(), reason='the I-110 network is not in this checkout')


@pytest.fixture(scope='module')
def loop():
    pytest.importorskip('libsumo')
    import shutil
    import tempfile
    from traffic.live_loop import LiveLoop
    out = ROOT / 'outputs/live-loop/tests'          # the environment keeps its files under the project's outputs
    out.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(dir=out))
    scene = LiveLoop(directory, total=60, ours=8, seed=3)
    yield scene
    scene.close()
    shutil.rmtree(directory, ignore_errors=True)


def test_layout_spreads_cars_over_the_whole_road(loop):
    from traffic.highway_v05_demand import LENGTH, MAIN_ROUTE
    from traffic.live_loop import SETTINGS, layout
    graph = loop.env.graph
    rows = layout(graph, 120, 12, seed=5)
    assert len(rows) == 120 and sum(r['controlled'] for r in rows) == 12
    assert {r['vehicle_id'] for r in rows if r['controlled']} == {f'agent_{i}' for i in range(12)}
    edges = {MAIN_ROUTE[int(r['route'].split('_')[1])] if r['route'] != 'ramp' else 'mlk_on' for r in rows}
    assert edges == set(MAIN_ROUTE)          # SUMO's cars do not use the live ramp (SETTINGS['ramp_sumo'])
    with_ramp = layout(graph, 120, 12, seed=5, s=dict(SETTINGS, ramp_sumo=True))
    assert any(r['route'] == 'ramp' for r in with_ramp)
    by_lane = {}
    for r in rows:
        by_lane.setdefault(r['lane_id'], []).append(r['position'])
    for positions in by_lane.values():
        positions.sort()
        assert all(b - a >= SETTINGS['min_pitch_m'] - 1e-6 for a, b in zip(positions, positions[1:]))
    with pytest.raises(ValueError):
        layout(graph, 5000, 8, seed=5)
    with pytest.raises(ValueError):
        layout(graph, 20, 25, seed=5)


def test_caches_give_the_original_answers(loop):
    graph = loop.env.graph
    original = graph._live_original
    checked = dict(allowed=0, distances=0)
    cached_allowed, cached_distances = graph.allowed, graph.distances

    def allowed(route):
        out = cached_allowed(route)
        assert out == set(original['allowed'](route))
        checked['allowed'] += 1
        return out

    def distances(lid, position, route, *, forward=True, limit=math.inf):
        out = cached_distances(lid, position, route, forward=forward, limit=limit)
        want = original['distances'](lid, position, route, forward=forward, limit=limit)
        assert list(out) == list(want)
        assert all(abs(out[k] - want[k]) < 1e-6 for k in want)
        checked['distances'] += 1
        return out

    graph.allowed, graph.distances = allowed, distances
    try:
        for _ in range(20):
            loop.step()
    finally:
        graph.allowed, graph.distances = cached_allowed, cached_distances
    assert checked['allowed'] > 100 and checked['distances'] > 100


def test_scene_loops_and_total_changes(loop):
    from traffic.live_loop import section_density
    seen = {}
    for _ in range(450):                      # 45 s: a car at 16 m/s covers the ~750 m road and comes back
        loop.step()
        for name, section in section_density(loop.env).items():
            seen[name] = max(seen.get(name, 0), section['cars'])
    env = loop.env
    assert loop.health['collisions'] == 0
    assert env._loop['recycled'] > 0
    # every main-road section holds cars now; the ramp, which only the 8 cars of ours use, held one during the run
    # (it can be empty for a moment)
    assert all(v['cars'] > 0 for name, v in section_density(env).items() if name != 'mlk_on')
    assert all(count > 0 for count in seen.values())
    assert len(env.agents) + len(env._loop['waiting']) + len(env._loop['rejoin']) == 8
    env.set_total(90)
    for _ in range(30):
        loop.step()
    assert env.present() == 90                # on the road, in SUMO's queue, or waiting for a gap
    env.set_total(40)
    loop.step()                               # the environment's car states are read again at the step
    assert env.present() == 40
    assert loop.health['collisions'] == 0


def test_ramp_rejoin_speed_lets_a_car_stop_by_the_ramp_end():
    import math
    from types import SimpleNamespace
    from traffic import live_loop as L
    def env(length, limit, shape=None):
        shape = shape or [(0., 0.), (length, 0.)]                           # straight unless given
        lane = SimpleNamespace(getMaxSpeed=lambda _: limit, getLength=lambda _: length, getShape=lambda _: shape,
                               getLastStepVehicleIDs=lambda _: [])
        e = L.LiveLoopEnv.__new__(L.LiveLoopEnv)
        e.conn = SimpleNamespace(lane=lane)
        return e
    short = L.LiveLoopEnv._rejoin_speed(env(37., 20.1), 'ramp')
    assert math.isclose(float(short), math.sqrt(2 * L.RAMP_ENTRY_BRAKE_M_S2 * 37.), abs_tol=.01)
    assert L.LiveLoopEnv._rejoin_speed(env(193., 20.1), 'ramp') == 'max'      # Adams: above the ramp's limit
    assert L.LiveLoopEnv._rejoin_speed(env(37., 20.1), 'main_0') == 'max'
    # a ramp starting on a 50 m radius curve: no faster than the curve rule's speed there, sqrt(2.5 x 50) = 11.2 m/s
    arc = [(50. * math.sin(k / 50.), 50. * (1. - math.cos(k / 50.))) for k in range(0, 101, 2)]
    arc += [(arc[-1][0] + k * math.cos(2.), arc[-1][1] + k * math.sin(2.)) for k in range(5, 301, 5)]
    curved = float(L.LiveLoopEnv._rejoin_speed(env(400., 25., arc), 'ramp'))
    assert 10. < curved < 12.5
    # a car queued 12 m into the ramp: in no faster than the driver's following rule accepts behind it
    from traffic import v15_rule_expert as v3
    e = env(37., 20.1)
    e.conn.lane.getLastStepVehicleIDs = lambda _: ['q']
    e.conn.vehicle = SimpleNamespace(getLanePosition=lambda _: 17., getLength=lambda _: 5., getSpeed=lambda _: 0.)
    queued = float(L.LiveLoopEnv._rejoin_speed(e, 'ramp'))
    assert 0. <= queued < 5.
    assert v3.idm_interaction(queued, 0., 12. - L.LENGTH) >= -v3.SETTINGS['gentle_brake_m_s2'] - 1e-6 or queued == 0.


def test_main_road_rejoin_picks_the_freest_lane_at_the_curve_rule_speed(monkeypatch):
    import math
    from types import SimpleNamespace
    from traffic import live_loop as L
    monkeypatch.setitem(L.SETTINGS, 'rejoin_main_over_m_s', None)   # the lane's own speed: its own test below
    arc = [(50. * math.sin(k / 50.), 50. * (1. - math.cos(k / 50.))) for k in range(0, 101, 2)]
    cars = {'sb1_0': ['q0'], 'sb1_1': [], 'sb1_2': ['q2']}
    where = {'q0': 17., 'q2': 120.}
    e = L.LiveLoopEnv.__new__(L.LiveLoopEnv)
    e.conn = SimpleNamespace(
        edge=SimpleNamespace(getLaneNumber=lambda _: 3),
        lane=SimpleNamespace(getMaxSpeed=lambda _: 29.1, getShape=lambda _: [(0., 0.), (400., 0.)], getLength=lambda _: 400.,
                             getLastStepVehicleIDs=lambda lane: cars[lane]),
        vehicle=SimpleNamespace(getLanePosition=lambda c: where[c], getLength=lambda _: 5., getSpeed=lambda _: 0.))
    edge = L.MAIN_ROUTE[0]
    cars = {f'{edge}_0': ['q0'], f'{edge}_1': [], f'{edge}_2': ['q2']}
    assert e._rejoin_place('main_0') == ('1', 'max')              # the empty lane, at SUMO's 'max'
    cars = {f'{edge}_0': ['q0'], f'{edge}_1': ['q0'], f'{edge}_2': ['q2']}
    lane, speed = e._rejoin_place('main_0')
    assert lane == '2' and float(speed) < 29.1                    # behind the far car, more slowly
    e.conn.lane.getShape = lambda _: arc                          # a 50 m radius curve at the start
    cars = {f'{edge}_0': [], f'{edge}_1': [], f'{edge}_2': []}
    lane, speed = e._rejoin_place('main_0')
    assert lane == '0' and 10. < float(speed) < 12.5
    cars['mlk_on_0'] = []
    assert e._rejoin_place('ramp')[0] == 'best'
    # a lane given to a car not yet placed is skipped, and with every lane taken SUMO picks
    cars = {f'{edge}_0': [], f'{edge}_1': [], f'{edge}_2': []}
    e.conn.lane.getShape = lambda _: [(0., 0.), (400., 0.)]
    assert e._rejoin_place('main_0', avoid={f'{edge}_0'})[0] == '1'
    assert e._rejoin_place('main_0', avoid={f'{edge}_{i}' for i in range(3)}) == ('best', 'max')


def _ramp_env(cars=None, length=193., limit=20.1):
    """A LiveLoopEnv with a straight ramp and `cars` on it as {id: (front position, speed)}; no SUMO."""
    from types import SimpleNamespace
    from traffic import live_loop as L
    cars = {} if cars is None else cars
    added = []
    e = L.LiveLoopEnv.__new__(L.LiveLoopEnv)
    e.conn = SimpleNamespace(
        lane=SimpleNamespace(getMaxSpeed=lambda _: limit, getLength=lambda _: length,
                             getShape=lambda _: [(0., 0.), (length, 0.)], getLastStepVehicleIDs=lambda _: list(cars)),
        vehicle=SimpleNamespace(getLanePosition=lambda c: cars[c][0], getLength=lambda _: 5.,
                                getSpeed=lambda c: cars[c][1],
                                add=lambda vid, route, **kw: added.append((vid, route, kw))))
    e._loop = dict(waiting={}, rejoin={}, placed={}, deficit=0, rejoined=0)
    e.states, e.time = {}, 10.03
    return e, cars, added


def test_a_car_of_ours_waits_for_room_before_going_back_on_the_ramp(monkeypatch):
    from traffic import live_loop as L
    assert L.SETTINGS['rejoin_wait_s'] is None                      # no limit since step 7 (December 8)
    share, wait = L.SETTINGS['rejoin_ramp_share'], 6.
    monkeypatch.setitem(L.SETTINGS, 'rejoin_ramp_headway_s', None)   # the time between entries has its own test
    e, cars, _ = _ramp_env()
    assert not e._ramp_hold('agent_0')                              # an empty ramp: in at once
    # the car before it is still at the top of the ramp (5 m in, at the ramp's speed): the start speed there is a
    # standstill, which is what the put-back used before December 8, 2026
    cars['first'] = (10., 20.1)
    assert float(e._rejoin_speed('ramp')) == 0.
    assert e._ramp_hold('agent_0') and e._loop['held'] == {'agent_0': 10.03}
    # 1.8 s later the first car is 36 m further: room to start at the ramp's speed, near enough (0.97 of it)
    cars['first'], e.time = (46., 20.1), 11.83
    _, clear, speed = e._ramp_start()
    assert clear == 20.1 and speed >= share * clear
    assert not e._ramp_hold('agent_0') and e._loop['held'] == {}
    assert e._loop['rejoin_held_ticks'] == 1 and 'rejoin_slow' not in e._loop
    # a car of ours sent to the ramp that SUMO has not placed yet is not in the lane's list: wait for it too
    e, cars, _ = _ramp_env()
    e._loop['rejoin']['agent_1'] = 'ramp'
    assert e._ramp_hold('agent_0')
    e.states['agent_1'] = {}
    assert not e._ramp_hold('agent_0')
    e._loop['rejoin'] = {'agent_2': 'main_0'}                      # one going back on the main road does not count
    assert not e._ramp_hold('agent_0')
    # a ramp queued to its top: with no limit the car waits on
    e, cars, _ = _ramp_env({'queued': (10., 0.)})
    assert e._ramp_hold('agent_0')
    e.time += 500.
    assert e._ramp_hold('agent_0') and 'rejoin_slow' not in e._loop
    # with a limit the wait ends after rejoin_wait_s and the car goes back as before, counted
    monkeypatch.setitem(L.SETTINGS, 'rejoin_wait_s', wait)
    e, cars, _ = _ramp_env({'queued': (10., 0.)})
    assert e._ramp_hold('agent_0')
    e.time += wait - .1
    assert e._ramp_hold('agent_0')
    e.time += .1
    assert not e._ramp_hold('agent_0') and e._loop['rejoin_slow'] == 1 and e._loop['held'] == {}
    # both settings off: never a wait
    e, cars, _ = _ramp_env({'first': (10., 20.1)})
    old = L.SETTINGS['rejoin_ramp_share'], L.SETTINGS['rejoin_cost']
    L.SETTINGS['rejoin_ramp_share'] = L.SETTINGS['rejoin_cost'] = None
    try:
        assert not e._ramp_hold('agent_0') and 'held' not in e._loop
    finally:
        L.SETTINGS['rejoin_ramp_share'], L.SETTINGS['rejoin_cost'] = old


def test_the_loop_keeps_a_ramp_car_waiting_and_puts_it_back_at_speed():
    from types import SimpleNamespace
    from traffic import live_loop as L
    e, cars, added = _ramp_env({'first': (10., 20.1)})
    e.graph = SimpleNamespace(lanes={})
    e._loop['waiting'] = {'agent_0': 'ramp', 'agent_3': 'ramp'}
    assert e.loop_tick() == {} and added == []                      # both wait off the road, still counted
    assert e._loop['waiting'] == {'agent_0': 'ramp', 'agent_3': 'ramp'} and e._loop['rejoin'] == {}
    cars['first'], e.time = (60., 20.1), 12.53
    assert e.loop_tick() == {}
    # one goes back, at the ramp's speed; the other waits for SUMO to place it, then for room behind it
    assert [(vid, route) for vid, route, _ in added] == [('agent_0', 'ramp')]
    speed = added[0][2]['departSpeed']
    assert speed == 'max' or float(speed) >= L.SETTINGS['rejoin_ramp_share'] * 20.1
    assert e._loop['waiting'] == {'agent_3': 'ramp'} and e._loop['rejoin'] == {'agent_0': 'ramp'}


def test_the_timed_entry_waits_while_the_merge_plan_would_cost_more_than_the_limit(monkeypatch):
    from traffic import live_loop as L
    e, cars, _ = _ramp_env()
    asked = []
    cost = dict(now=1.2)
    e.entry_check = lambda agent, speed: asked.append((agent, speed)) or cost['now']
    assert L.SETTINGS['rejoin_cost'] == .3                          # the live scene's setting since December 8
    monkeypatch.setitem(L.SETTINGS, 'rejoin_ramp_headway_s', None)  # the time between entries has its own test
    assert (L.SETTINGS['rejoin_ramp_share'], L.SETTINGS['rejoin_cost_per_s'], L.SETTINGS['rejoin_cost_wait_s']) == (.97, 0., None)   # a strict meter since step 5, no time limit since step 7
    monkeypatch.setitem(L.SETTINGS, 'rejoin_cost', None)
    monkeypatch.setitem(L.SETTINGS, 'rejoin_cost_per_s', .15)
    monkeypatch.setitem(L.SETTINGS, 'rejoin_cost_wait_s', 10.)
    assert not e._ramp_hold('agent_0') and not asked                # off: in at once, the driver not asked
    monkeypatch.setitem(L.SETTINGS, 'rejoin_cost', .3)
    e._loop.pop('held', None)
    # the plan would cost 1.2 more than on an empty road: it waits, and the limit rises 0.15 for every second waited
    assert e._ramp_hold('agent_0') and asked == [('agent_0', 20.1)]
    e.time += 4.
    assert e._ramp_hold('agent_0')                                  # 0.3 + 0.6 after 4 s: still under 1.2
    cost['now'] = .8
    assert not e._ramp_hold('agent_0')                              # 0.8 is within it now: in
    assert e._loop['rejoin_timed_ticks'] == 2 and e._loop['held'] == {}
    assert e._loop['entry_excess'] == [(14.0, 'agent_0', .8, 4.)]
    # no plan at all counts as a cost without limit, and after `rejoin_cost_wait_s` it goes in whatever the cost
    cost['now'] = float('inf')
    assert e._ramp_hold('agent_1')
    e.time += L.SETTINGS['rejoin_cost_wait_s']
    assert not e._ramp_hold('agent_1') and e._loop['entry_excess'][-1][1:] == ('agent_1', 99., 10.)
    # with no time limit (the scene's setting) a car with no plan within the limit waits on
    monkeypatch.setitem(L.SETTINGS, 'rejoin_cost_wait_s', None)
    assert e._ramp_hold('agent_2')
    e.time += 1000.
    assert e._ramp_hold('agent_2')
    # a driver with no opinion (None) is not waited for, and a car with no room to start is not asked about its plan
    cost['now'] = None
    assert not e._ramp_hold('agent_2')
    cost['now'], cars['first'] = 5., (10., 20.1)
    asked.clear()
    assert e._ramp_hold('agent_3') and not asked and e._loop['rejoin_held_ticks'] == 1


def test_the_meter_can_keep_a_time_between_one_ramp_entry_and_the_next(monkeypatch):
    from traffic import live_loop as L
    e, cars, _ = _ramp_env()
    asked = []
    e.entry_check = lambda agent, speed: asked.append(agent) or 0.
    assert L.SETTINGS['rejoin_ramp_headway_s'] == 4.                        # the live scene's setting since step 9
    monkeypatch.setitem(L.SETTINGS, 'rejoin_ramp_headway_s', None)
    assert not e._ramp_hold('agent_0') and not e._ramp_hold('agent_1')      # off: one after the other, same tick
    assert e._loop['ramp_released'] == e.time and 'rejoin_headway_ticks' not in e._loop
    monkeypatch.setitem(L.SETTINGS, 'rejoin_ramp_headway_s', 4.)
    asked.clear()
    assert e._ramp_hold('agent_2') and not asked                            # 0 s after the last one: waits, not asked
    e.time += 3.9
    assert e._ramp_hold('agent_2') and e._loop['rejoin_headway_ticks'] == 2
    e.time += .1
    assert not e._ramp_hold('agent_2') and asked == ['agent_2']             # 4.0 s after it: the usual checks, then in
    assert e._ramp_hold('agent_3')                                          # and the next one waits for this one
    # a car with no room to start is held for that, whatever the time since the last entry
    e.time += 10.
    cars['first'] = (10., 20.1)
    assert e._ramp_hold('agent_3') and e._loop['rejoin_headway_ticks'] == 3 and e._loop['rejoin_held_ticks'] == 1


def test_the_loop_can_leave_a_hole_in_the_joined_lane_for_a_waiting_ramp_car(monkeypatch):
    # step 13 of documentation/merge-slowdowns-v01.md: cars going back to the start take the other lanes meanwhile
    from traffic import live_loop as L
    e, cars, _ = _ramp_env()
    lane = f'{L.MAIN_ROUTE[0]}_0'
    assert L.SETTINGS['rejoin_hole'] == dict(after_s=10., hole_s=5.5, every_s=12., full=.95, wait_s=8.)
    monkeypatch.setitem(L.SETTINGS, 'rejoin_hole', None)
    e._loop['held'] = {'agent_0': e.time - 30.}
    cars['last'] = (20., 24.)
    assert e._hole_lanes() == set() and 'hole' not in e._loop                # off
    monkeypatch.undo()
    e._loop['held'] = {'agent_0': e.time - 9.}
    assert e._hole_lanes() == set()                                           # no ramp car has waited 10 s yet
    e._loop['held'] = {'agent_0': e.time - 10.}
    assert e._hole_lanes() == {lane}                                          # the lane's last car is 15 m in
    cars['last'] = (5.5 * 24. + 4.9, 24.)                                     # its rear just short of 5.5 s of travel
    assert e._hole_lanes() == {lane}
    cars['last'] = (5.5 * 24. + 5., 24.)
    assert e._hole_lanes() == set() and e._loop['rejoin_holes'] == 1          # 5.5 s from the start: the hole is made
    e._loop['held'] = {'agent_1': e.time - 60.}
    cars['last'] = (20., 24.)
    assert e._hole_lanes() == set()                                           # not another within 12 s
    e.time += 12.
    assert e._hole_lanes() == {lane}
    del cars['last']
    assert e._hole_lanes() == set() and e._loop['rejoin_holes'] == 2          # an empty lane is a hole already
    e.time += 12.
    e._loop['held'] = {}
    assert e._hole_lanes() == set()                                           # nobody waits: no hole
    e._loop['held'] = {'agent_1': e.time - 60.}
    e.put_back_wait = False                                                   # the physics scene: never
    assert e._hole_lanes() == set()


def test_the_physics_scene_keeps_its_put_backs_as_they_were():
    from traffic import live_loop as L
    from traffic.live_physics import LivePhysicsEnv
    assert L.LiveLoopEnv.put_back_wait and not LivePhysicsEnv.put_back_wait
    e, cars, _ = _ramp_env({'first': (10., 20.1)})
    assert e._ramp_hold('agent_0')
    e.put_back_wait = False
    assert not e._ramp_hold('agent_0')


def test_a_main_road_put_back_goes_no_faster_than_the_lanes_traffic(monkeypatch):
    from traffic import live_loop as L
    from traffic import live_physics as P
    e, cars, _ = _ramp_env()
    on_lane = dict(n=4, mean=24.)
    e.conn.lane.getLastStepVehicleNumber = lambda _: on_lane['n']
    e.conn.lane.getLastStepMeanSpeed = lambda _: on_lane['mean']
    assert L.SETTINGS['rejoin_main_over_m_s'] == .5
    assert e._lane_pace('sb1_0', 29.) == 24.5                       # the lane's mean speed and half a m/s
    monkeypatch.setitem(L.SETTINGS, 'rejoin_main_over_m_s', None)
    assert e._lane_pace('sb1_0', 29.) == 29.                        # off: the limit
    monkeypatch.setitem(L.SETTINGS, 'rejoin_main_over_m_s', .5)
    on_lane['mean'] = 31.
    assert e._lane_pace('sb1_0', 29.) == 29.                        # never over the limit
    on_lane.update(n=0, mean=0.)
    assert e._lane_pace('sb1_0', 29.) == 29.                        # an empty lane: the limit
    on_lane.update(n=4, mean=24.)
    monkeypatch.setattr(e, 'put_back_wait', P.LivePhysicsEnv.put_back_wait)
    assert e._lane_pace('sb1_0', 29.) == 29.                        # the physics scene: as before


def _main_env(pace):
    """A LiveLoopEnv on a straight three-lane main road whose lanes move at `pace` (by lane index), their last cars
    far ahead; no SUMO. Returns (env, the vehicles added as (id, route, keywords))."""
    from types import SimpleNamespace
    from traffic import live_loop as L
    edge, added = L.MAIN_ROUTE[0], []
    e = L.LiveLoopEnv.__new__(L.LiveLoopEnv)
    e.conn = SimpleNamespace(
        edge=SimpleNamespace(getLaneNumber=lambda _: 3),
        lane=SimpleNamespace(getMaxSpeed=lambda _: 29., getShape=lambda _: [(0., 0.), (400., 0.)],
                             getLength=lambda _: 400., getLastStepVehicleIDs=lambda lane: ['far' + lane[-1]],
                             getLastStepVehicleNumber=lambda _: 1,
                             getLastStepMeanSpeed=lambda lane: pace[int(lane[-1])]),
        vehicle=SimpleNamespace(getLanePosition=lambda c: 300. + 10. * int(c[-1]), getLength=lambda _: 5.,
                                getSpeed=lambda c: pace[int(c[-1])],
                                add=lambda vid, route, **kw: added.append((vid, route, kw))),
        vehicletype=SimpleNamespace(getSpeedFactor=lambda t: {'native_cautious': .94}.get(t, 1.)))
    e._loop = dict(serial=0)
    assert f'{edge}_0' and e.put_back_wait
    return e, added


def test_with_holes_a_main_road_car_waits_for_a_start_at_the_lanes_pace(monkeypatch):
    # step 13 of documentation/merge-slowdowns-v01.md: never into the lane with the hole, never a slow start beside it
    from traffic import live_loop as L
    e, _ = _main_env({0: 24., 1: 24., 2: 24.})
    e.time = 50.
    lanes = [f'{L.MAIN_ROUTE[0]}_{i}' for i in range(3)]
    last = {0: (300., 24.), 1: (300., 24.), 2: (300., 24.)}                  # each lane's last car: (front, speed)
    e.conn.vehicle.getLanePosition = lambda c: last[int(c[-1])][0]
    e.conn.vehicle.getSpeed = lambda c: last[int(c[-1])][1]
    monkeypatch.setitem(L.SETTINGS, 'rejoin_hole', None)
    assert e._main_place('sumo_1.2', 'main_0', {lanes[1]}, set()) == e._rejoin_place('main_0', avoid={lanes[1]})
    assert 'main_since' not in e._loop                                          # off: as before, never a wait
    monkeypatch.undo()
    assert L.SETTINGS['rejoin_hole']['full'] == .95 and L.SETTINGS['rejoin_hole']['wait_s'] == 8.
    lane, speed = e._main_place('sumo_1.2', 'main_0', set(), {lanes[0]})
    assert lane in '12' and float(speed) == 24.5                                # not the hole's lane, at the pace
    # the other lanes' last cars have only just gone in (15 and 20 m ahead): a start there is far under the pace
    last.update({1: (20., 24.), 2: (25., 24.)})
    assert e._rejoin_place('main_0', avoid={lanes[0]})[1] != 'max'
    assert float(e._rejoin_place('main_0', avoid={lanes[0]})[1]) < .95 * 24.5
    assert e._rejoin_place('main_0', avoid={lanes[0]}, full=.95) is None
    assert e._main_place('sumo_1.2', 'main_0', set(), {lanes[0]}) is None       # so it waits
    assert e._loop['main_since'] == {'sumo_1.2': 50.} and e._loop['rejoin_main_ticks'] == 1
    e.time = 57.9
    assert e._main_place('sumo_1.2', 'main_0', set(), {lanes[0]}) is None
    e.time = 58.                                                                # 8 s: in as before, the hole or not
    assert e._main_place('sumo_1.2', 'main_0', set(), {lanes[0]}) == e._rejoin_place('main_0')
    assert e._loop['rejoin_main_slow'] == 1 and e._loop['main_since'] == {}
    # once the cars ahead have moved on it goes in at the pace again; a ramp car is not this rule's
    last.update({1: (300., 24.), 2: (300., 24.)})
    assert float(e._main_place('agent_3', 'main_0', set(), {lanes[0]})[1]) == 24.5 and e._loop['main_since'] == {}
    e.put_back_wait = False                                                     # the physics scene: as before
    assert e._main_place('agent_3', 'main_0', set(), {lanes[0]}) == e._rejoin_place('main_0')


def test_a_sumo_car_put_back_beside_a_slower_car_to_its_left_starts_at_that_cars_speed(monkeypatch):
    # step 15 of documentation/merge-slowdowns-v01.md: SUMO's drivers may not pass on the right, and put back faster
    # than a near car in the lane to their left they braked to its speed at up to 4.5 m/s^2
    from traffic import live_loop as L
    edge = L.MAIN_ROUTE[0]
    e, added = _main_env({0: 24., 1: 24., 2: 24.})
    last = {0: (300., 24.), 1: (300., 24.), 2: (300., 24.)}                  # each lane's last car: (front, speed)
    e.conn.vehicle.getLanePosition = lambda c: last[int(c[-1])][0]
    e.conn.vehicle.getSpeed = lambda c: last[int(c[-1])][1]
    assert L.SETTINGS['rejoin_beside'] == 35.
    assert e._beside_speed(f'{edge}_0') is None                                 # the left lane's last car is far ahead
    last[1] = (40., 22.)                                                        # its rear 35 m ahead of our front, at 5 m
    assert e._beside_speed(f'{edge}_0') == 21.95
    last[1] = (45.1, 22.)                                                       # a touch over 35 m: not this rule's
    assert e._beside_speed(f'{edge}_0') is None
    assert e._beside_speed(f'{edge}_2') is None                                 # the left lane has no lane to its left
    e.conn.lane.getLastStepVehicleIDs = lambda lane: [] if lane[-1] == '1' else ['far' + lane[-1]]
    assert e._beside_speed(f'{edge}_0') is None                                 # an empty lane to the left
    e.conn.lane.getLastStepVehicleIDs = lambda lane: ['far' + lane[-1]]
    # the start: the lane's own pace (24.5) unless the neighbour is slower
    last[1] = (30., 22.)
    assert e._native_back('sumo_7.3', 'main_0', 'native_attentive', place=('0', '24.50'))[1] == f'{edge}_0'
    assert added[-1][2]['departLane'] == '0' and added[-1][2]['departSpeed'] == '21.95'
    last[1] = (30., 25.)                                                        # a faster neighbour changes nothing
    e._native_back('sumo_7.4', 'main_0', 'native_attentive', place=('0', '24.50'))
    assert added[-1][2]['departSpeed'] == '24.50'
    last[1] = (30., 22.)                                                        # SUMO's 'max' start is capped too
    e._native_back('sumo_7.5', 'main_0', 'native_attentive', place=('0', 'max'))
    assert added[-1][2]['departSpeed'] == '21.95'
    monkeypatch.setitem(L.SETTINGS, 'rejoin_beside', None)                      # off: as before
    assert e._beside_speed(f'{edge}_0') is None
    e._native_back('sumo_7.6', 'main_0', 'native_attentive', place=('0', '24.50'))
    assert added[-1][2]['departSpeed'] == '24.50'


def test_a_main_road_put_back_picks_the_lane_that_moves_fastest(monkeypatch):
    from traffic import live_loop as L
    e, _ = _main_env([24., 26., 25.])
    assert e._rejoin_place('main_0') == ('1', '26.50')              # the fastest lane, at its speed and half a m/s
    assert e._rejoin_place('main_0', avoid={f'{L.MAIN_ROUTE[0]}_1'}) == ('2', '25.50')
    # the lane's speed left out of the choice: every lane is clear, so the one with the most room, at its own speed
    monkeypatch.setitem(L.SETTINGS, 'rejoin_lane_by_pace', False)
    assert e._rejoin_place('main_0') == ('2', '25.50')


def test_a_sumo_car_goes_back_on_the_main_road_as_a_car_of_ours_does(monkeypatch):
    from traffic import live_loop as L
    from traffic import live_physics as P
    edge = L.MAIN_ROUTE[0]
    e, added = _main_env([24., 26., 25.])
    assert L.SETTINGS['rejoin_native']
    new, lane = e._native_back('sumo_7.3', 'main_0', 'native_attentive')
    assert new.startswith('sumo_7.') and lane == f'{edge}_1'
    assert added[-1][2]['departLane'] == '1' and added[-1][2]['departSpeed'] == '26.50'
    assert added[-1][2]['typeID'] == 'native_attentive'
    # a lane already given to a car not yet placed is skipped
    assert e._native_back('sumo_8', 'main_0', 'native_attentive', avoid={f'{edge}_1'})[1] == f'{edge}_2'
    # a type whose own top speed on the lane (0.94 of 29 m/s) is under that start speed: SUMO's 'max', which it takes
    fast, _ = _main_env([28., 28., 28.])
    assert fast._native_back('sumo_9', 'main_0', 'native_attentive')[1] is not None
    assert added[-1][2]['departLane'] == '2'
    fast, added = _main_env([28., 28., 28.])
    fast._native_back('sumo_9', 'main_0', 'native_cautious')
    assert added[-1][2]['departSpeed'] == 'max'
    # the ramp, the setting off and the physics scene: SUMO's best lane at 'max', as before
    for change in (lambda: monkeypatch.setitem(L.SETTINGS, 'rejoin_native', False),
                   lambda: monkeypatch.setattr(e, 'put_back_wait', P.LivePhysicsEnv.put_back_wait)):
        change()
        _, added_ = e, added
        assert e._native_back('sumo_10', 'main_0', 'native_attentive')[1] is None
        monkeypatch.undo()
    assert e._native_back('sumo_11', 'ramp', 'native_attentive')[1] is None


def test_the_entry_check_uses_the_scenes_entry_settings():
    import types
    from traffic import live_loop as L
    seen = []

    def cost(env, agent, lane, position, speed, route, settings=None):
        seen.append((agent, lane, speed, settings))
        return .2

    # step 6 of documentation/merge-slowdowns-v01.md: a hole the car fits by the environment's following bound;
    # step 10: 1.3 s behind the car in front of the hole (1.1 s before)
    assert L.SETTINGS['rejoin_entry'] == dict(zip_front_s=1.3, rear_s=2.6, no_give=True, stream_back_m=420.)
    me = types.SimpleNamespace(driver=types.SimpleNamespace(entry_cost=cost), env=None)
    assert L.LiveLoop._entry_check(me, 'agent_1', 19.5) == .2
    assert seen == [('agent_1', f'{L.RAMP_ROUTE[0]}_0', 19.5, L.SETTINGS['rejoin_entry'])]
    assert L.LiveLoop._entry_check(types.SimpleNamespace(driver=object(), env=None), 'agent_1', 19.5) is None
