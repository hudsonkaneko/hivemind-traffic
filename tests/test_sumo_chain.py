"""Chain forming on SUMO's driver (traffic/sumo_chain.py): the arithmetic, the meter, and six cars on a straight road."""
import os
import subprocess
from types import SimpleNamespace

import pytest

from traffic import sumo_chain as C


def test_catch_factor_rises_as_the_gap_closes():
    s = C.SETTINGS
    assert C.catch_factor(5., s) == s['chase_factor']
    assert C.catch_factor(s['near_s'], s) == s['hold_factor']
    mid = C.catch_factor((s['far_s'] + s['near_s']) / 2, s)
    assert s['chase_factor'] < mid < s['hold_factor']
    assert C.catch_factor(1.9, s) < C.catch_factor(1.5, s)


def test_shared_route_is_measured_from_the_leaders_edge():
    length = {'a': 100., 'b': 200., 'c': 300., 'd': 400., 'x': 50.}.__getitem__
    car, lead = ('a', 'b', 'c', 'd'), ('b', 'c', 'x')
    assert C.shared_m(car, 0, lead, 0, length) == 500.          # b and c, then the routes part
    assert C.shared_m(car, 0, lead, 1, length) == 300.          # the leader is already on c
    assert C.shared_m(car, 2, lead, 0, length) == 0.            # the leader's edge is behind the car
    assert C.shared_m(car, 0, ('x',), 0, length) == 0.


class _Vehicles:
    def __init__(self, leaders):
        self.leaders = leaders

    def getLeader(self, car, dist):
        return self.leaders.get(car)


def test_meter_counts_lines_only_between_hivemind_cars():
    # h1 <- h2 <- h3 close together at speed, h4 far behind h3, h5 close behind a human
    leaders = {'h2': ('h1', 20.), 'h3': ('h2', 25.), 'h4': ('h3', 200.), 'h5': ('r1', 15.)}
    env = SimpleNamespace(conn=SimpleNamespace(vehicle=_Vehicles(leaders)), time=0., start_time=0.)
    legs = SimpleNamespace(hive=frozenset(['h1', 'h2', 'h3', 'h4', 'h5']), warmup_s=0.)
    m = C.ChainMeter(env, legs, 1)
    m.measure({c: dict(speed=29., lane_id='e_0', lane_position=0.) for c in ['h1', 'h2', 'h3', 'h4', 'h5', 'r1']})
    c = m.counts
    assert c['open_car_s'] == 5
    assert c['open_hive_lead_car_s'] == 3
    assert c['open_linked_car_s'] == 3 and c['open_line_3_car_s'] == 3
    assert c['open_gap_le_1.0'] == 2 and c['open_gap_le_3.0'] == 2


def _straight(tmp, mode, secs=300, gaps=(150, 150, 250, 90, 200)):
    sumo = pytest.importorskip('sumo')
    libsumo = pytest.importorskip('libsumo')
    from traffic import driver_traits, sumo_follow
    bin_ = os.path.join(sumo.SUMO_HOME, 'bin')
    (tmp / 'n.nod.xml').write_text('<nodes><node id="a" x="0" y="0"/><node id="b" x="20000" y="0"/></nodes>')
    (tmp / 'e.edg.xml').write_text('<edges><edge id="e" from="a" to="b" numLanes="2" speed="29.0576"/></edges>')
    subprocess.run([os.path.join(bin_, 'netconvert'), '-n', str(tmp / 'n.nod.xml'), '-e', str(tmp / 'e.edg.xml'),
                    '-o', str(tmp / 'net.xml')], check=True, capture_output=True)
    (tmp / 'r.rou.xml').write_text('<routes><vType id="t" carFollowModel="IDM"/><route id="r" edges="e"/></routes>')
    libsumo.start([os.path.join(bin_, 'sumo'), '-n', str(tmp / 'net.xml'), '-r', str(tmp / 'r.rou.xml'),
                   '--step-length', '0.1', '--no-step-log', '--no-warnings', '--duration-log.disable',
                   '--collision.action', 'warn'])
    try:
        v, pos, cars = libsumo.vehicle, 1500., []
        for i, g in enumerate((0,) + tuple(gaps)):
            pos -= g
            v.add(f'c{i}', 'r', typeID='t', departPos=str(pos), departSpeed='29', departLane='0')
            cars.append(f'c{i}')
        libsumo.simulationStep()
        env = SimpleNamespace(conn=libsumo, states={}, time=0., start_time=0.)
        legs = SimpleNamespace(hive=frozenset(cars), warmup_s=0.)
        layers = [driver_traits.UniformAV(env, legs, 1), sumo_follow.CloseFollow(env, legs, 1)]
        chain = None
        if mode == 'chain':
            chain = C.ChainForm(env, legs, 1)
            layers.append(chain)
        top, crashes = 0., 0
        for k in range(secs * 10):
            libsumo.simulationStep()
            env.time = (k + 1) * .1
            env.states = {c: dict(speed=v.getSpeed(c), lane_id=v.getLaneID(c), lane_position=v.getLanePosition(c))
                          for c in v.getIDList()}
            for layer in layers:
                layer.tick()
            top = max(top, max(s['speed'] for s in env.states.values()))
            crashes += libsumo.simulation.getCollidingVehiclesNumber()
        gaps_s = [v.getLeader(c, 1000.)[1] / v.getSpeed(c) for c in cars[1:]]
        lanes = {v.getLaneID(c) for c in cars}
        if chain:
            chain.release()
        back = [(v.getSpeedFactor(c), round(v.getMaxSpeed(c), 3), v.getLaneChangeMode(c)) for c in cars]
        return gaps_s, top, crashes, lanes, back
    finally:
        libsumo.close()


def test_close_following_alone_never_closes_up_at_speed(tmp_path):
    gaps_s, top, crashes, _, _ = _straight(tmp_path, 'follow')
    assert min(gaps_s) > 3.                                   # every car hangs back: why chain forming exists
    assert crashes == 0


def test_six_cars_form_one_train_and_give_their_settings_back(tmp_path):
    gaps_s, top, crashes, lanes, back = _straight(tmp_path, 'chain', secs=400)
    assert crashes == 0
    assert max(gaps_s) < 1.0                                  # one line, every car within a second of the next
    assert top <= 29.0576 * C.SETTINGS['chase_factor'] + .05  # never more than 5 mph over the limit
    assert lanes == {'e_0'}                                   # nobody overtook the car it was joining
    assert len(set(back)) == 1 and back[0][0] == 1.0          # speed factor, top speed, lane-change mode restored
