"""The live scene's per-car log (traffic/live_carlog.py) and road-surface heights (traffic/road_surface.py)."""
import gzip
import json

import numpy as np
import pytest

from traffic.live_carlog import CarLog
from traffic.road_surface import LANEGRAPH, RoadSurface


class _Vehicles:
    def __init__(self, cars):
        self.cars = cars            # id -> dict(speed, accel, x, leader)

    def getIDList(self):
        return list(self.cars)

    def getSpeed(self, car):
        return self.cars[car]['speed']

    def getAcceleration(self, car):
        return self.cars[car]['accel']

    def getPosition3D(self, car):
        return (self.cars[car]['x'], 0., 1.)

    def getLeader(self, car, dist):
        return self.cars[car].get('leader')

    def getMinGap(self, car):
        return 2.5

    def getRoadID(self, car):
        return 'sb2'

    def getLaneID(self, car):
        return 'sb2_0'

    def getLanePosition(self, car):
        return self.cars[car]['x']


class _Conn:
    def __init__(self, cars):
        self.vehicle = _Vehicles(cars)


def test_the_log_records_speed_acceleration_jerk_overrides_and_free_road_stops(tmp_path):
    log = CarLog(tmp_path)
    cars = dict(agent_0=dict(speed=20., accel=0., x=0., leader=('main_1', 27.5)),
                main_1=dict(speed=15., accel=0., x=30.),
                agent_1=dict(speed=0., accel=0., x=200.))
    conn = _Conn(cars)
    log.record(.1, conn, dict(agent_0=dict(realized_acceleration=0.)), ['agent_0', 'agent_1'])
    cars['agent_0']['accel'] = -1.
    log.record(.2, conn, dict(agent_0=dict(realized_acceleration=-1., override=True, override_causes=['following'],
                                           requested_acceleration=-.5, applied_acceleration=-1.)), ['agent_0'])
    log.close()
    rows = [json.loads(l) for l in gzip.open(tmp_path / 'policy-cars.jsonl.gz', 'rt')]
    assert len(rows) == 3
    a0 = [r for r in rows if r['car'] == 'agent_0']
    assert a0[0]['jerk_m_s3'] is None and a0[1]['jerk_m_s3'] == pytest.approx(-10.)
    assert a0[0]['gap_m'] == pytest.approx(30.) and a0[0]['headway_s'] == pytest.approx(1.5)
    assert a0[0]['ttc_s'] == pytest.approx(6.)
    assert a0[1]['override'] and a0[1]['override_causes'] == ['following']
    stopped = next(r for r in rows if r['car'] == 'agent_1')
    assert stopped['stopped'] and stopped['stopped_free']
    s = json.loads((tmp_path / 'policy-cars-summary.json').read_text())
    assert s['car_steps'] == 3 and s['overrides'] == 1 and s['stopped_free'] == 1
    assert s['override_causes'] == {'following': 1}
    assert s['safety_overrides'] == 1 and a0[1]['safety_override']


@pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')
def test_heights_come_from_the_model_road_and_keep_to_the_nearest_deck():
    surface = RoadSurface()
    graph = json.loads(LANEGRAPH.read_text(encoding='utf-8'))
    pts = np.vstack([np.asarray(l['pts'], float) for l in graph['lanes']])
    pick = pts[np.random.default_rng(1).integers(0, len(pts), 500)]
    got = surface.height(pick[:, 0] + .3, pick[:, 1] - .2, pick[:, 2] + .8)
    assert np.abs(got - pick[:, 2]).max() < .1
    far = surface.height([1e6], [1e6], [7.])
    assert far[0] == 7.                    # off the road: SUMO's own height is kept
