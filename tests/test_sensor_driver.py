"""The driver on sensed data (traffic/sensor_driver.py): placing a track on the map and turning it into the car state
the driver reads. The drive itself is checked in SUMO (documentation/sensor-driver-v01.md), not here."""
import numpy as np
import pytest

from traffic import sensor_driver as D


class _Lane:
    def __init__(self, shapes):
        self.shapes = shapes

    def getShape(self, lane):
        return self.shapes[lane]

    def getWidth(self, lane):
        return 3.6

    def getMaxSpeed(self, lane):
        return 29.

class _Graph:
    def __init__(self, lanes):
        self.lanes, self.bindings = lanes, {}

    def identity(self, lane):
        return dict(kind='through', index_from_right=self.lanes[lane]['index'])


class _Env:
    """Two lanes going east, 200 m, 3.6 m apart; SUMO says each is 220 m long (its lengths need not match drawings)."""

    def __init__(self):
        shapes = {'e_0': [(0., 0.), (100., 0.), (200., 0.)], 'e_1': [(0., 3.6), (200., 3.6)]}
        self.graph = _Graph({k: dict(length=220., edge='e', index=i, internal=False)
                             for i, k in enumerate(sorted(shapes))})
        self.conn = type('Conn', (), dict(lane=_Lane(shapes)))()


def tracks(*rows):
    a = np.array(rows, float).reshape(-1, 4)
    return dict(id=np.arange(len(a)) + 7, x=a[:, 0], y=a[:, 1], vx=a[:, 2], vy=a[:, 3],
                coasted_s=np.zeros(len(a)), hits=np.full(len(a), 5))


def test_a_point_is_placed_on_the_nearest_lane_at_sumos_position_along_it():
    lanes = D.LaneMap(_Env())
    lane, along, left, off, ux, uy = lanes.match([50., 150., 150.], [.5, 3., -9.])
    assert [lanes.ids[k] for k in lane] == ['e_0', 'e_1', 'e_0']
    assert along == pytest.approx([55., 165., 165.])               # 220 m of lane over 200 m of drawing
    assert left == pytest.approx([.5, -.6, -9.]) and off == pytest.approx([.5, .6, 9.])
    assert ux == pytest.approx(1.) and uy == pytest.approx(0.)


def test_a_track_becomes_a_car_state_with_its_front_bumper_estimated_from_which_side_it_is_seen():
    env = _Env()
    lanes = D.LaneMap(env)
    ego = (100., 0.)
    states, off = D.track_states(lanes, env.graph, lambda lane: ('e',), ego, 'agent_3',
                                 tracks((130., 0., 20., 0.), (60., 3.6, 25., 1.), (101., 3.6, 22., 0.), (100., 40., 0., 0.)))
    assert off == 1 and sorted(states) == ['trk:agent_3:7', 'trk:agent_3:8', 'trk:agent_3:9']
    ahead, behind, beside = (states[f'trk:agent_3:{k}'] for k in (7, 8, 9))
    # ahead: the point is its rear bumper, so its front is a car length further on
    assert ahead['lane_id'] == 'e_0' and ahead['lane_position'] == pytest.approx(130. * 1.1 + 5.)
    assert ahead['speed'] == pytest.approx(20.) and ahead['length'] == 5. and ahead['route'] == ('e',)
    # behind: the point is its front bumper; its speed is the part along the lane
    assert behind['lane_id'] == 'e_1' and behind['lane_position'] == pytest.approx(60. * 1.1)
    assert behind['speed'] == pytest.approx(25.)
    # beside: half a length
    assert beside['lane_position'] == pytest.approx(101. * 1.1 + 2.5)
    for state in states.values():                                  # every field the driver reads is there
        assert {'id', 'x', 'y', 'lane_id', 'lane_position', 'route', 'speed', 'acceleration', 'distance',
                'allowed_speed', 'length', 'lateral_position', 'lateral_speed', 'angle', 'lane_width',
                'lane_identity'} <= set(state)
        assert state['angle'] == pytest.approx(90.)                 # east, as SUMO's compass angle


def test_a_point_on_a_cars_outline_is_at_distance_zero_and_one_beside_it_is_not():
    d = D.outline_distance(np.array([0., 3., 0.]), np.array([0., 0., 2.]), np.array([0.]), np.array([0.]),
                           np.array([0.]), np.array([5.]), np.array([1.8]))
    assert d[:, 0] == pytest.approx([0., .5, 1.1])


def test_both_driver_names_are_registered_with_v05s_settings():
    from experiments import hivemind_pool as P
    assert P.DRIVERS[P.SENSORS] == P.DRIVERS[P.V05] == P.DRIVERS[P.SENSE_TRUTH]
    assert D.Sensed.sensing == 'sensors' and D.SensedTruth.sensing == 'truth'
    assert issubclass(D.Sensed, D.H.RuleExpert)
