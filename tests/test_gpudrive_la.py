"""The GPUDrive transfer test on the LA merge corridor: its road pieces, moving goal, sensed cars and steering adapter."""
import math
from pathlib import Path

import numpy as np
import pytest

from traffic import gpudrive_la as G

ROOT = Path(__file__).resolve().parents[1]
NETWORK = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'
needs_corridor = pytest.mark.skipif(not NETWORK.is_file(), reason='the LA Adams corridor network is not built here')


def test_thinning_keeps_the_ends_and_drops_points_on_a_straight_line():
    line = np.array([[0., 0.], [5., 0.], [10., 0.005], [15., 0.], [20., 0.]])
    out = G.reduce_polyline(line)
    assert out.tolist() == [[0., 0.], [20., 0.]]
    bend = np.array([[0., 0.], [10., 0.], [20., 5.]])
    assert len(G.reduce_polyline(bend)) == 3            # the corner's triangle is 25 m^2, far over the 0.1 threshold


def test_the_middle_of_a_box_is_found_from_its_nearest_point():
    # a car 20 m ahead, same heading: the nearest point is the middle of its rear bumper
    cx, cy = G.box_centre(20. - 2.5, 0., 0., 0., 0., 5., 1.8)
    assert abs(cx - 20.) < 1e-6 and abs(cy) < 1e-6
    # a car beside, 3.7 m to the left: the nearest point is on its right side
    cx, cy = G.box_centre(0., 3.7 - .9, 0., 0., 0., 5., 1.8)
    assert abs(cx) < 1e-6 and abs(cy - 3.7) < 1e-6


def test_the_steering_adapter_keeps_the_direction_and_cuts_the_size():
    from experiments.gpudrive_la_test import lateral_steering
    assert lateral_steering(0., 26., 4.8, 3.) == 0. and lateral_steering(math.pi, 26., 4.8, 3.) == 0.
    left = lateral_steering(math.pi / 6., 26., 4.8, 3.)          # one 30 degree step to the left
    assert left > 0. and abs(26. ** 2 * math.tan(left) / 4.8 - 3.) < 1e-9
    right = lateral_steering(5. * math.pi / 6., 26., 4.8, 3.)    # 150 degrees turns right in GPUDrive's bicycle model
    assert abs(right + left) < 1e-9
    slow = lateral_steering(math.pi / 6., 3., 4.8, 3.)           # at 3 m/s the actor's own step is gentler: unchanged
    assert abs(slow - math.pi / 6.) < 1e-9


@needs_corridor
def test_no_road_edge_is_drawn_between_the_ramp_and_the_lane_it_joins():
    m = G.CorridorMap(NETWORK)
    edges = np.array([(r['start'] + r['end']) / 2. for r in m.roads if r['type'] == G.EDGE])
    assert len(edges) and (m.depth(edges) > -.3).all()           # no edge piece lies inside a lane
    kinds = {r['type'] for r in m.roads}
    assert kinds == {G.EDGE, G.LINE, G.LANE}
    assert max(float(np.linalg.norm(r['end'] - r['start'])) for r in m.roads) <= 20. + 1e-6


@needs_corridor
def test_the_goal_moves_ahead_of_the_car_along_its_lane_and_past_the_roads_end():
    m = G.CorridorMap(NETWORK)
    seq = m.lane_sequence('mlk_on_0')
    assert seq[0] == 'mlk_on_0' and seq[-1] == 'sb5_0' and seq[1].startswith(':n1')
    path = G.RoutePath(m, seq)
    x, y = path.point(50.)
    s, offset = path.project(x, y)
    assert abs(s - 50.) < 1e-6 and abs(offset) < 1e-6
    gx, gy = path.goal(x, y, 100.)
    assert abs(path.project(gx, gy)[0] - 150.) < 1e-6
    end = path.point(path.length + 40.)
    assert abs(np.linalg.norm(end - path.points[-1]) - 40.) < 1e-6
    lane, off, _ = m.nearest_lane(x, y)
    assert lane == 'mlk_on_0' and abs(off) < 1e-6


def test_sensed_cars_are_tracks_from_the_sensor_model_and_not_the_true_states():
    fit = ROOT / G.SETTINGS['fit']
    if not fit.is_file():
        pytest.skip('the fitted detection model is not here')
    sensed = G.SensedCars(seed=3)
    out = []
    for step in range(15):                               # a car 25 m ahead in lane, both at 20 m/s
        t = step * .1
        cars = [dict(id='agent_0', x=20. * t, y=0., yaw=0., speed=20., length=4.8, width=1.8),
                dict(id='lead', x=25. + 20. * t, y=0., yaw=0., speed=20., length=4.8, width=1.8)]
        out = sensed.update(t, cars, 'agent_0')
    assert len(out) == 1
    track = out[0]
    assert abs(track['x'] - cars[1]['x']) < 1.5 and abs(track['y']) < 1. and abs(track['speed'] - 20.) < 2.
    assert track['length'] == 5. and track['width'] == 1.8          # a standard box: a point gives no size
    assert (track['x'], track['y']) != (cars[1]['x'], cars[1]['y'])
    assert sensed.summary()['share_of_them_tracked'] > .5
