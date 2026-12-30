"""Lanes of one way drawn side by side in the live view (traffic/lane_sections.py): view only, no SUMO needed."""
import math

import numpy as np
import pytest

from traffic import lane_sections as L

WIDTH = 3.2


def bend(offset, straight=300., radius=100., turn=math.pi, step=2.):
    """A line straight north for `straight` m, then a left U-turn of `radius` (centre line, like the model's return
    loops), then straight south, moved `offset` m to the right of the centre line (positive: the outer lane)."""
    pts = [(offset, y) for y in np.arange(0., straight, step)]
    r = radius + offset
    for a in np.arange(0., turn, step / radius):
        pts.append((-radius + r * math.cos(a), straight + r * math.sin(a)))
    ex, ey = -radius + r * math.cos(turn), straight + r * math.sin(turn)
    for d in np.arange(0., straight + step, step):
        pts.append((ex - d * math.sin(turn), ey + d * math.cos(turn)))
    return [(float(x), float(y), 0.) for x, y in pts]


def line_length(shape):
    p = np.asarray(shape)
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def network(tmp_path):
    """A three-lane bend (SUMO lane 0 is the rightmost, here the outer lane), all lanes the centre line's length as
    SUMO's netconvert gives them, and a single-lane way."""
    centre = line_length(bend(0.))
    lanes = ''.join(f'<lane id="w1_{i}" index="{i}" speed="29" length="{centre:.2f}" shape="'
                    + ' '.join(f'{x:.2f},{y:.2f},{z:.2f}' for x, y, z in bend((1 - i) * WIDTH)) + '"/>'
                    for i in range(3))
    path = tmp_path / 'bend.net.xml'
    path.write_text('<net><edge id="w1" from="a" to="b">' + lanes + '</edge>'
                    '<edge id="w2" from="b" to="c"><lane id="w2_0" index="0" speed="29" length="50.00" '
                    'shape="0.00,0.00,0.00 0.00,50.00,0.00"/></edge></net>', encoding='utf-8')
    return path, centre


def sumo_point(lane, length, pos):
    """Where SUMO draws a car at `pos` on a lane: in proportion along the lane's line."""
    pts, arcs = L._arcs(lane)
    return L._at(pts, arcs, [pos * arcs[-1] / length])[0, :2]


def test_sumo_puts_one_position_at_different_places_on_two_lanes(tmp_path):
    _path, centre = network(tmp_path)
    pos = 300. + 100. * math.pi           # the end of the turn: the outer lane's extra length is all behind
    outer, middle = sumo_point(bend(WIDTH), centre, pos), sumo_point(bend(0.), centre, pos)
    gap = outer - middle
    along = abs(gap[1])                       # the road runs south here: a gap in y is along the road
    assert along > 3., 'the case this module exists for: a lane change here jumps the car along the road'


def test_every_lane_is_drawn_at_the_middle_lanes_cross_section(tmp_path):
    path, centre = network(tmp_path)
    s = L.LaneSections(path)
    assert set(s.lanes) == {'w1_0', 'w1_2'}   # the middle lane is the reference, the single-lane way needs nothing
    for pos in (100., 300., 400., 614., 700., 850.):
        drawn = {}
        for i in range(3):
            p = sumo_point(bend((1 - i) * WIDTH), centre, pos)
            drawn[i] = p + s.shifts([f'w1_{i}'], [pos])[0]
        for i in (0, 2):
            assert np.linalg.norm(drawn[i] - drawn[1]) == pytest.approx(WIDTH, abs=.05)
        # beside each other: the three drawn points lie on one line across the road
        across = drawn[0] - drawn[2]
        assert np.linalg.norm(across) == pytest.approx(2 * WIDTH, abs=.1)


def test_shift_fades_to_nothing_at_both_ends_of_a_lane(tmp_path):
    path, centre = network(tmp_path)
    s = L.LaneSections(path)
    for lane in ('w1_0', 'w1_2'):
        assert np.abs(s.shifts([lane], [0.])).max() < 1e-5
        assert np.abs(s.shifts([lane], [centre])).max() < 1e-5
        assert np.abs(s.shifts([lane], [300. + 100. * math.pi])).max() > 3.   # the end of the turn


def test_a_lane_change_half_way_no_longer_jumps_the_car(tmp_path):
    """SUMO moves a changing car to the other lane half-way across, position kept: its lateral offset flips from
    +W/2 on the old lane to -W/2 on the new one. Drawn with the shifts, the car stays put along the road."""
    path, centre = network(tmp_path)
    s = L.LaneSections(path)
    pos = 300. + 100. * math.pi
    before = sumo_point(bend(WIDTH), centre, pos) + s.shifts(['w1_0'], [pos])[0]
    after = sumo_point(bend(0.), centre, pos) + s.shifts(['w1_1'], [pos])[0]
    assert np.linalg.norm(before - after) == pytest.approx(WIDTH, abs=.05)   # only the lane width across, as drawn
    unshifted = np.linalg.norm(sumo_point(bend(WIDTH), centre, pos) - sumo_point(bend(0.), centre, pos))
    assert unshifted > WIDTH + 1.   # 3.3 m along the road and the lane width across


class FakeVehicle:
    def __init__(self, where):
        self.where = where

    def getLaneID(self, vid):
        return self.where[vid][0]

    def getLanePosition(self, vid):
        return self.where[vid][1]


def test_frame_rows_are_moved_in_place_and_others_left_alone(tmp_path):
    path, centre = network(tmp_path)
    pos = 614.
    x, y = sumo_point(bend(WIDTH), centre, pos)
    cars = [['a', float(x), float(y), 1., 90., 25., 1, 0], ['b', 0., 10., 1., 0., 20., 0, 0],
            ['c', 1., 2., 3., 0., 0., 0, 0]]
    vehicle = FakeVehicle({'a': ('w1_0', pos), 'b': ('w2_0', 10.), 'c': (':j_0_0', 1.)})
    out = L.along_lane_sections(cars, vehicle, path)
    assert out is cars
    shift = L.sections_for(path).shifts(['w1_0'], [pos])[0]
    assert cars[0][1] == pytest.approx(x + shift[0], abs=1e-3) and cars[0][2] == pytest.approx(y + shift[1], abs=1e-3)
    assert cars[1][:4] == ['b', 0., 10., 1.] and cars[2][:4] == ['c', 1., 2., 3.]
    assert L.along_lane_sections([], vehicle, path) == []


def test_the_scenes_states_stand_in_for_sumo_calls(tmp_path):
    path, centre = network(tmp_path)
    x, y = sumo_point(bend(WIDTH), centre, 614.)

    class NoCalls:
        def __getattr__(self, name):
            raise AssertionError('asked SUMO although the states had the car')

    cars = [['a', float(x), float(y), 1., 90., 25., 1, 0]]
    L.along_lane_sections(cars, NoCalls(), path, states={'a': dict(lane_id='w1_0', lane_position=614.)})
    shift = L.sections_for(path).shifts(['w1_0'], [614.])[0]
    assert cars[0][1] == pytest.approx(x + shift[0], abs=1e-3) and cars[0][2] == pytest.approx(y + shift[1], abs=1e-3)
