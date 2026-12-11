"""The loop physics server's road-height path (scripts/live_physics_loop_server.py) without Isaac Sim: the server
object is made without build(), its surface is filled from the model's lane graph (all 341 lanes, as the whole-loop
manifest gives it), and a placed car's pose is kept instead of written to PhysX. Checked where two roads cross 7 m
apart: the build check, the spawn (level from the pose's z, an error naming the car without one, a refusal before
anything is placed), the per-tick slope and the heights of the boxes drawn in a still. Skipped when the lane graphs
are not on disk.

    python -m pytest tests/test_live_physics_loop_server.py -q
"""
import argparse
import json
import math
from pathlib import Path

import pytest

from scripts import live_physics_loop_server as L
from traffic.physical_controller import VehicleSpec

S = L.S
ROOT = Path(__file__).resolve().parents[1]
GRAPHS = dict(model=ROOT / 'highway_usd/la_10_110/lanegraph.json',
              smooth=ROOT / 'highway_usd/la_10_110_smooth/lanegraph.json')
UPPER = '148356685_1'       # a lane 14.15 m high where another road passes 7 m under it (the same in both lane graphs)
REST_M, BUMPER_M = 1., 2.4085     # the vehicle package's chassis rest height and front bumper ahead of its origin


class _Offline:
    """A server without PhysX: a placed car's pose is kept, nothing is braked."""

    def teleport(self, vehicle, pose7, velocity, wheel_speed):
        self.placed = pose7

    def brake(self, vehicle):
        pass


class OfflineLoop(_Offline, L.LoopServer):
    pass


class OfflineStock(_Offline, S.Server):
    pass


def by_hand(cls, surface):
    """What build() leaves behind that the height path reads, without Isaac."""
    server = cls(argparse.Namespace(output=Path('unused'), bias_start='zero', spawn_slip=1))
    server.surface = S.BatchSurface(surface)
    server.rest, server.gains, server.axles = REST_M, S.LIVE_CONTROLLERS['c3'], dict(front_x_m=1.5, rear_x_m=-1.5)
    server.spec = VehicleSpec(mass_kg=2500., wheelbase_m=3., front_bumper_m=BUMPER_M, rear_axle_m=1.5,
                              wheel_radius_m=.4017, max_drive_nm_per_wheel=700., max_brake_nm_per_wheel=1500.)
    server.slots, server.free = ['slot 0', 'slot 1'], [0, 1]
    return server


@pytest.fixture(scope='module', params=sorted(GRAPHS))
def scene(request):
    path = GRAPHS[request.param]
    if not path.is_file():
        pytest.skip(f'{path} is not on disk')
    graph = json.loads(path.read_text(encoding='utf-8'))
    surface = {lane['id']: dict(points=[tuple(map(float, p)) for p in lane['pts']]) for lane in graph['lanes']}
    way = {lane['id']: lane['way'] for lane in graph['lanes']}
    loop, stock = by_hand(OfflineLoop, surface), by_hand(OfflineStock, surface)
    record = loop.use_level_surface()
    alone = by_hand(OfflineStock, {k: v for k, v in surface.items() if way[k] == way[UPPER]})    # the lane's own way
    points = surface[UPPER]['points']
    heights = stock.surface.heights([p[0] for p in points], [p[1] for p in points], limit=None)
    i = max(range(len(points) - 1), key=lambda k: abs(heights[k] - points[k][2]))    # the vertex over the other road
    assert abs(heights[i] - points[i][2]) > 5.          # the stock lookup gives the road underneath there
    yaw = math.atan2(points[i + 1][1] - points[i][1], points[i + 1][0] - points[i][0])
    return dict(loop=loop, stock=stock, alone=alone, record=record, at=points[i], yaw=yaw)


def fresh(server):
    server.free, server.agent_slot, server.controllers, server.events = [0, 1], {}, {}, []
    return server


def pose(scene, **changes):
    """SUMO's front-bumper pose of a car whose chassis origin is over the crossing, heading along the upper lane."""
    x, y, z = scene['at']
    out = dict(x=x + BUMPER_M * math.cos(scene['yaw']), y=y + BUMPER_M * math.sin(scene['yaw']),
               angle=(90. - math.degrees(scene['yaw'])) % 360., speed=25., time=0., z=z)
    out.update(changes)
    return out


def test_the_build_check_passes_on_the_whole_model(scene):
    record = scene['record']
    assert record['surface_lookup'] == L.SURFACE_LOOKUP and record['surface_lanes'] == 341
    assert record['surface_lookup_check']['worst_own_height_error_m'] < 1e-3
    assert record['surface_lookup_check']['no_hint_differs_from_stock_m'] == 0.


def test_a_spawn_takes_the_level_from_the_pose(scene):
    loop, z = fresh(scene['loop']), scene['at'][2]
    loop.spawn('agent_7', pose(scene), first_command=0.)
    event = loop.events[-1]
    assert event['height_hint'] == z and abs(event['road_height'] - z) < .05
    assert abs(loop.placed[2] - (z + REST_M)) < .05 and loop.agent_slot == {'agent_7': 0}
    assert loop.surface.hint is None                       # the hint ends with the spawn
    # the same car sent with the height of the road underneath is placed on that road
    loop.spawn('agent_8', pose(scene, z=z - 7.), first_command=0.)
    assert abs(loop.events[-1]['road_height'] - (z - 7.)) < L.SPAWN_LEVEL_M


@pytest.mark.parametrize('z', ['absent', None, 'x', float('nan'), True])
def test_a_spawn_without_a_numeric_height_names_the_car(scene, z):
    loop = fresh(scene['loop'])
    sent = pose(scene, z=z)
    if z == 'absent':
        del sent['z']
    lookups = dict(loop.surface.counts)
    with pytest.raises(RuntimeError, match='agent_7.*no numeric road height'):
        loop.spawn('agent_7', sent, first_command=0.)
    assert loop.free == [0, 1] and not loop.events and not loop.agent_slot      # nothing was placed
    assert loop.surface.counts == lookups                                       # and no lookup was made, stock or not


def test_a_spawn_between_two_levels_is_refused(scene):
    loop = fresh(scene['loop'])
    loop.placed = None
    with pytest.raises(RuntimeError, match='agent_7.*another level'):
        loop.spawn('agent_7', pose(scene, z=scene['at'][2] - 3.), first_command=0.)
    # refused before the stock spawn took a slot: nothing was placed, and the next car gets slot 0
    assert loop.free == [0, 1] and not loop.events and not loop.agent_slot and loop.placed is None
    loop.spawn('agent_8', pose(scene), first_command=0.)
    assert loop.agent_slot == {'agent_8': 0}


def test_the_boxes_of_a_still_stand_on_their_own_level(scene):
    loop = scene['loop']
    x, y, z = scene['at']
    car = lambda name, turned=0., **more: dict(id=name, x=x, y=y, length=4.8, width=1.8, **more,
                                               angle=(90. - math.degrees(scene['yaw'] + turned)) % 360.)
    # the road underneath crosses at 87 degrees: its car heads a quarter turn from the upper lane's
    cars = [car('upper', z=z), car('lower', math.pi / 2., z=z - 7.), car('no_z'), car('nan_z', z=float('nan')),
            dict(car('far', z=z), x=x + 5000.)]                               # 5 km from every lane of the model
    present, left_out = loop.background_heights(cars)
    assert sorted(present) == ['lower', 'upper'] and left_out == dict(without_height=2, off_the_model_road=1)
    assert abs(present['upper'][3] - z) < .05 and abs(present['upper'][4] - z) < .5       # front, and 4.8 m behind
    assert abs(present['lower'][3] - (z - 7.)) < L.SPAWN_LEVEL_M                           # the road underneath
    assert present['upper'][2] == 4.8 and abs(present['upper'][1] - scene['yaw']) < 1e-9
    assert loop.background_heights([]) == ({}, dict(without_height=0, off_the_model_road=0))
    # the stock lookup, which the stock place_background uses, puts the upper road's car on the road underneath
    stock = scene['stock'].surface.heights([x], [y])[0]
    assert abs(stock - z) > 5.


def test_the_slope_under_a_car_is_its_own_roads(scene):
    loop, stock, alone = scene['loop'], scene['stock'], scene['alone']
    x, y, z = scene['at']
    before = dict(loop.off_level)
    for off in (0., .3, .7):                               # on the lane centre and to its left
        state = dict(x=x - off * math.sin(scene['yaw']), y=y + off * math.cos(scene['yaw']), yaw=scene['yaw'],
                     speed=25., chassis=[x, y, z + REST_M])
        level, own = loop.road_grades([state])[0], S.Server.road_grades(alone, [state])[0]
        assert abs(level - own) < 1e-4
        if off:                                            # the stock lookup on the whole model: a slope not there
            assert abs(S.Server.road_grades(stock, [state])[0] - own) > .5
    assert loop.off_level['car_ticks'] == before['car_ticks'] and loop.off_level['worst_m'] < .05
    assert loop.road_grades([]) == []
