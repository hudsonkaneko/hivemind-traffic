"""The loop road check (experiments/loop_physics_road_check.py) on a road made up for the test: one straight lane
with a hole under the left wheel track, a second deck 5 cm proud under the right one and a wall inside the body's
width, then a junction lane and a clean lane. No simulator, no file of the repository's model or of outputs/.

    python -m pytest tests/test_loop_physics_road_check.py -q
"""
import json

import numpy as np
import pytest

from experiments import loop_physics_road_check as C

NETWORK = """<net>
    <edge id="w1" from="a" to="n1"><lane id="w1_0" index="0" length="100.00" shape="0,0,0 100,0,0"/></edge>
    <edge id=":n1_0" function="internal">
        <lane id=":n1_0_0" index="0" length="8.00" shape="100,0,0 104,0,0 108,0,0"/>
    </edge>
    <edge id="w2" from="n1" to="a"><lane id="w2_0" index="0" length="50.00" shape="108,0,0 158,0,0"/></edge>
    <connection from="w1" to="w2" fromLane="0" toLane="0" via=":n1_0_0"/>
    <connection from=":n1_0" to="w2" fromLane="0" toLane="0"/>
    <connection from="w2" to="w1" fromLane="0" toLane="0"/>
</net>
"""


def _mesh(name, quads):
    points = [corner for quad in quads for corner in quad]
    return '\n'.join([
        f'            def Mesh "{name}"', '            {',
        f'                int[] faceVertexCounts = [{", ".join("4" for _ in quads)}]',
        f'                int[] faceVertexIndices = [{", ".join(str(k) for k in range(len(points)))}]',
        f'                point3f[] points = [{", ".join(f"({x}, {y}, {z})" for x, y, z in points)}]',
        '            }'])


def _flat(x0, x1, y0, y1, z=0.):
    return [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]


@pytest.fixture(scope='module')
def world(tmp_path_factory):
    root = tmp_path_factory.mktemp('loop-road-check')
    (root / 'network.net.xml').write_text(NETWORK, encoding='utf-8')
    (root / 'manifest.json').write_text(json.dumps(dict(circulating_edges=['w1', 'w2'])), encoding='utf-8')
    deck = [_flat(x, x + 5., -3., .5 if x == 40. else 3.) for x in np.arange(-5., 165., 5.)]   # a hole at 40 to 45
    proud = [_flat(10., 15., -3., -.5, .05)]                                                   # under the right track
    wall = [[(70., -1., 0.), (80., -1., 0.), (80., -1., 1.), (70., -1., 1.)], _flat(70., 80., -1.3, -1., 1.),
            [(70., -1.3, 0.), (80., -1.3, 0.), (80., -1.3, 1.), (70., -1.3, 1.)]]
    roads = ['#usda 1.0', 'def Xform "World"', '{', '    def Xform "Freeway"', '    {',
             '        def Xform "Road_1"', '        {', _mesh('Deck', deck), _mesh('Barrier', wall), '        }',
             '        def Xform "Road_2"', '        {', _mesh('Deck', proud), '        }', '    }', '}']
    (root / 'roads.usda').write_text('\n'.join(roads) + '\n', encoding='utf-8')
    graph = dict(lanes=[dict(way=1, pts=[[0., 0., 0.], [100., 0., 0.]]),
                        dict(way=2, pts=[[100., 0., 0.], [158., 0., 0.]])])
    (root / 'lanegraph.json').write_text(json.dumps(graph), encoding='utf-8')
    table = C.sweep(root=root, network='network.net.xml', roads='roads.usda', rounded='none.usda',
                    lane_graph='lanegraph.json', lane_graph_rounded='none.json', log=lambda text: None)
    return root, json.loads(json.dumps(table))           # as it is read back from the file


def _faults(table, lane, kind, road='model'):
    return [f for f in table['lanes'][lane][road].get('faults', ()) if f['kind'] == kind]


def test_the_sweep_finds_the_hole_the_proud_deck_and_the_wall(world):
    _, table = world
    assert table['lanes_checked']['circulating'] == 2 and table['lanes_checked']['junction'] == 1
    assert table['lanes']['w2_0']['verdict'] == 'ok' and table['lanes'][':n1_0_0']['verdict'] == 'ok'
    (hole,) = _faults(table, 'w1_0', 'no_deck')
    assert 40. <= hole['s0'] <= 40.25 and 44.75 <= hole['s1'] <= 45.
    (raised,) = _faults(table, 'w1_0', 'raised')
    assert 10. <= raised['s0'] <= 10.25 and 14.75 <= raised['s1'] <= 15.
    steps = _faults(table, 'w1_0', 'step')
    assert len(steps) == 2 and all(step['one_sided'] for step in steps)
    assert sorted(round(abs(step['step_cm'])) for step in steps) == [5, 5]
    walls = [f for f in _faults(table, 'w1_0', 'barrier') if not f.get('margin_only')]
    assert len(walls) == 1 and 69.5 <= walls[0]['s0'] <= 70. and 80. <= walls[0]['s1'] <= 80.5
    assert table['lanes']['w1_0']['model']['barrier_nearest_m'] == pytest.approx(1., abs=1e-6)
    edge = table['lanes']['w1_0']['model']['body_edge_to_barrier_m']
    assert edge == pytest.approx(1. - C.PHYSX_HALF_WIDTH_M, abs=1e-3)
    assert table['lanes']['w1_0']['model']['model_lane_most_m'] == pytest.approx(0., abs=1e-6)


def test_bad_place_answers_with_the_margins(world):
    _, table = world
    assert C.bad_place('w1_0', 75., table) == 'barrier'
    assert C.bad_place('w1_0', 65., table) == 'barrier' and C.bad_place('w1_0', 60., table) is None     # 6 m before
    assert C.bad_place('w1_0', 85., table) == 'barrier' and C.bad_place('w1_0', 90., table) is None     # 6 m after
    assert C.bad_place('w1_0', 42., table) == 'no_deck'
    assert C.bad_place('w1_0', 12., table) == 'raised+step'
    assert C.bad_place('w1_0', 30., table) is None and C.bad_place('w2_0', 10., table) is None
    assert C.bad_place('no such lane', 1., table) is None


def test_a_stretch_is_carried_over_the_lanes_ends():
    lanes = {'a_0': dict(length=10.), 'a_1': dict(length=10.), ':j_0': dict(length=4.), ':j_1': dict(length=4.),
             'b_0': dict(length=30.)}
    net = dict(lanes=lanes, ahead={'a_0': [':j_0'], 'a_1': [':j_1'], ':j_0': ['b_0'], ':j_1': ['b_0'], 'b_0': []},
               behind={'a_0': [], 'a_1': [], ':j_0': ['a_0'], ':j_1': ['a_1'], 'b_0': [':j_0', ':j_1']})
    rows = C.spread(net, ':j_1', 3., 4., before=6., after=6.)
    assert (':j_1', 0., 4., 'at', None) in rows
    assert ('a_1', 7., 10., 'before', ':j_1') in rows and ('b_0', 0., 6., 'after', ':j_1') in rows
    assert not any(row[0] in ('a_0', ':j_0') for row in rows)
    detail = [dict(lane=lane, s0=s0, s1=s1, reason='barrier', part=part, fault_lane=':j_1', fault_s0=3., fault_s1=4.,
                   margin_only=False, roads=['model'], **({'next_lane': other} if part == 'before' else
                                                          {'previous_lane': other} if part == 'after' else {}))
              for lane, s0, s1, part, other in rows]
    table = dict(avoid_detail=detail)
    assert C.bad_place('b_0', 3., table) == 'barrier'                        # unknown where it came from: counts
    assert C.bad_place('b_0', 3., table, came_from=':j_1') == 'barrier'
    assert C.bad_place('b_0', 3., table, came_from=':j_0') is None           # it did not pass the place
    assert C.bad_place('b_0', 7., table) is None
    assert C.bad_place('a_1', 8., table, goes_to=':j_1') == 'barrier'


def test_kinks_and_lane_positions():
    lane = dict(length=10.59, shape=np.array([[0., 0., 0.], [10., 0., 0.], [20., 5., 0.]]))
    ((s, degrees),) = C.kinks(lane)
    assert degrees == pytest.approx(26.565, abs=1e-3)
    assert s == pytest.approx(10. * 10.59 / (10. + np.hypot(10., 5.)))       # scaled as a lane position is
    short = dict(length=50., shape=np.array([[0., 0., 0.], [100., 0., 0.]]))
    xyz, direction, left = C.lane_points(short, [25.])
    assert xyz[0] == pytest.approx([50., 0., 0.]) and left[0] == pytest.approx([0., 1.])
    assert C.lane_position(short, 50., 2.) == pytest.approx((25., 2.))


def _run(folder, cars, lanes, visits, places=None):
    """A saved run: `visits` {car: [(lane, first step, last step)]} of 0.1 s steps, the rest on junction lanes."""
    folder.mkdir()
    lane = np.full((300, len(cars)), -1, np.int16)
    for car, rows in visits.items():
        for name, first, last in rows:
            lane[first:last + 1, cars.index(car)] = lanes.index(name)
    np.savez(folder / 'traces.npz', ids=np.array(cars), lanes=np.array(lanes), lane=lane)
    (folder / 'cars.csv').write_text('car,who\n' + ''.join(f'{car},policy\n' for car in cars), encoding='utf-8')
    if places is not None:
        t = .3 + .2 * np.arange(149)
        xy = np.stack([np.column_stack([places[car](t), np.zeros(len(t))]) for car in cars], axis=1)
        np.savez(folder / 'positions.npz', ids=np.array(cars), t=t, xy=xy)
    return folder


def test_choose_cars_ranks_by_the_saved_path(world):
    root, table = world
    cars, lanes = ['agent_0', 'agent_1', 'agent_2'], ['w1_0', 'w2_0']
    visits = {'agent_0': [('w1_0', 0, 199), ('w2_0', 210, 299)],        # the whole bad lane
              'agent_1': [('w2_0', 0, 299)],                            # the clean lane only
              'agent_2': [('w1_0', 0, 299)]}                            # the bad lane, but standing at 27.6 m
    whole = C.choose_cars(_run(root / 'run-a', cars, lanes, visits), 2, table, root=root, network='network.net.xml')
    assert whole['clean'] == ['agent_1'] and whole['chosen'][0] == 'agent_1' and not whole['chosen_all_clean']
    # a place read every 0.2 s is taken 6 m wide either way, and the places' own margins reach to 21.25 and 34 m
    places = {'agent_0': lambda t: 5. * t, 'agent_1': lambda t: 108. + t, 'agent_2': lambda t: 27.6 + 0. * t}
    cut = C.choose_cars(_run(root / 'run-b', cars, lanes, visits, places), 2, table, root=root,
                        network='network.net.xml')
    assert cut['clean'] == ['agent_1', 'agent_2'] and cut['chosen_all_clean']
    kinds = {hit['reason'] for row in cut['cars'] if row['car'] == 'agent_0' for hit in row['avoided_places']}
    assert kinds == {'barrier', 'no_deck', 'raised', 'step'}
    both = C.clean_in_all([root / 'run-a', root / 'run-b'], 2, table, root=root, network='network.net.xml')
    assert both['clean_in_all'] == ['agent_1'] and both['clean_count'] == 1
