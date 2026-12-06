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
    for _ in range(450):                      # 45 s: a car at 16 m/s covers the ~750 m road and comes back
        loop.step()
    env = loop.env
    assert loop.health['collisions'] == 0
    assert env._loop['recycled'] > 0
    assert all(v['cars'] > 0 for v in section_density(env).values())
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
        lane = SimpleNamespace(getMaxSpeed=lambda _: limit, getLength=lambda _: length, getShape=lambda _: shape)
        return SimpleNamespace(conn=SimpleNamespace(lane=lane))
    short = L.LiveLoopEnv._rejoin_speed(env(37., 20.1), 'ramp')
    assert math.isclose(float(short), math.sqrt(2 * L.RAMP_ENTRY_BRAKE_M_S2 * 37.), abs_tol=.01)
    assert L.LiveLoopEnv._rejoin_speed(env(193., 20.1), 'ramp') == 'max'      # Adams: above the ramp's limit
    assert L.LiveLoopEnv._rejoin_speed(env(37., 20.1), 'main_0') == 'max'
    # a ramp starting on a 50 m radius curve: no faster than the curve rule's speed there, sqrt(2.5 x 50) = 11.2 m/s
    arc = [(50. * math.sin(k / 50.), 50. * (1. - math.cos(k / 50.))) for k in range(0, 101, 2)]
    arc += [(arc[-1][0] + k * math.cos(2.), arc[-1][1] + k * math.sin(2.)) for k in range(5, 301, 5)]
    curved = float(L.LiveLoopEnv._rejoin_speed(env(400., 25., arc), 'ramp'))
    assert 10. < curved < 12.5
