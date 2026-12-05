"""The LA I-10/I-110 model as a live scene (traffic/la_loop_network.py, traffic/la_live.py).

Checks the network built from the model's lane graph, a short SUMO run of the whole model that keeps every car on
its circulating roads, and a short run of the combined scene with the policy on the Adams on-ramp corridor.
Needs the model's lane graph, netconvert and libsumo; the combined scene also needs the LA corridor networks
(outputs/highway-flow-rl/v12/la-corridors-exact-01, kept out of Git). Skipped without them.
"""
import json
import shutil
import tempfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'
CORRIDOR = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'
pytestmark = pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')


def test_lane_order_and_the_circulating_network():
    from traffic.la_loop_network import circulating_ways, load, sumo_index
    graph, lanes, ways = load()
    assert len(lanes) == 341 and len(ways) == 149
    lane = next(l for l in graph['lanes'] if l['count'] == 5 and l['index'] == 0)
    assert sumo_index(lane) == 4                      # the model's leftmost lane is SUMO's highest index
    circulating = circulating_ways(lanes, ways)
    assert len(circulating) == 117 and sum(len(ways[w]) for w in circulating) == 296
    loops = {w for w in ways if w >= 9000000000}
    assert loops and loops <= circulating             # every elevated loop way circulates


@pytest.fixture(scope='module')
def network():
    pytest.importorskip('libsumo')
    from traffic.la_loop_network import build
    out = ROOT / 'outputs/live-loop/tests'
    out.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(dir=out))
    manifest = build(directory / 'net')
    yield directory, manifest
    shutil.rmtree(directory, ignore_errors=True)


def test_build_matches_the_lane_graph(network):
    directory, manifest = network
    assert manifest['circulating_lanes'] == 296 and manifest['lanes'] == 341
    saved = json.loads((directory / 'net/manifest.json').read_text(encoding='utf-8'))
    assert saved['circulating_edges'] == manifest['circulating_edges']
    from traffic.la_loop_network import extend_route
    import random
    rng = random.Random(1)
    keep = set(manifest['circulating_edges'])
    for edge in manifest['circulating_edges'][:20]:
        route = extend_route(manifest, [edge], rng)
        assert len(route) == 16 and set(route) <= keep
        assert all(b in manifest['successors'][a] for a, b in zip(route, route[1:]))


def test_whole_model_circulates_without_collisions(network):
    import traffic.la_live as la
    directory, _ = network
    original = la.NETWORK_DIR
    la.NETWORK_DIR = str((directory / 'net').relative_to(ROOT)).replace('\\', '/')
    try:
        scene = la.LaLoop(directory / 'run', total=600, ours=6, seed=2)
        try:
            for _ in range(600):
                scene.step()
            frame = scene.frame()
            keep = set(scene.manifest['circulating_edges'])
            roads = {scene.conn.vehicle.getRoadID(v) for v in scene.conn.vehicle.getIDList()}
            assert {r for r in roads if not r.startswith(':')} <= keep
            assert frame['health']['collisions'] == 0 and frame['health']['teleports'] == 0
            assert len(frame['cars']) >= 590 and frame['ours_on_road'] == 6
            assert frame['density']['loop']['per_km_lane'] > 3 and frame['density']['interchange']['per_km_lane'] > 3
            scene.set_total(800)
            for _ in range(30):
                scene.step()
            assert scene.present() == 800
        finally:
            scene.close()
    finally:
        la.NETWORK_DIR = original


@pytest.mark.skipif(not CORRIDOR.exists(), reason='the LA corridor networks are not in this checkout')
def test_policy_drives_the_adams_corridor_inside_the_model(network):
    from traffic.la_live import LaPolicyLoop
    directory, _ = network
    scene = LaPolicyLoop(directory / 'combined', total=800, ours=8, seed=3)
    try:
        for _ in range(200):
            scene.step()
        frame = scene.frame()
        assert frame['health']['decisions'] > 0 and frame['ours_on_road'] == 8
        assert frame['health']['collisions'] == 0
        ours = [c for c in frame['cars'] if c[6]]
        assert len(ours) == 8
        # our cars are on the model's southbound CA-110 at Adams (model coordinates, metres)
        assert all(-200 < c[1] < 100 and -800 < c[2] < 200 for c in ours)
        # no background car is drawn on the corridor's roads
        bg = scene.background.conn.vehicle
        drawn = {c[0][3:] for c in frame['cars'] if c[0].startswith('bg:')}
        assert not any(bg.getRoadID(v) in scene.hidden for v in drawn)
    finally:
        scene.close()


def test_corridor_table_points_at_each_corridors_own_files():
    from traffic.la_live import (BENCHMARK_CORRIDORS, CORRIDORS, LIVE_CORRIDORS, corridor_manifest, corridor_network,
                                 corridor_ways)
    assert CORRIDORS['adams'][:2] == ('la-110-sb-adams-onramp', 20)
    assert CORRIDORS['pasadena'][:2] == ('la-110-nb-pasadena-onramp', 0)
    for name, (corridor, row, folder) in CORRIDORS.items():
        assert corridor_manifest(corridor) == f'{folder}/{corridor}/corridor-manifest.json'
        if not (ROOT / corridor_manifest(corridor)).exists():
            continue
        assert corridor_ways(ROOT, corridor)
        network = corridor_network(ROOT, corridor)
        if folder == BENCHMARK_CORRIDORS:
            assert network is None            # the row's own network
        else:
            assert folder == LIVE_CORRIDORS and (ROOT / network[0]).exists() and len(network[1]) == 64
