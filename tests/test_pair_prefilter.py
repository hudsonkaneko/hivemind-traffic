"""Vectorization step 1 (traffic/pair_prefilter.py): pair searches skipped by whole-graph reach give the original's
answers exactly."""
import json
import math
import random
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'
pytestmark = pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')


@pytest.fixture(scope='module')
def graph():
    pytest.importorskip('libsumo')
    from traffic import la_sandbox
    from traffic.la_sandbox import SandboxGraph, priority_reference, sandbox_network
    from traffic.live_loop import cache_lane_graph
    la_sandbox._install()
    directory = sandbox_network(ROOT)
    manifest = json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))
    g = SandboxGraph(str(directory / 'network.net.xml'), 3, reference=priority_reference(ROOT))
    cache_lane_graph(g)
    return g, manifest


def _cars(g, manifest, rng, around, count):
    """Cars on lanes near `around` (the same road, the other carriageway, side roads) with their routes."""
    keep = set(manifest['circulating_edges'])
    lanes = sorted(lid for lid, l in g.lanes.items() if not l['internal'] and l['edge'] in keep)
    near = [a for a, after in g.links.items() if around in after] + list(g.links.get(around, [])) + [around] * 4
    cars = {}
    for k in range(count):
        lane = rng.choice(near) if rng.random() < .6 else rng.choice(lanes)
        if g.lanes[lane]['internal']:
            lane = rng.choice(lanes)
        cars[f'c{k}'] = dict(id=f'c{k}', lane_id=lane, lane_position=rng.uniform(0., g.lanes[lane]['length']),
                             route=tuple(g.lane_route(lane, rng, keep)[0]), length=4.8, speed=rng.uniform(0., 30.))
    return lanes, keep, cars


def test_reach_is_never_longer_than_a_route_search(graph):
    from traffic.i110_policy_interface import LaneGraph
    from traffic.pair_prefilter import reach
    g, manifest = graph
    rng = random.Random(3)
    lanes, keep, _ = _cars(g, manifest, rng, sorted(g.lanes)[0], 0)
    checked = 0
    for lane in rng.sample(lanes, 200):
        route = g.lane_route(lane, rng, keep)[0] + g.lane_route(rng.choice(lanes), rng, keep)[0]
        for forward in (True, False):
            zero = 0. if forward else g.lanes[lane]['length']
            limited = LaneGraph.distances(g, lane, zero, route, forward=forward, limit=600.)
            whole, _ = reach(g, lane, forward, 601.)
            for target, value in limited.items():
                assert target in whole and whole[target] <= value + 1e-9
                checked += 1
    assert checked > 1000


def test_rear_neighbour_with_the_prefilter_is_the_original(graph):
    from traffic import pair_prefilter
    g, manifest = graph
    from environments.i110_merge_env import MergeLaneGraph
    assert MergeLaneGraph.neighbor.prefilter
    original = pair_prefilter._ORIGINAL['neighbor']
    rng = random.Random(9)
    anchors = sorted({entry['target'] for entry in g.yield_entries.values()})
    found = calls = 0
    for _ in range(150):
        around = rng.choice(anchors)
        _, _, cars = _cars(g, manifest, rng, around, 60)
        ego = dict(cars.pop('c0'))
        for lid in (ego['lane_id'], around, *g.links.get(around, [])):
            if g.lanes[lid]['internal'] and rng.random() < .5:
                continue
            position = rng.uniform(0., g.lanes[lid]['length'])
            a = original(g, ego, cars, lid, position, forward=False)
            b = MergeLaneGraph.neighbor(g, ego, cars, lid, position, forward=False)
            assert repr(a) == repr(b), (lid, a, b)
            calls += 1
            found += a is not None
    assert calls > 300 and found > 50
    assert pair_prefilter.COUNTS['rear_shortcut'] > 500 and pair_prefilter.COUNTS['rear_no_road'] > 500


def test_signed_progress_with_the_prefilter_is_the_original(graph):
    from traffic import pair_prefilter
    import traffic.highway_merge_context as merge_module
    g, manifest = graph
    fast = merge_module._signed_progress
    assert fast.prefilter
    original = pair_prefilter._ORIGINAL['signed_progress']
    rng = random.Random(21)
    anchors = sorted({entry['target'] for entry in g.yield_entries.values()})
    found = calls = 0
    for _ in range(300):
        anchor = rng.choice(anchors)
        lanes, keep, cars = _cars(g, manifest, rng, anchor, 30)
        route = g.lane_route(anchor, rng, keep)[0] if not g.lanes[anchor]['internal'] else \
            g.lane_route(rng.choice(lanes), rng, keep)[0]
        for other in cars.values():
            for limit in (400., rng.uniform(400., 1500.), 130.):
                a = original(g, anchor, other, route, limit)
                b = fast(g, anchor, other, route, limit)
                assert repr(a) == repr(b), (anchor, other['lane_id'], limit, a, b)
                calls += 1
                found += a is not None
    assert calls == 27000 and found > 1000
    assert pair_prefilter.COUNTS['progress_shortcut'] > 1000 and pair_prefilter.COUNTS['progress_no_road'] > 1000


def test_merge_context_copy_without_culling_is_the_original(graph):
    """traffic/far_merge_cull's merge_context with no cut-off is highway_flow_context.merge_context exactly."""
    import traffic.highway_flow_context as F
    from traffic import far_merge_cull
    g, manifest = graph
    saved = F.merge_context
    original = far_merge_cull._ORIGINAL.get('merge_context', F.merge_context)
    try:
        F.merge_context = original
        far_merge_cull.install(math.inf)
        copy = F.merge_context
    finally:
        F.merge_context = saved
    rng = random.Random(17)
    anchors = sorted({entry['target'] for entry in g.yield_entries.values()})
    active = 0
    for _ in range(150):
        _, _, cars = _cars(g, manifest, rng, rng.choice(anchors), 40)
        for state in cars.values():
            state.setdefault('lateral_position', 0.)
        for ego in rng.sample(list(cars), 4):
            out = []
            for fn in (original, copy):
                try:
                    out.append(fn(g, cars[ego], cars))
                except ValueError as error:          # the same refusal from both
                    out.append(('ValueError', str(error)))
            a, b = out
            assert repr(a) == repr(b)
            if isinstance(a, tuple):
                continue
            active += bool(a.get('entry_active'))
    assert active > 50
