"""Speed-ups for the LA sandbox at thousands of policy cars (documentation/scale-stress-v01.md): each must give the
original's answers exactly."""
import json
import random
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'
pytestmark = pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')


@pytest.fixture(scope='module')
def graph():
    pytest.importorskip('libsumo')
    from traffic.la_sandbox import SandboxGraph, priority_reference, sandbox_network
    directory = sandbox_network(ROOT)
    manifest = json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))
    return SandboxGraph(str(directory / 'network.net.xml'), 3, reference=priority_reference(ROOT)), manifest


def test_allowed_by_index_is_the_original_set(graph):
    from traffic.i110_policy_interface import LaneGraph
    g, manifest = graph
    keep = set(manifest['circulating_edges'])
    rng = random.Random(7)
    routes = [[]]
    for lane in sorted(lid for lid, l in g.lanes.items() if not l['internal'] and l['edge'] in keep):
        routes.append(g.lane_route(lane, rng, keep)[0])
    edges = sorted(g.edges)
    routes += [rng.sample(edges, rng.randint(1, 12)) for _ in range(300)]      # unconnected and repeated ways too
    routes += [r + r[:3] for r in routes[1:50]]
    routes += [['not-a-way'] + list(r) for r in routes[1:20]]
    assert len(routes) > 500
    for route in routes:
        assert g.allowed(route) == LaneGraph.allowed(g, route), route
        assert g.allowed(tuple(route)) == LaneGraph.allowed(g, tuple(route))


def _old_cached_distances(graph):
    """cache_lane_graph's `distances` as it was before the halving search (traffic/live_loop.py at 9f6ed48)."""
    import math
    from traffic.i110_policy_interface import LaneGraph
    memo = {}

    def distances(lid, position, route, *, forward=True, limit=math.inf):
        key = (lid, tuple(route), bool(forward))
        base = memo.get(key)
        if base is None:
            zero = 0. if forward else graph.lanes[lid]['length']
            base = memo[key] = tuple(LaneGraph.distances(graph, lid, zero, route, forward=forward).items())
        shift = -position if forward else -(graph.lanes[lid]['length'] - position)
        out = {}
        for target, distance in base:
            value = distance + shift
            if target == lid or value <= limit:
                out[target] = value
        return out
    return distances


def test_cached_distances_keep_the_same_lanes_values_and_order(graph):
    import copy
    import math
    from traffic.live_loop import cache_lane_graph
    g, manifest = graph
    g = copy.copy(g)                       # its own caches; the module's graph is shared with other tests
    for name in ('_live_cache', '_live_distances', 'distances', 'allowed', 'occupancy_states'):
        g.__dict__.pop(name, None)
    old = _old_cached_distances(g)
    cache_lane_graph(g)
    keep = set(manifest['circulating_edges'])
    rng = random.Random(11)
    lanes = sorted(lid for lid, l in g.lanes.items() if not l['internal'] and l['edge'] in keep)
    calls = 0
    for lane in rng.sample(lanes, 120):
        route = g.lane_route(lane, rng, keep)[0]
        other = g.lane_route(rng.choice(lanes), rng, keep)[0]
        for r in (route, tuple(other) + tuple(route)):
            for _ in range(6):
                position = rng.choice([0., rng.uniform(0., g.lanes[lane]['length']), g.lanes[lane]['length']])
                for limit in (math.inf, 130., 0., 1e-9, rng.uniform(0., 2000.), 250., -5.):
                    for forward in (True, False):
                        a = old(lane, position, r, forward=forward, limit=limit)
                        b = g.distances(lane, position, r, forward=forward, limit=limit)
                        assert list(a.items()) == list(b.items())
                        calls += 1
    assert calls > 10000


def test_signed_progress_with_a_limited_search_is_the_cached_original(graph):
    import copy
    from traffic import la_sandbox
    from traffic.live_loop import cache_lane_graph
    import traffic.highway_merge_context as merge_module
    la_sandbox._install()
    original = la_sandbox._ORIGINAL['signed_progress']
    from traffic import pair_prefilter
    fast = pair_prefilter._ORIGINAL.get('signed_progress', merge_module._signed_progress)   # under vectorization step 1-2
    assert fast is not original and fast.sandbox
    g, manifest = graph
    g = copy.copy(g)
    for name in ('_live_cache', '_live_distances', '_live_original', 'distances', 'allowed', 'occupancy_states'):
        g.__dict__.pop(name, None)
    cache_lane_graph(g)
    keep = set(manifest['circulating_edges'])
    rng = random.Random(5)
    lanes = sorted(lid for lid, l in g.lanes.items() if not l['internal'] and l['edge'] in keep)
    anchors = sorted({entry['target'] for entry in g.yield_entries.values()})
    found = calls = 0
    for _ in range(3000):
        anchor = rng.choice(anchors)
        lane = rng.choice(lanes + [anchor] * 20)                   # often on the anchor's own way
        if rng.random() < .5:                                      # or near it: a lane the anchor leads to or from
            near = [a for a, after in g.links.items() if anchor in after] + g.links.get(anchor, [])
            lane = rng.choice(near) if near else lane
        other = dict(lane_id=lane, lane_position=rng.uniform(0., g.lanes[lane]['length']),
                     route=g.lane_route(lane, rng, keep)[0])
        route = g.lane_route(rng.choice(lanes), rng, keep)[0]
        if rng.random() < .5:
            route = g.lane_route(anchor, rng, keep)[0] if not g.lanes[anchor]['internal'] else route
        for limit in (400., rng.uniform(400., 1500.), 130.):
            a = original(g, anchor, other, route, limit)
            b = fast(g, anchor, other, route, limit)
            assert repr(a) == repr(b), (anchor, lane, limit, a, b)
            calls += 1
            found += a is not None
    print("found", found, "of", calls)
    assert calls == 9000 and found > 500


def test_a_policy_car_waits_while_a_car_level_with_it_moves_into_the_same_lane(graph):
    from types import SimpleNamespace
    from traffic.la_sandbox import SandboxEnv
    g, _ = graph
    edge = next(e for e, ids in sorted(g.edges.items()) if len(ids) >= 3 and not g.lanes[ids[0]]['internal'])
    right, middle, left = (sorted(g.edges[edge], key=lambda lid: g.lanes[lid]['index']))[:3]

    def car(lane, position, speed=20.):
        return dict(lane_id=lane, lane_position=position, speed=speed, length=4.8)
    env = SimpleNamespace(graph=g, maneuvers={'a': dict(target_lane=middle)},
                          states={'a': car(right, 100.), 'b': car(left, 100.), 'c': car(left, 160.),
                                  'd': car(left, 100., speed=0.)})
    claimed = SandboxEnv._lane_claimed
    assert g.adjacent(left, -1)[0] == middle and g.adjacent(right, 1)[0] == middle
    assert claimed(env, 'b', -1) == 'a'                 # level with it: waits
    assert claimed(env, 'c', -1) is None                # 60 m ahead at 20 m/s: 55.2 m > 5 + 20 m
    assert claimed(env, 'b', 1) is None                 # the other way: not that lane
    env.states['a']['speed'] = 0.
    env.states['d']['lane_position'] = 110.             # standing, 5.2 m apart: more than 5 m
    assert claimed(env, 'd', -1) is None
    env.states['d']['lane_position'] = 109.             # 4.2 m: waits
    assert claimed(env, 'd', -1) == 'a'
    env.maneuvers = {}
    assert claimed(env, 'b', -1) is None
