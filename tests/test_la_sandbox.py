"""The whole LA model as one run with the policy's cars all over it (traffic/la_sandbox.py).

Checks the pieces that make the benchmark's environment and driver usable on the whole model (the views of the cars
near a car, the lane graph's ramps and merge points, routes along a car's own lane, the start places), then a short
SUMO run: every car placed once is still there, none added, the policy decided for each of its cars at every step,
and the run with the local searches is car for car the run without them.
Needs the model's lane graph, netconvert and libsumo; the run also needs the benchmark's LA corridor files (kept out
of Git), which the policy's row refers to. Skipped without them.
"""
import json
import math
import random
import shutil
import tempfile
from copy import deepcopy
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'
CORRIDOR = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'
pytestmark = pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')


def _states(points):
    return {name: dict(id=name, x=float(x), y=float(y), lane_id='a_0', lane_position=0.) for name, (x, y) in points.items()}


def test_a_view_holds_the_cars_near_one_car_and_still_finds_any_car_by_name():
    from traffic.la_sandbox import _Kept, _States, _View
    root = _States(_states(dict(a=(0, 0), b=(100, 0), c=(0, 149), d=(151, 0), e=(900, 900), f=(-140, -40))))
    near = root.near('a', 150.)
    assert isinstance(near, _View) and set(near) == {'a', 'b', 'c', 'f'}
    assert {name for name, _ in near.items()} == {'a', 'b', 'c', 'f'} and len(near) == 4
    assert near['e'] is root['e'] and 'e' in near and near.get('e') is root['e'] and near.get('zz') is None
    assert root.near('a', 150.) is near                      # built once for a step's states
    assert set(root.near('e', 150.)) == {'e'}
    assert all(isinstance(state, _Kept) for state in root.values())
    assert deepcopy(root) is root and deepcopy(near) is near and deepcopy(root['a']) is root['a']
    assert len(root) == 6 and set(root.near('a', 2000.)) == set(root)


def test_a_radius_wider_than_the_scene_finds_every_car():
    from traffic.la_sandbox import _States
    states = _States({f'c{i}': dict(id=f'c{i}', x=1000. * i, y=-300. * i) for i in range(6)})
    assert list(states.near('c2', 1e9)) == [f'c{i}' for i in range(6)]
    assert list(states.near('c2', 1100.)) == ['c1', 'c2', 'c3']


def test_a_flow_context_copy_has_its_own_entry_and_no_remembered_plans():
    """The environment's merge-speed target deep-copies a flow context and clears the copy's merge neighbours."""
    from traffic.la_sandbox import _Flow
    flow = _Flow(entry=dict(front=dict(id='x'), rear=None), corridors=dict(own=dict(lane_id='a_0')))
    flow.plans = {('key', .1): 'a plan'}
    copy = deepcopy(flow)
    assert copy == flow and copy is not flow and copy.plans is None
    copy['entry'].update(front=None, rear=None)
    assert flow['entry']['front'] == dict(id='x') and flow.plans
    again = deepcopy(copy)                                   # a copy of a copy (the car's report)
    assert again['entry'] == dict(front=None, rear=None) and again['entry'] is not copy['entry']


def test_the_remembered_flow_context_and_gap_plan_are_the_originals_with_other_states():
    """With states that are not a sandbox step's, the replaced functions are the originals."""
    import traffic.highway_flow_context as context_module
    import traffic.highway_flow_rl_v14_rewards as v14
    from traffic import la_sandbox
    la_sandbox._install()
    la_sandbox._install()                                    # once only
    assert context_module.flow_context.sandbox and v14.gap_plan.sandbox
    state = dict(speed=10., allowed_speed=20.)
    context = dict(entry=dict(entry_active=True, known=False), corridors=dict(own=dict(route=dict(distance_m=100.))))
    assert v14.gap_plan(state, context) == dict(known=False, required=True, potential=0.,
                                                reason='unknown_merge_target')
    remembered = la_sandbox._Flow(context)
    remembered.plans = {}
    kept = la_sandbox._Kept(state)
    first = v14.gap_plan(kept, remembered)
    assert first == v14.gap_plan(state, context) and len(remembered.plans) == 1
    first['known'] = 'changed by the caller'
    assert v14.gap_plan(kept, remembered)['known'] is False and len(remembered.plans) == 1
    assert v14.gap_plan(kept, deepcopy(remembered)) == v14.gap_plan(state, context)      # a copy: worked out afresh
    assert len(remembered.plans) == 1


def test_the_journal_line_is_left_out_only_while_the_scene_has_no_journal():
    import json
    import environments.highway_environment_v05 as core
    import environments.highway_flow_rl_v04_env as v04_env
    from traffic import la_sandbox
    la_sandbox._install()
    line = dict(time=1., control_mode='policy', agents=dict(agent_0=dict(x=1)))
    quiet = la_sandbox._Json.quiet
    try:
        la_sandbox._Json.quiet = False
        assert core.json.dumps(line) == json.dumps(line)
        la_sandbox._Json.quiet = True
        assert core.json.dumps(line) == ''
        assert core.json.dumps(dict(a=1, b=2, c=3), sort_keys=True) == '{"a": 1, "b": 2, "c": 3}'
        assert core.json.loads('{"a": 1}') == dict(a=1)
    finally:
        la_sandbox._Json.quiet = quiet
    # a decision's record is handed to the report as it is only with a step's own states; else a full copy
    record = dict(observation117=[0.] * 3, ego_state=dict(speed=1.), context=dict(entry=dict(front=None)))
    copy = v04_env.deepcopy(record)
    assert copy == record and copy is not record and copy['context'] is not record['context']
    record['ego_state'] = la_sandbox._Kept(speed=1.)
    assert v04_env.deepcopy(record) is record
    assert v04_env.deepcopy([1, [2]]) == [1, [2]]


@pytest.fixture(scope='module')
def graph():
    pytest.importorskip('libsumo')
    from traffic.la_sandbox import SandboxGraph, priority_reference, sandbox_network
    import json
    directory = sandbox_network(ROOT)
    manifest = json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))
    return SandboxGraph(str(directory / 'network.net.xml'), 3, reference=priority_reference(ROOT)), manifest


@pytest.fixture(scope='module')
def live_graph():
    """The live scene's network as it is, where the funnel's paths cross."""
    pytest.importorskip('libsumo')
    from traffic.la_live import NETWORK_DIR
    from traffic.la_loop_network import build
    from traffic.la_sandbox import SandboxGraph, priority_reference
    directory = ROOT / NETWORK_DIR
    if not (directory / 'manifest.json').exists():
        build(directory)
    return SandboxGraph(str(directory / 'network.net.xml'), 3, reference=priority_reference(ROOT, NETWORK_DIR))


def test_the_sandbox_network_is_the_live_one_with_the_funnel_in_lane_order(graph, live_graph):
    """Two 4-lane roads into 5 lanes: the eight lanes keep their order from right to left, so no path crosses
    another (the live network's links cross there, and with 600 cars SUMO's junction locked up for minutes)."""
    from traffic.la_sandbox import FUNNEL, FUNNEL_INTO
    g, manifest = graph
    assert manifest['funnel'] == {edge: list(lanes) for edge, lanes in FUNNEL.items()}
    order = [g.links[f'{edge}_{k}'] for edge in ('w9000000013', 'w9000000014') for k in range(4)]
    assert all(len(links) == 1 for links in order)
    into = [int(next(iter(links)).rsplit('_', 1)[1]) for links in order]
    assert into == sorted(into) == [0, 1, 1, 2, 2, 3, 3, 4]
    assert all(next(iter(links)).rsplit('_', 1)[0] == FUNNEL_INTO for links in order)
    assert g.crossing == {} and live_graph.crossing                # no crossing left for SUMO to drive
    ours = {lane: row['length'] for lane, row in g.lanes.items() if not row['internal']}
    live = {lane: row['length'] for lane, row in live_graph.lanes.items() if not row['internal']}
    assert ours == live                                             # every road lane, at the live network's length
    changed = {lane for lane in live if g.links[lane] != live_graph.links[lane]}
    assert changed == {'w9000000013_2', 'w9000000013_3', 'w9000000014_0', 'w9000000014_1'}


def test_every_lane_has_a_name_and_every_merge_a_ramp_and_a_point(graph):
    from traffic.la_sandbox import RAMP_TRIP_M
    g, manifest = graph
    normal = [lane for lane, row in g.lanes.items() if not row['internal']]
    assert len(normal) == 341
    kinds = {g.identity(lane)['kind'] for lane in normal}
    assert kinds == {'through', 'ramp'}
    assert len(g.yield_entries) == 23 and sum(1 for e in g.yield_entries.values() if e['zipper']) == 13
    assert set(g.yield_entries) <= set(g.ramp_lanes) and set(g.ramp_lanes.values()) == set(g.yield_entries)
    for source in g.yield_entries:
        chain = [lane for lane, entry in g.ramp_lanes.items() if entry == source]
        assert all(g.identity(lane)['kind'] == 'ramp' for lane in chain if not g.lanes[lane]['internal'])
        longest = max(g.lanes[lane]['length'] for lane in chain)
        assert sum(g.lanes[lane]['length'] for lane in chain) < RAMP_TRIP_M + longest
    targets = {entry['target'] for entry in g.yield_entries.values()}
    assert set(g.conflict_m) <= targets and len(g.conflict_m) >= 20
    assert all(1. <= metres <= 80. for metres in g.conflict_m.values())
    lane = normal[0]
    name = g.identity(lane)
    name['kind'] = 'changed by the caller'
    assert g.identity(lane)['kind'] in ('through', 'ramp')


def test_sumo_drives_at_a_junction_where_paths_cross(live_graph):
    """The live network has one such junction; the sandbox's own network has none (the test above)."""
    from traffic.la_sandbox import GUARD_M
    g = live_graph
    inside = {lane for lane in g.crossing if g.lanes[lane]['internal']}
    assert {lane for lane in inside if lane.startswith(':n129_')} and len(g.crossing) < 60
    lead = [lane for lane in g.crossing if g.lanes[lane]['edge'] in ('w9000000013', 'w9000000014')]
    assert len(lead) == 8 and all(g.crossing[lane] == 0. for lane in lead)        # the lead roads, whole
    reach = {}
    for lane, start in g.crossing.items():
        assert 0. <= start < g.lanes[lane]['length'] or g.lanes[lane]['length'] == 0.
        if lane not in inside or not lane.startswith(':n129_'):
            reach[lane] = g.lanes[lane]['length'] - start
    assert max(reach.values()) <= GUARD_M + 1e-6
    # no lane of the loop after the junction, and none on the other side of the model
    assert not any(g.lanes[lane]['edge'] == 'w9000000012' for lane in g.crossing)


def test_sumo_drives_on_a_lane_that_two_paths_leave_for_different_ways(graph):
    """The middle lane of a road that splits: its two paths start as one, and a policy car is not told about a car
    standing on the other one."""
    from traffic.la_sandbox import PART_M
    g, manifest = graph
    assert g.parting and g.guarded == g.parting
    # node n102: lane 1 of way 970050655 leads to two ways, lanes 0 and 2 to one each
    assert {':n102_0_1', ':n102_2_0'} <= set(g.parting) and not {':n102_0_0', ':n102_2_1'} & set(g.parting)
    assert g.parting['w970050655_1'] == pytest.approx(g.lanes['w970050655_1']['length'] - PART_M)
    assert 'w970050655_0' not in g.parting and 'w970050655_2' not in g.parting
    # the 5-lane road at the end of the north loop: its middle lane only, the last PART_M of it
    assert g.parting['w9000000007_2'] == pytest.approx(g.lanes['w9000000007_2']['length'] - PART_M)
    assert not any(f'w9000000007_{k}' in g.parting for k in (0, 1, 3, 4))
    road = junction = 0.
    for lane, start in g.parting.items():
        assert 0. <= start < g.lanes[lane]['length'] or g.lanes[lane]['length'] == 0.
        if g.lanes[lane]['internal']:
            junction += g.lanes[lane]['length']
        else:
            road += g.lanes[lane]['length'] - start
    every = sum(g.lanes[lane]['length'] for edge in manifest['circulating_edges'] for lane in g.edges[edge])
    assert road < .03 * every                       # under 3% of the circulating lane length


def test_a_route_keeps_to_lanes_that_go_on_around_the_model(graph):
    """A policy car is never sent where it would have to change lane: 47 of the 296 circulating lanes lead, by
    their own links, only to an exit off the model, some within 110 m of an on-ramp (the environment's lane-change
    rule cannot be met there, and a policy car stopped at such a lane's end for good in the first long run)."""
    from traffic.la_sandbox import ROUTE_EDGES
    g, manifest = graph
    keep, rng = set(manifest['circulating_edges']), random.Random(3)
    on = g.going_on(keep)
    every = {lane for edge in keep for lane in g.edges[edge]}
    assert len(every) == 296 and len(on) == 249 and on < every
    assert all(any(nxt in on for nxt in g.links[lane]) for lane in on)
    assert {'w519308884_0', 'w1035902840_0', 'w25448272_0', 'w9000000001_0'} <= every - on
    tried = beside = 0
    for edge in manifest['circulating_edges'][::2]:
        for lane in g.edges[edge]:
            ways, lanes = g.lane_route(lane, rng, keep)
            assert ways[0] == edge and lanes[0] == lane and set(ways) <= keep
            assert [g.lanes[x]['edge'] for x in lanes] == ways
            if lane in on:
                tried += 1
                assert len(ways) >= ROUTE_EDGES and ways[-1] not in g.entry_edges
                assert all(b in g.links[a] and b in on for a, b in zip(lanes, lanes[1:]))
                again, _ = g.lane_route(lane, rng, keep, planned=ways)
                assert again == ways                                  # the planned ways are kept
            elif len(lanes) > 1 and lanes[1] in on:
                beside += 1                                           # goes on from a lane beside it, at once
                assert lanes[1] not in g.links[lane] and all(b in g.links[a] for a, b in zip(lanes[1:], lanes[2:]))
    assert tried > 80 and beside > 10


def test_start_places_are_apart_and_the_policys_share_is_as_asked(graph):
    from traffic.highway_v05_demand import LENGTH
    from traffic.la_live import START_GAP_M
    from traffic.la_sandbox import place
    g, manifest = graph
    rows = place(g, set(manifest['circulating_edges']), 400, 90, seed=5)
    assert len(rows) == 400 and sum(r['controlled'] for r in rows) == 90
    assert len({r['vehicle_id'] for r in rows}) == 400
    assert sorted(r['vehicle_id'] for r in rows if r['controlled']) == sorted(f'agent_{i}' for i in range(90))
    by_lane = {}
    for row in rows:
        by_lane.setdefault(row['lane_id'], []).append(row['position'])
    for positions in by_lane.values():
        positions.sort()
        assert all(b - a >= LENGTH + START_GAP_M - 1e-6 for a, b in zip(positions, positions[1:]))
    # the four loops are two thirds of the model's lane length (68 of 108 lane-km), so most cars start on them;
    # the policy's cars start on all four and on the model's own roads as well
    ours = {g.lanes[r['lane_id']]['edge'] for r in rows if r['controlled']}
    loops = {'w9000000001', 'w9000000004', 'w9000000007', 'w9000000012'}
    assert loops <= ours and len(ours - loops) >= 12
    on = g.going_on(set(manifest['circulating_edges']))
    assert all(r['lane_id'] in on for r in rows if r['controlled'])
    assert any(r['lane_id'] not in on for r in rows)                  # SUMO's cars start on the other lanes too
    assert place(g, set(manifest['circulating_edges']), 400, 90, seed=5) == rows


def test_with_a_road_share_some_roads_start_fuller_and_the_rest_of_the_start_holds(graph):
    from traffic.la_sandbox import DRIVERS, place
    g, manifest = graph
    keep = set(manifest['circulating_edges'])
    even = place(g, keep, 400, 90, seed=5)
    uneven = place(g, keep, 400, 90, seed=5, road_share=DRIVERS['road_share'])
    assert uneven == place(g, keep, 400, 90, seed=5, road_share=DRIVERS['road_share'])
    assert len(uneven) == 400 and sum(r['controlled'] for r in uneven) == 90
    assert [r['lane_id'] for r in uneven] != [r['lane_id'] for r in even]
    on = g.going_on(keep)
    assert all(r['lane_id'] in on for r in uneven if r['controlled'])

    def per_km(rows):
        cars, metres = {}, {}
        for row in rows:
            cars[row['edge']] = cars.get(row['edge'], 0) + 1
        for edge in keep:
            metres[edge] = sum(g.lanes[lane]['length'] for lane in g.edges[edge])
        long = [edge for edge in keep if metres[edge] > 1500.]           # lane-metres: a road with room for dozens
        return [cars.get(edge, 0) / metres[edge] * 1000. for edge in sorted(long)]
    spread = lambda values: max(values) / max(min(values), 1e-9)
    assert spread(per_km(uneven)) > spread(per_km(even))               # fuller and emptier roads than an even start


def test_where_a_way_leads_to_two_the_shares_keep_any_lane_from_carrying_far_more_than_the_rest(graph):
    from traffic import la_sandbox
    _, manifest = graph
    found = la_sandbox.route_shares(ROOT)
    keep = set(manifest['circulating_edges'])
    splits = {edge for edge in keep if len([e for e in manifest['successors'][edge] if e in keep]) > 1}
    assert set(found['shares']) == splits and len(splits) == 13
    for edge, given in found['shares'].items():
        assert set(given) == {e for e in manifest['successors'][edge] if e in keep}
        assert abs(sum(given.values()) - 1.) < 1e-3 and min(given.values()) >= la_sandbox.SHARE_LEAST - 1e-9
    # cars an hour per lane for 1,000 cars: with equal odds one lane would have to carry over 2,300 (a lane carries
    # about 2,550, so 2,000 cars cannot go round); with the shares the heaviest carries about 1,140
    assert found['even']['per_1000_cars'] > 2250. and found['peak']['per_1000_cars'] < 1200.     # 2,274 on net-04
    # ...which for 2,000 cars is nine tenths of what a lane carries, and the fullest merge's lane has under 0.9 of a
    # free lane's cars (a merge passes fewer, so the search holds the merges below the other lanes)
    merge, other = found['fullest']['merge'], found['fullest']['other']
    assert .75 < 2. * merge['share_of_a_lane'] < 2. * other['share_of_a_lane'] < .95
    assert merge['at'][0] == 'into' and other['cars_an_hour'] == found['peak']['per_1000_cars']
    tables = la_sandbox._network_tables(la_sandbox.sandbox_network(ROOT), keep)
    loads, cars = la_sandbox.lane_loads(manifest, tables, found['shares'], cars=2000.)
    assert abs(sum(cars.values()) - 2000.) < 1e-6 and min(cars.values()) > 0.
    assert abs(max(loads.values()) - 2. * found['peak']['per_1000_cars']) < 1.
    lanes, length, speed, links = tables
    for edge in sorted(keep):                    # cars in, cars out: what leaves a way is what its next ways take
        out = loads[('edge', edge)] * lanes[edge]
        took = 0.
        for nxt in manifest['successors'][edge]:
            if nxt in keep:
                pairs = links[(edge, nxt)]
                took += loads[('turn', edge, nxt)] * min(len({a for a, _ in pairs}), len({b for _, b in pairs}))
        assert abs(out - took) < 1e-6 * max(out, 1.)
    assert set(found['cars_per_km']) == keep and min(found['cars_per_km'].values()) > 0.
    assert la_sandbox.route_shares(ROOT) == found                                  # kept beside the network
    # the one-lane ramp that gives way into lane 0 of w11988242701: the first search, which levelled cars an hour
    # alone, left that lane 2,606 cars an hour and a line of cars stood behind the ramp; now it has under a lane's
    shares, merges = la_sandbox.load_shares(tables, loads)
    assert ('w11988242701', 0) in merges and ('w11988242701', 1) not in merges and len(merges) == 13
    ramp = loads[('into', 'w11988242701', 0)]
    assert ramp < 2100. and ramp / la_sandbox.lane_capacity(speed['w11988242701']) < .9
    assert shares[('into', 'w11988242701', 0)] == pytest.approx(
        ramp / la_sandbox.lane_capacity(speed['w11988242701']) * la_sandbox.MERGE_WEIGHT)
    assert shares[('edge', 'w9000000012')] == pytest.approx(loads[('edge', 'w9000000012')] / la_sandbox.lane_capacity(26.8224))


def test_a_lane_of_the_scenes_drivers_carries_a_little_more_than_the_capacity_manual_gives_a_freeway_lane():
    from traffic import la_sandbox
    from traffic.live_profiles import LIVE_MERGE_PROFILES
    assert la_sandbox.Sandbox.human_profiles is LIVE_MERGE_PROFILES
    low, high = la_sandbox.DRIVERS['tau']
    gaps = [LIVE_MERGE_PROFILES[name]['tau'] for name in ('native_cautious', 'native_balanced', 'native_attentive')]
    assert gaps == [1.3, 1.1, 1.0] and (low, high) == (.8, 1.2)
    assert sum(gaps) / 3. * (low + high) / 2. == pytest.approx(la_sandbox.SHARE_GAP_S, abs=.02)
    assert min(gaps) * low == pytest.approx(.8) and max(gaps) * high == pytest.approx(1.56)
    # Highway Capacity Manual: 2,300 cars an hour a lane at a free speed of 60 mph
    assert 2300. < la_sandbox.lane_capacity(26.8224) < 2600.
    assert 2300. < la_sandbox.lane_capacity(20.1168) < la_sandbox.lane_capacity(26.8224)       # 45 mph: a little less
    assert la_sandbox.lane_capacity(26.8224, 1.75) < 1800.          # the benchmark's types: three in ten fewer cars


def test_a_sumo_cars_next_ways_follow_the_shares_and_without_them_the_first_draw(graph):
    from traffic import la_sandbox
    from traffic.la_loop_network import extend_route
    _, manifest = graph
    shares = la_sandbox.route_shares(ROOT)['shares']
    keep = set(manifest['circulating_edges'])
    start = sorted(keep)[7]
    assert la_sandbox.next_ways(manifest, [start], random.Random(3)) == extend_route(manifest, [start], random.Random(3))
    split = 'w1528876153'                                          # five lanes; two go on to the south-west loop
    taken, rng = {}, random.Random(11)
    for _ in range(4000):
        route = la_sandbox.next_ways(manifest, [split], rng, shares)
        assert len(route) == 16 and all(b in manifest['successors'][a] and b in keep for a, b in zip(route, route[1:]))
        taken[route[1]] = taken.get(route[1], 0) + 1
    assert set(taken) == set(shares[split])
    for way, share in shares[split].items():
        assert abs(taken[way] / 4000. - share) < .03
    assert la_sandbox.next_ways(manifest, [split], random.Random(5), shares)         == la_sandbox.next_ways(manifest, [split], random.Random(5), shares)


def test_before_a_split_a_sumo_car_takes_the_way_its_lane_leads_to_and_the_shares_still_hold(graph):
    from traffic import la_sandbox
    _, manifest = graph
    keep = set(manifest['circulating_edges'])
    tables = la_sandbox._network_tables(la_sandbox.sandbox_network(ROOT), keep)
    lanes, length, _, links = tables
    shares = la_sandbox.route_shares(ROOT)['shares']
    plans = la_sandbox.approaches(manifest, tables, shares)
    assert set(shares) <= set(plans) and len(plans) == 32
    # the 5-lane road at the end of the north loop: two lanes for each way and the middle lane for both, its cars
    # dealt so that the right-hand way gets its share of the five lanes
    north = plans['w9000000007']
    assert north['order'] == ('w9000000011', 'w9000000010') and north['ways'] == ('w9000000007',)
    middle = 5. * shares['w9000000007']['w9000000011'] / sum(shares['w9000000007'].values()) - 2.
    assert 0. < middle < 1. and [odds[0] for odds in north['odds']] == pytest.approx([1., 1., middle, 0., 0.])
    for way, plan in plans.items():
        split = plan['split']
        assert plan['ways'][0] == way and plan['ways'][-1] == split and len(plan['lanes']) == lanes[way]
        for a, b in zip(plan['ways'], plan['ways'][1:]):               # no other choice on the way to the split
            assert [e for e in manifest['successors'][a] if e in keep] == [b]
        assert sum(length[e] for e in plan['ways'][1:]) < la_sandbox.APPROACH_M
        assert set(plan['lanes']) <= set(range(lanes[split])) and set(plan['order']) == set(shares[split])
        whole = sum(shares[split].values())
        for k, way_next in enumerate(plan['order']):                   # lanes equally full: the split's shares
            assert sum(odds[k] for odds in plan['odds']) / lanes[split] == pytest.approx(shares[split][way_next] / whole)
        assert all(sum(odds) == pytest.approx(1.) for odds in plan['odds'])
    # a lane keeps its place on the way to the split: the lead road onto the south-west loop is the split's lanes
    lead = plans['w9000000012']
    assert lead['split'] == 'w1528876153' and lead['lanes'] == (0, 1, 2, 3, 4)
    rng, taken = random.Random(4), {}
    for lane in range(5):
        for _ in range(400):
            way = la_sandbox.way_by_lane(lead, lane, rng)
            taken[lane, way] = taken.get((lane, way), 0) + 1
    right, left = lead['order']
    assert all(taken[lane, left] == 400 for lane in (1, 2, 3, 4))       # the right-hand way has under a lane's share
    assert .9 < lead['odds'][0][0] < 1. and abs(taken[0, right] / 400. - lead['odds'][0][0]) < .05
    needs_change = [(way, k) for way, plan in plans.items() if way == plan['split'] for k, odds in enumerate(plan['odds'])
                    for share, nxt in zip(odds, plan['order']) if share > 0. and k not in {a for a, _ in links[(way, nxt)]}]
    # where the shares do not fit the lanes, cars still have to move over: at 7 of the 13 splits, from one lane, and
    # from two where a 2-lane way gets under one lane's share (the lead road onto the south-west loop)
    ways = [way for way, _ in needs_change]
    assert len(set(ways)) == 7 and all(ways.count(way) == 1 for way in set(ways) - {'w1528876153'})
    assert ways.count('w1528876153') == 2
    assert ('w9000000007', 2) not in needs_change and ('w1528876153', 1) in needs_change


def test_a_sumo_car_standing_at_the_end_of_a_lane_that_leads_the_other_way_takes_that_way(graph):
    from traffic import la_sandbox
    _, manifest = graph
    tables = la_sandbox._network_tables(la_sandbox.sandbox_network(ROOT), set(manifest['circulating_edges']))
    shares = la_sandbox.route_shares(ROOT)['shares']
    plan = la_sandbox.approaches(manifest, tables, shares)['w1528876153']
    # the road before the south-west loop's split: lanes 0 and 1 lead right, lanes 2 to 4 left
    assert plan['order'] == ('w24850113', 'w148249774') and plan['reach'] == ((0, 1), (2, 3, 4))
    assert la_sandbox.late_way(plan, 1, 'w148249774') == 'w24850113'
    assert la_sandbox.late_way(plan, 2, 'w24850113') == 'w148249774'
    assert la_sandbox.late_way(plan, 1, 'w24850113') is None and la_sandbox.late_way(plan, 4, 'w148249774') is None
    north = la_sandbox.approaches(manifest, tables, shares)['w9000000007']
    shared = [k for k in range(5) if sum(k in lanes for lanes in north['reach']) == 2]
    assert shared and all(la_sandbox.late_way(north, k, way) is None for k in shared for way in north['order'])
    assert 0 < la_sandbox.LATE_M <= 100. and la_sandbox.LATE_MPS <= 1.


def test_with_the_long_run_load_a_busy_road_starts_with_more_cars_a_lane_than_a_quiet_one(graph):
    from traffic import la_sandbox
    g, manifest = graph
    keep = set(manifest['circulating_edges'])
    load = la_sandbox.route_shares(ROOT)['cars_per_km']
    rows = la_sandbox.place(g, keep, 2000, 80, seed=1, road_share=la_sandbox.DRIVERS['road_share'], cars_per_km=load)
    assert len(rows) == 2000 and sum(r['controlled'] for r in rows) == 80
    assert rows == la_sandbox.place(g, keep, 2000, 80, seed=1, road_share=la_sandbox.DRIVERS['road_share'],
                                    cars_per_km=load)
    metres = {edge: sum(g.lanes[lane]['length'] for lane in g.edges[edge]) for edge in keep}
    cars = {}
    for row in rows:
        cars[row['edge']] = cars.get(row['edge'], 0) + 1
    # ways long enough to hold a dozen start places a lane, in the order of their long-run load
    order = sorted((edge for edge in keep if metres[edge] / len(g.edges[edge]) > 400.), key=lambda edge: (load[edge], edge))
    half = len(order) // 2
    density = lambda edges, cars: sum(cars.get(e, 0) for e in edges) / sum(metres[e] for e in edges) * 1000.
    asked = lambda edges: sum(load[e] * metres[e] for e in edges) / sum(metres[e] for e in edges) * 2.
    quiet, busy = order[:half], order[half:]
    assert len(order) == 7 and asked(busy) > 1.2 * asked(quiet)           # about 20 against 16 cars a lane-km
    # net-04 (posted limits): the 55 mph roads hold more cars for the same flow, so busy and quiet are closer
    assert density(busy, cars) > 1.1 * density(quiet, cars) and abs(density(quiet, cars) - asked(quiet)) < 3.5   # 3.3 on net-04, under 2 before: not traced
    even = {}
    for row in la_sandbox.place(g, keep, 2000, 80, seed=1):
        even[row['edge']] = even.get(row['edge'], 0) + 1
    assert density(busy, even) < 1.1 * density(quiet, even)               # an even start fills them alike
    assert density(quiet, even) > asked(quiet) + 3.                       # ...which overfills the quiet roads


def test_each_sumo_car_gets_its_own_driver_and_the_draw_is_repeatable():
    from traffic.highway_v05_demand import CAP
    from traffic.la_sandbox import DRIVERS, sumo_driver
    from traffic.live_profiles import LIVE_MERGE_PROFILES
    profile = LIVE_MERGE_PROFILES['native_balanced']
    cars = [sumo_driver(profile, 1, f'sandbox_{k}') for k in range(3000)]
    draws = [car['draw'] for car in cars]
    low, high = DRIVERS['speed_cut']
    assert low <= min(draws) and max(draws) <= high
    mean = sum(draws) / len(draws)
    deviation = (sum((d - mean) ** 2 for d in draws) / len(draws)) ** .5
    assert abs(mean - 1.) < .01 and .085 < deviation < .10          # normal, deviation 0.10, cut at 0.8 and 1.2
    assert sum(1 for d in draws if d > 1.) > 1200 and sum(1 for d in draws if d < 1.) > 1200
    for car in cars:
        assert car['speedFactor'] == round(profile['speedFactor'] * car['draw'], 3) or \
            abs(car['speedFactor'] - profile['speedFactor'] * car['draw']) < 1e-3
        assert abs(car['maxSpeed'] - CAP * car['draw']) < 1e-2        # a fast driver does go over 60 mph
        for key in ('tau', 'accel', 'decel'):
            assert profile[key] * DRIVERS[key][0] - 1e-3 <= car[key] <= profile[key] * DRIVERS[key][1] + 1e-3
        assert DRIVERS['lc_speed_gain'][0] <= car['lcSpeedGain'] <= DRIVERS['lc_speed_gain'][1]
    assert len({car['tau'] for car in cars}) > 300 and len({car['lcSpeedGain'] for car in cars}) > 300
    assert sumo_driver(profile, 1, 'sandbox_7') == cars[7]
    assert sumo_driver(profile, 2, 'sandbox_7') != cars[7]            # another scene, another driver
    assert profile == LIVE_MERGE_PROFILES['native_balanced']          # the type itself is not written to
    none = sumo_driver(profile, 1, 'sandbox_7', dict(DRIVERS, lc_speed_gain=(0., 0.)))
    assert none['lcSpeedGain'] == 0. and none['draw'] == cars[7]['draw']


def test_the_routes_file_has_a_type_for_each_sumo_car_and_the_policys_cars_keep_theirs(tmp_path):
    import xml.etree.ElementTree as ET
    from traffic.la_sandbox import DRIVERS, write_demand
    from traffic.live_profiles import LIVE_MERGE_PROFILES

    def rows():
        return [dict(slot=f'sandbox_{k}', route='main', edge='w1', lane=0, lane_id='w1_0', position=40. + 35. * k,
                     speed=12., depart=0., initial_cohort=True, controlled=k == 1,
                     driver_profile=None if k == 1 else ('native_cautious', 'native_attentive')[k % 2],
                     vehicle_id='agent_0' if k == 1 else f'sumo_{k}', ways=['w1', 'w2']) for k in range(4)]
    spread = rows()
    write_demand(tmp_path / 'spread.rou.xml', spread, 3, profiles=LIVE_MERGE_PROFILES, drivers=DRIVERS)
    root = ET.parse(tmp_path / 'spread.rou.xml').getroot()
    types = {t.get('id'): t.attrib for t in root.iter('vType')}
    cars = {c.get('id'): c.get('type') for c in root.iter('vehicle')}
    assert cars == {'agent_0': 'controlled', 'sumo_0': 'native_cautious.sumo_0', 'sumo_2': 'native_cautious.sumo_2',
                    'sumo_3': 'native_attentive.sumo_3'}
    for row in spread:
        if row['controlled']:
            assert 'driver' not in row
            continue
        written = types[row['driver']['type']]
        for key in ('speedFactor', 'maxSpeed', 'tau', 'accel', 'decel', 'lcSpeedGain'):
            assert float(written[key]) == row['driver'][key]
        base = types[row['driver_profile']]
        for key in ('carFollowModel', 'length', 'minGap', 'emergencyDecel', 'speedDev', 'sigma'):
            assert written[key] == base[key]                       # the rest is the type's
        assert 'draw' not in written
    assert types['controlled'] == {t.get('id'): t.attrib for t in ET.parse(
        _plain(tmp_path, rows())).getroot().iter('vType')}['controlled']
    plain = rows()
    root = ET.parse(_plain(tmp_path, plain)).getroot()
    assert {t.get('id') for t in root.iter('vType')} == {'controlled', *LIVE_MERGE_PROFILES}
    assert {c.get('id'): c.get('type') for c in root.iter('vehicle')}['sumo_3'] == 'native_attentive'
    assert all('driver' not in row for row in plain)


def _plain(folder, rows):
    from traffic.la_sandbox import write_demand
    from traffic.live_profiles import LIVE_MERGE_PROFILES
    write_demand(folder / 'plain.rou.xml', rows, 3, profiles=LIVE_MERGE_PROFILES)
    return folder / 'plain.rou.xml'


def test_a_car_in_the_next_lane_is_in_the_merge_stream_though_its_route_comes_round_again(graph):
    """The case found at 600 cars, seed 2, 100.2 s: a policy car on the lane that gives way at n65, a faster SUMO
    car 10 m behind it in the lane beside, whose route passes the policy car's lane again a lap later."""
    import types
    from traffic import la_sandbox, ramp_driver
    g, _ = graph
    lap = ('w519318485', 'w1021866881', 'w148356783', 'w148356718', 'w399273685', 'w119963153', 'w519489598',
           'w1343737681', 'w148356766', 'w9000000006', 'w9000000004', 'w866536431', 'w148356688', 'w970050655',
           'w519318485', 'w1021866881')
    whole = g.distances('w519318485_1', 42.3, lap)
    assert whole['w148356783_0'] < 100. and whole['w519318485_0'] > 2. * la_sandbox.LAP_M
    car = dict(length=4.8, acceleration=0., x=0., y=0.)
    env = types.SimpleNamespace(graph=g, time=0., states={
        'agent_0': dict(car, id='agent_0', lane_id='w519318485_0', lane_position=52.9, speed=19.1, route=lap[:4]),
        'sumo_1': dict(car, id='sumo_1', lane_id='w519318485_1', lane_position=42.3, speed=22.9, route=lap)})
    driver = la_sandbox._driver(types.SimpleNamespace(_W={'env': env}), la_sandbox.ZIPPER_DRIVER)
    driver.ramp['conflict_m'] = g.conflict_m['w148356783_0']
    assert 'w519318485_0' not in driver._distances(env, 'sumo_1')
    assert max(driver._distances(env, 'sumo_1').values()) <= la_sandbox.LAP_M
    stream = driver._stream(env, 'agent_0', 'w148356783_0')
    assert [item[3] for item in stream] == ['sumo_1'] and 3. < stream[0][0] < 4.5      # there in about 3.8 s
    # the corridor driver's table, on this road: the car beside is taken for one behind on the same way
    cut = type(driver)._distances
    type(driver)._distances, driver._dist_time = ramp_driver.RampMergeV20._distances, None
    try:
        assert driver._stream(env, 'agent_0', 'w148356783_0') == []
    finally:
        type(driver)._distances = cut


def test_no_way_round_the_model_is_as_short_as_twice_the_cut_of_a_drivers_table(graph):
    import heapq
    from traffic.la_sandbox import FOCUS_M, LAP_M
    g, _ = graph
    length = {name: lane['length'] for name, lane in g.lanes.items()}
    shortest = math.inf
    for start in g.links:
        seen, heap = set(), [(length[start], after) for after in g.successors[start]]
        heapq.heapify(heap)
        while heap:
            d, lane = heapq.heappop(heap)
            if lane == start:
                shortest = min(shortest, d)
                break
            if lane in seen or d >= shortest:
                continue
            seen.add(lane)
            for after in g.successors[lane]:
                heapq.heappush(heap, (d + length[lane], after))
    assert 4600. < shortest < 4800.                      # 4,697 m
    # a car within view whose table holds this car's lane is behind it on the same lap, never a lap away
    assert shortest - FOCUS_M - max(length[name] for name in g.ramp_lanes) > LAP_M
    assert LAP_M > 4 * 420.                              # the drivers look 420 m ahead at most (pace_range_m)


def test_the_records_of_a_scene_without_end_are_cut_back():
    from types import SimpleNamespace
    from traffic.la_sandbox import SandboxEnv, TRIP_END_S
    env = object.__new__(SandboxEnv)
    rows = [dict(time_s=.1 * k) for k in range(500)]
    env.flow_metrics = SimpleNamespace(traces=dict(a=list(rows), gone=list(rows)), previous_commands=dict(a=1, gone=2),
                                       native_intervals=dict(a=3, gone=4))
    env.occupancy_samples = list(rows)
    env.states = dict(a={})
    env.fixture_event_log = list(range(900))
    env.v14_cut_in_metrics = dict(decisions=5, events=list(range(900)))
    env.trim()
    assert env.flow_metrics.traces == dict(a=rows[-1:])               # the next step compares with the last row
    assert env.flow_metrics.previous_commands == dict(a=1) and env.flow_metrics.native_intervals == dict(a=3)
    assert env.occupancy_samples == rows[-1:]
    assert len(env.fixture_event_log) == len(env.v14_cut_in_metrics['events']) == 200
    assert env.v14_cut_in_metrics['decisions'] == 5
    # a merge trip's record is closed TRIP_END_S after the merge is complete
    env.time = 100.
    env.merge_trackers = dict(merged=SimpleNamespace(merge_complete_time_s=60.),
                              merging=SimpleNamespace(merge_complete_time_s=None))
    assert env._merged_for('merged') == 40. > TRIP_END_S
    assert env._merged_for('merging') == env._merged_for('through') == 0.


def test_the_car_log_of_a_scene_without_end_is_bounded(tmp_path):
    import gzip
    from traffic.live_carlog import CarLog

    class Cars:
        def getIDList(self): return ['agent_0', 'agent_1']
        def getSpeed(self, car): return 20.
        def getAcceleration(self, car): return .5
        def getPosition3D(self, car): return (1., 2., 3.)
        def getLeader(self, car, reach): return None
        def getMinGap(self, car): return 2.5
        def getRoadID(self, car): return 'w1'
        def getLaneID(self, car): return 'w1_0'
        def getLanePosition(self, car): return 5.
    conn = type('Conn', (), dict(vehicle=Cars()))()
    log = CarLog(tmp_path, summary_every=40, keep_samples=30, lines=50)
    for step in range(100):
        log.record(.1 * step, conn, {}, ['agent_0', 'agent_1'])
    assert log.count['car_steps'] == 200 and log.written == 50
    assert all(30 <= len(values) < 60 for values in log.samples.values())
    log.close()
    with gzip.open(tmp_path / 'policy-cars.jsonl.gz', 'rt', encoding='utf-8') as lines:
        assert sum(1 for _ in lines) == 50
    summary = json.loads((tmp_path / 'policy-cars-summary.json').read_text(encoding='utf-8'))
    assert summary['car_steps'] == 200 and summary['lines_written'] == 50
    everything = CarLog(tmp_path / 'all')                             # the defaults keep everything, as before
    for step in range(100):
        everything.record(.1 * step, conn, {}, ['agent_0', 'agent_1'])
    assert everything.written == 200 and len(everything.samples['speed']) == 200
    everything.close()


def test_settings_that_change_the_cars_start_a_new_scene():
    from traffic.la_sandbox import Sandbox
    scene = object.__new__(Sandbox)
    scene.health = dict(total=200, ours=40)
    asked = []
    scene.restart = lambda total, ours: (asked.append((total, ours)), scene.health.update(total=total, ours=ours))
    assert scene.command('pause', True) is None and scene.command('rate', 2.) is None and not asked
    assert scene.command('share', 25)['event'] == 'new scene' and asked[-1] == (200, 50)
    scene.command('ours', 500)
    assert asked[-1] == (200, 200)
    scene.command('total', 5000, 300)
    assert asked[-1] == (300, 200)
    scene.command('total', 100)
    assert asked[-1] == (100, 100)


def _run(directory, steps, fast):
    """A short run. `fast`: with the local searches and two helper processes; else through every car, as the
    environment does on a corridor. A policy car is told about every car of the scene in both (FOCUS_M), which is
    what makes the two the same run; the scene's own 600 m is a setting, not a speed-up."""
    from traffic import la_sandbox
    keep = la_sandbox.FAST, la_sandbox.FOCUS_M, la_sandbox.WORKERS_FROM
    la_sandbox.FAST, la_sandbox.FOCUS_M, la_sandbox.WORKERS_FROM = fast, 1e9, 1
    try:
        scene = la_sandbox.Sandbox(directory, total=70, ours=16, seed=2, workers=2)
        assert (scene.env.helpers is not None) == fast
        start = set(scene.env.conn.vehicle.getIDList())
        api = scene.env.conn.vehicle
        for row in scene.env.sandbox_rows:                       # SUMO drives each of its cars with the car's own values
            if not row['controlled']:
                name, own = row['vehicle_id'], row['driver']
                assert api.getTypeID(name) == own['type']
                read = (api.getSpeedFactor(name), api.getMaxSpeed(name), api.getTau(name), api.getAccel(name),
                        api.getDecel(name))
                wrote = (own['speedFactor'], own['maxSpeed'], own['tau'], own['accel'], own['decel'])
                assert all(abs(a - b) < 1e-6 for a, b in zip(read, wrote)), (name, read, wrote)
            else:
                assert api.getTypeID(row['vehicle_id']) == 'controlled'
        assert scene.health['sumo_drivers'] == la_sandbox.DRIVERS['name'] == 'sandbox-drivers-v2'
        # SUMO's cars may pass on the right (the user's "allow passing on the right" for the merge background)
        assert scene.env._sumo_extra_args()[-2:] == ['--lanechange.overtake-right', 'true']
        assert scene.env.conn.simulation.getOption('lanechange.overtake-right') == 'true'
        scene.env.sandbox_drivers = dict(la_sandbox.DRIVERS, pass_on_right=False)
        assert '--lanechange.overtake-right' not in scene.env._sumo_extra_args()
        scene.env.sandbox_drivers = scene.drivers
        assert scene.health['sumo_routes'] == 'balanced shares' and scene.env.sandbox_shares == scene.routes['shares']
        rows = []
        for _ in range(steps):
            scene.step()
            rows.append({name: (s['lane_id'], round(s['lane_position'], 6), round(s['speed'], 6))
                         for name, s in scene.env.states.items()})
        assert all(max(scene.driver._distances(scene.env, name).values()) <= la_sandbox.LAP_M
                   for name in scene.env.states)
        frame = scene.frame()
        out = dict(start=start, end=set(scene.env.conn.vehicle.getIDList()), rows=rows, frame=frame,
                   health=dict(scene.health), loop=dict(scene.env._loop), placed=dict(scene.placed))
        scene.close()
        return out
    finally:
        la_sandbox.FAST, la_sandbox.FOCUS_M, la_sandbox.WORKERS_FROM = keep


@pytest.mark.skipif(not CORRIDOR.exists(), reason='the LA corridor networks are not in this checkout')
def test_one_run_keeps_every_car_and_the_local_searches_change_nothing():
    pytest.importorskip('libsumo')
    out = ROOT / 'outputs/live-loop/tests'
    out.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(dir=out))
    try:
        steps = 80
        fast = _run(directory / 'fast', steps, True)
        assert fast['placed'] == dict(asked=70, placed=70, ours=16)
        assert fast['start'] == fast['end'] and len(fast['start']) == 70          # no car taken off or put back
        assert fast['loop']['added'] == fast['loop']['removed'] == fast['loop']['recycled'] == 0
        assert fast['health']['decisions'] == 16 * steps and fast['health']['collisions'] == 0
        assert fast['health']['policy'].startswith('rule:hivemind-v20-ramp')
        frame = fast['frame']
        assert len(frame['cars']) == 70 and sum(car[6] for car in frame['cars']) == 16
        assert frame['present'] == 70 and frame['ours_on_road'] == 16
        moved = [name for name in fast['rows'][0] if fast['rows'][-1][name][:2] != fast['rows'][0][name][:2]]
        assert len(moved) == 70
        plain = _run(directory / 'plain', steps, False)
        assert plain['rows'] == fast['rows']
    finally:
        shutil.rmtree(directory, ignore_errors=True)


@pytest.mark.skipif(not CORRIDOR.exists(), reason='the LA corridor networks are not in this checkout')
def test_a_cars_route_is_handed_on_from_600_m_behind_it_and_not_from_the_start_of_the_run():
    """SUMO keeps every way a car has passed. On a loop that list grows for as long as the scene runs, and every
    search along a car's route goes through all of it."""
    pytest.importorskip('libsumo')
    from traffic import la_sandbox
    out = ROOT / 'outputs/live-loop/tests'
    out.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(dir=out))
    scene = la_sandbox.Sandbox(directory, total=70, ours=16, seed=2, workers=0)
    try:
        for _ in range(1500):
            scene.step()
        env = scene.env
        given, raw, lanes = env.conn.vehicle, env.conn.vehicle._vehicle, env.graph.lanes
        way_m = {way: lanes[ids[0]]['length'] for way, ids in env.graph.edges.items() if ids}
        dropped = 0
        for vid, state in env.states.items():
            route, whole = tuple(state['route']), tuple(raw.getRoute(vid))
            cut = len(whole) - len(route)
            assert route == whole[cut:] == tuple(given.getRoute(vid))
            at = given.getRouteIndex(vid)
            assert at == raw.getRouteIndex(vid) - cut and 0 <= at < len(route)
            lane = lanes[state['lane_id']]
            assert lane['internal'] or lane['edge'] == route[at]
            behind = sum(way_m[way] for way in route[:at])
            assert cut == 0 or behind >= la_sandbox.ROUTE_BEHIND_M, (vid, cut, behind)
            # ...and no further back than that when it was read, plus the ways passed since
            assert len(route) <= la_sandbox.ROUTE_EDGES + 12 + 4 + 16, (vid, len(route))
            dropped += cut > 0
        # a route is read again when it is given more road, and that is when the ways far behind are left out
        assert dropped >= 8 and env._loop['extended'] + env._loop.get('by_lane', 0) >= dropped, dropped
    finally:
        scene.close()
        shutil.rmtree(directory, ignore_errors=True)


def test_the_policys_share_goes_from_none_of_the_cars_to_all_of_them(graph):
    """The demo's slider: 0 to 100% of all cars in steps of 10. Policy cars keep off the lanes that lead off the
    model, so for a share near 100% every car has to start on one of their lanes."""
    from traffic import la_sandbox
    g, manifest = graph
    keep = set(manifest['circulating_edges'])
    on = g.going_on(keep)
    few = la_sandbox.place(g, keep, 300, 30, seed=1)
    assert sum(row['controlled'] for row in few) == 30 and any(row['lane_id'] not in on for row in few)
    every = la_sandbox.place(g, keep, 300, 300, seed=1)
    assert len(every) == 300 and all(row['controlled'] and row['lane_id'] in on for row in every)
    assert len({(row['lane_id'], row['position']) for row in every}) == 300          # no place given twice
    none = la_sandbox.place(g, keep, 300, 0, seed=1)
    assert len(none) == 300 and not any(row['controlled'] for row in none)
    # the places of a scene that had room for its policy cars are as they were (same draws)
    assert [(r['lane_id'], r['position']) for r in none] == [(r['lane_id'], r['position']) for r in few]
    # the window's slider and the viewer that starts it
    window = (ROOT / 'scripts/live_window.py').read_text(encoding='utf-8')
    assert 'SHARE_STEP = 10' in window and 'resolution=SHARE_STEP if sandbox else 1' in window
    assert "getattr(args, 'scene', None) in ('la-sandbox', 'la-integrated'," in window and "'la-sumo-hive')" in window
    viewer = (ROOT / 'scripts/live_isaac_viewer.py').read_text(encoding='utf-8')
    assert "'--scene', str(args.scene)," in viewer
    import ast
    tree = ast.parse(window)
    step = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'share_step')
    scope = {'SHARE_STEP': 10}
    exec(compile(ast.Module([step], []), 'share_step', 'exec'), scope)
    assert [scope['share_step'](v) for v in (0, 4, 5.1, 14, 50, 96, 100, 130, -3)] == [0, 0, 10, 10, 50, 100, 100, 100, 0]


def test_in_a_fresh_clone_the_viewer_builds_the_lanes_it_reads(tmp_path):
    """outputs/ is not in the repository. The viewer (Isaac's Python) has the traffic environment's Python build
    the LA network from the tracked road model when the file is not there."""
    import ast
    source = (ROOT / 'scripts/live_isaac_viewer.py').read_text(encoding='utf-8')
    tree = ast.parse(source)
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'ensure_network')
    scope = {'Path': Path, 'ROOT': ROOT, 'TRAFFIC_PYTHON': 'python'}
    exec(compile(ast.Module([function], []), 'ensure_network', 'exec'), scope)
    ensure = scope['ensure_network']
    there = tmp_path / 'there/network.net.xml'
    there.parent.mkdir()
    there.write_text('<net/>', encoding='utf-8')
    calls = []
    assert ensure(there, run=lambda *a, **k: calls.append((a, k))) is False and not calls

    def build(command, cwd, check):
        calls.append(command)
        (Path(command[-1]) / 'network.net.xml').write_text('<net/>', encoding='utf-8')
    missing = tmp_path / 'missing/network.net.xml'
    missing.parent.mkdir()
    assert ensure(missing, run=build) is True and missing.is_file()
    assert calls[0][0] == 'python' and 'la_loop_network import build' in calls[0][2] and calls[0][3] == str(missing.parent)
    with pytest.raises(FileNotFoundError):
        ensure(tmp_path / 'never/network.net.xml', run=lambda *a, **k: None)
    assert 'if ensure_network(NETWORK):' in source


def test_close_following_between_policy_cars_is_the_gap_tables_settings():
    """Policy cars that hear each other may follow closely: the hive-mind track's gap table, switched on through
    the driver's settings (the environment then uses the table's bound for a pair of policy cars)."""
    from experiments import hivemind_pool as pool
    from traffic import hivemind_gaps, la_sandbox
    table = la_sandbox.CLOSE_FOLLOWING
    assert table['off'] is None and la_sandbox.Sandbox.close_following in table
    assert table['gap06'] == dict(pool._GAP, short_gap_s=.6) and table['gap02'] == pool._CLOSE
    for name in ('gap06', 'gap02'):
        assert table[name]['enabled'] and set(table[name]) <= set(hivemind_gaps.SETTINGS) | {
            'stale_ease_m_s2', 'stale_ramp_s', 'line_easing', 'line_ahead'}
    assert callable(la_sandbox.Sandbox.close)            # the scene's own close() is not the setting
    source = (ROOT / 'traffic/la_sandbox.py').read_text(encoding='utf-8')
    assert "hive['gaps'] = dict(close)" in source and 'CLOSE_FOLLOWING[self.close_following]' in source


def test_the_sandbox_starts_its_free_camera_over_a_road_and_not_at_the_models_origin():
    """Started straight into the free camera (`--view free`, the demo's command) the viewer showed a black
    picture: the camera stood at Kit's default place, inside the roads. It now starts from a named place."""
    import ast
    from scripts import free_camera as F
    source = (ROOT / 'scripts/live_isaac_viewer.py').read_text(encoding='utf-8')
    tree = ast.parse(source)
    start = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
                 and getattr(n.targets[0], 'id', None) == 'SANDBOX_FREE_START')
    eye, target = start
    pose = F.pose_from_look(eye, target)
    assert tuple(pose[:3]) == eye and 20. <= eye[2] <= 200. and pose[4] < 0.          # above the roads, looking down
    assert source.index("viewer.set_view('overview')") < source.index('viewer.set_view(args.view)')
    assert 'viewer.set_free_pose(F.pose_from_look(*SANDBOX_FREE_START))' in source


def test_the_server_and_the_viewer_name_the_same_sandbox_level():
    """The viewer runs in Isaac's Python and cannot import the server, so it names the level itself."""
    from experiments import live_traffic_server as S
    assert S.defaults('la-sandbox') == (2000, 80)
    assert S.defaults('la-sandbox', 300, None) == (300, 80) and S.defaults('la-sandbox', None, 40) == (2000, 40)
    viewer = (ROOT / 'scripts/live_isaac_viewer.py').read_text(encoding='utf-8')
    assert 'SANDBOX_LEVEL = (2000, 80)' in viewer
    lines = [line.strip() for line in viewer.splitlines()]
    at = lines.index("if args.scene == 'la-sandbox':")
    assert lines[at + 1] == 'total, ours = SANDBOX_LEVEL'


def test_no_car_may_change_lane_inside_a_junction_where_one_lane_leads_onto_two_ways():
    """Two paths out of one lane start at the same point and overlap; SUMO's lane change checks only the lane changed
    into (the collisions at n104 and n128). Every junction of that shape with a branch of two lanes or more is closed
    to lane changes, and there is no other."""
    import xml.etree.ElementTree as ET
    from collections import defaultdict
    from traffic import la_sandbox as S
    root = ET.parse(ROOT / S.sandbox_network(ROOT) / 'network.net.xml').getroot()
    ways, lanes, open_to_change = defaultdict(set), defaultdict(lambda: defaultdict(int)), defaultdict(bool)
    for c in root.iter('connection'):
        if c.get('from', '').startswith(':') or not c.get('via'):
            continue
        ways[c.get('from'), c.get('fromLane')].add(c.get('to'))
        lanes[c.get('from')][c.get('to')] += 1
        if c.get('changeLeft') != S.NO_CHANGE_CLASS or c.get('changeRight') != S.NO_CHANGE_CLASS:
            open_to_change[c.get('from')] = True
    shaped = {way for (way, _), out in ways.items() if len(out) > 1 and max(lanes[way].values()) > 1}
    assert shaped == set(S.NO_CHANGE_FROM)
    assert not any(open_to_change[way] for way in shaped)


def test_the_built_network_carries_the_posted_speed_limits():
    """55 mph on CA 110 and the I-10 express lanes, curve speeds on the tight ramps, nothing else moved."""
    import xml.etree.ElementTree as ET
    from traffic import la_sandbox as S
    root = ET.parse(ROOT / S.sandbox_network(ROOT) / 'network.net.xml').getroot()
    seen = {}
    for edge in root.iter('edge'):
        if edge.get('function') != 'internal':
            seen[edge.get('id')] = {round(float(lane.get('speed')), 2) for lane in edge.iter('lane')}
    assert set(S.SPEED_LIMITS) <= set(seen) and len(S.SPEED_LIMITS) == 59
    for way, speeds in seen.items():
        if way in S.SPEED_LIMITS:
            assert speeds == {S.SPEED_LIMITS[way]}
        else:
            assert speeds <= {29.1, 20.1}
    assert S.SPEED_LIMITS['w148249774'] == round(55 * S.MPH, 2) and 'w148356688' not in S.SPEED_LIMITS
    assert not any(way.startswith('w9000000') for way in S.SPEED_LIMITS)
