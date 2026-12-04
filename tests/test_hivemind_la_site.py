"""Hive-mind showcase: the LA model's added lane, cut as a SUMO corridor for the merge into the close line (the user,
December 4, 2026: "Stage on LA model"). The corridor's geometry from the model's lane graph (no SUMO), a rebuild
against the pinned checksum (skips without netconvert), and the built corridor against its pin, its road heights and
the staged scene's start (skip where it is not built: outputs stay out of Git). No traffic is run."""
import json
import shutil
import uuid
from pathlib import Path

import numpy as np
import pytest

from traffic import hivemind_la_site as SITE

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def lanes():
    return SITE.model_lanes()[0]


def built():
    path = ROOT / SITE.NETWORK
    if not path.is_file():
        pytest.skip('The LA merge corridor is not built in this checkout (outputs stay out of Git)')
    return path


def test_every_lane_of_the_corridor_is_a_chain_of_model_lanes_with_the_model_s_speed(lanes):
    shapes, facts = SITE.geometry(lanes)
    assert sorted(shapes) == ['mlk_on_0', 'sb1_0', 'sb2_0', 'sb2_1', 'sb3_0', 'sb4_0', 'sb5_0']
    assert facts['speeds_m_s'] == dict(sb1_0=29.1, sb2_0=29.1, sb2_1=29.1, sb3_0=29.1, sb4_0=20.1, sb5_0=20.1,
                                       mlk_on_0=20.1)                        # 65 mph collector, 45 mph connector/exit
    assert shapes['sb2_0']['model'] == ['25448272_2'] and shapes['sb2_1']['model'] == ['25448272_1']
    assert shapes['mlk_on_0']['model'] == list(SITE.RAMP[1])
    for value in shapes.values():                                             # the model's own points, heights kept
        lane_points = [p for lane in value['model'] for p in lanes[lane]['pts']]
        assert value['shape'].shape[1] == 3 and value['shape'][0].tolist() == [float(v) for v in lane_points[0]]
        assert value['shape'][-1].tolist() == [float(v) for v in lane_points[-1]]


def test_the_added_lane_is_full_width_and_then_narrows_into_the_through_lane(lanes):
    _, facts = SITE.geometry(lanes)
    assert facts['added_offset_at_start_m'] == pytest.approx(3.66, abs=.01)  # a lane width beside the through lane
    assert facts['added_offset_at_end_m'] == pytest.approx(0., abs=.01)      # ...and on top of it at its end
    assert facts['added_lane_m'] == pytest.approx(150.6, abs=.1)
    assert facts['added_full_width_m'] == pytest.approx(64.9, abs=.1)
    assert facts['upstream_m'] > 460. and facts['ramp_m'] > 390. and facts['downstream_m'] > 500.


def test_the_plain_files_link_the_ramp_into_the_added_lane_and_nothing_out_of_it(lanes):
    nodes, edges, connections, shapes, _ = SITE.plain_xml(lanes)
    links = sorted((c.get('from'), int(c.get('fromLane')), c.get('to'), int(c.get('toLane'))) for c in connections)
    assert links == sorted(SITE.CONNECTIONS)
    assert ('mlk_on', 0, 'sb2', 0) in links and not [link for link in links if link[:2] == ('sb2', 0)]
    assert {e.get('id'): int(e.get('numLanes')) for e in edges} == dict(sb1=1, sb2=2, sb3=1, sb4=1, sb5=1, mlk_on=1)
    for edge in edges:
        for lane in edge.findall('lane'):
            assert lane.get('shape') == SITE.V1.shape_text(shapes[f'{edge.get("id")}_{lane.get("index")}']['shape'])
    assert [n.get('id') for n in nodes if n.get('type') == 'dead_end'] == ['n0', 'n5', 'ramp_start']
    # where the road only continues, an explicit junction one lane wide and 0.32 m deep, centred on the model's join
    junctions = {n.get('id'): n.get('shape') for n in nodes if n.get('shape')}
    assert set(junctions) == set(SITE.CONTINUATION_NODES) == {'n3', 'n4'}
    for name, before in (('n3', 'sb3_0'), ('n4', 'sb4_0')):
        corners = np.array([[float(v) for v in p.split(',')] for p in junctions[name].split()])
        assert len(corners) == 5 and corners[0].tolist() == corners[-1].tolist()             # closed
        assert np.allclose(corners[:4].mean(axis=0), shapes[before]['shape'][-1], atol=1e-3)
        sides = np.linalg.norm(np.diff(corners[:, :2], axis=0), axis=1)
        assert sorted(sides) == pytest.approx([.32, .32, 3.66, 3.66], abs=.002)       # 3 decimals in the file


def test_a_chain_that_does_not_follow_on_or_changes_speed_is_refused(lanes):
    with pytest.raises(ValueError, match='does not follow'):
        SITE.chain(lanes, ('25448272_2', '1035902839_1'))
    with pytest.raises(ValueError, match='several speed limits'):
        SITE.chain(lanes, ('519308884_1', '148356759_0'))                    # the collector into the exit


def test_a_rebuild_passes_its_checks_and_reproduces_the_pinned_network():
    try:
        from traffic.sumo_backend import find_sumo_binary
        find_sumo_binary()
    except Exception:
        pytest.skip('SUMO netconvert is not installed')
    output = ROOT / 'outputs' / 'test-runs' / f'la-hivemind-{uuid.uuid4().hex[:8]}'
    try:
        manifest = SITE.build(output)
        checks = manifest['compiled_checks']
        assert checks['passed'] and checks['links'] and checks['added_lane_ends'] and checks['model_speeds']
        assert checks['max_lane_deviation_m'] <= SITE.MAX_DEVIATION_M               # junction lanes included
        assert not checks['degenerate_lanes'] and min(checks['junction_lane_m'].values()) >= .3
        assert manifest['network_sha256'] == SITE.NETWORK_SHA256                 # deterministic rebuild
        assert manifest['through_lanes'] == SITE.THROUGH_LANES == 1
        assert manifest['lane_graph_ways'] == SITE.LANE_GRAPH_WAYS and 'ODbL' in manifest['attribution']
        with pytest.raises(ValueError, match='fresh'):
            SITE.build(output)
    finally:
        shutil.rmtree(output, ignore_errors=True)


def test_the_built_corridor_matches_its_pin_and_takes_its_heights_from_the_model():
    from traffic.highway_flow_contract import file_digest
    from traffic.road_grade import RoadGrade
    path = built()
    assert file_digest(path) == SITE.NETWORK_SHA256
    manifest_path = path.parent / 'corridor-manifest.json'
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    assert manifest['network_sha256'] == SITE.NETWORK_SHA256 and manifest['compiled_checks']['passed']
    grade = RoadGrade(path, manifest_path)
    assert {'sb1_0', 'sb2_0', 'sb2_1', 'mlk_on_0'} <= set(grade.profiles)
    assert grade.info['source'] == 'model lane graph (corridor manifest)'
    assert abs(grade.grade('sb2_1', 70.)) < .08                               # a grade, not a step at the joins


def test_on_the_built_road_the_scene_fits_and_its_place_is_behind_the_line_s_fourth_car():
    from environments.highway_environment_v05 import ContinuousMotionLaneGraph
    from traffic import hivemind_gaps as G
    from traffic import hivemind_scenarios as SC
    from traffic import hivemind_stage as ST
    from traffic.highway_v05_demand import MAIN_ROUTE, RAMP_ROUTE, _through_paths
    graph = ContinuousMotionLaneGraph(str(built()), SITE.THROUGH_LANES)
    assert _through_paths(graph) == [['sb1_0', 'sb2_1', 'sb3_0', 'sb4_0', 'sb5_0']]
    assert graph.identity('sb2_0') == dict(kind='auxiliary') and graph.lanes['sb2_0']['length'] < 150.
    name, groups, _, decisions = SC.LA_MERGE_STAGES[0]
    speed = SC.LA_MERGE_SPEED_M_S
    stage = dict(schema=ST.SCHEMA, name=name, speed_m_s=speed, groups=[dict(g) for g in groups])
    rows = ST.layout(graph, stage, SC.LA_MERGE_LIMIT_M_S)
    ramp = next(r for r in rows if r['group'] == 'ramp')
    line = [r for r in rows if r['group'] == 'line']
    to_added = graph.distances(ST.RAMP_LANE, ramp['position'], RAMP_ROUTE)['sb2_0']
    assert to_added / speed == pytest.approx(7.4, abs=.05)                     # it asks at once with 15 s
    ahead = [to_added - graph.distances('sb1_0', r['position'], MAIN_ROUTE)['sb2_1'] for r in line]
    margin = G.SETTINGS['merge_margin_m']                                    # the place rule's "ahead of the place"
    assert ahead[3] - margin == pytest.approx(5.6, abs=.1) and margin - ahead[4] == pytest.approx(5.6, abs=.1)
    assert ahead[0] == pytest.approx(39.9, abs=.1)
    # the line's first car is still on the road at the end of the run, even at the row's ceiling
    to_end = graph.distances('sb1_0', line[0]['position'], MAIN_ROUTE)['sb5_0'] + graph.lanes['sb5_0']['length']
    assert to_end - SC.LA_MERGE_LIMIT_M_S * decisions / 10. > 100.


def test_the_ramp_car_starts_where_the_driver_s_curve_rule_lets_it_keep_the_row_s_speed():
    """Most of the connector is a loop. The first run on this road (record M2-la-merge) started the ramp car inside
    it at 19.5 m/s, where the driver's curve rule holds a car to about 12 m/s: it braked at 2.8 m/s^2, the line passed
    it and the merge failed. By the driver's own rule (traffic/v15_rule_expert: its curve points and `curve_cap`, from
    the lane shapes SUMO gives), every car of the scene can keep the row's ceiling from where it starts."""
    import types
    import xml.etree.ElementTree as ET

    from environments.highway_environment_v05 import ContinuousMotionLaneGraph
    from traffic import hivemind_scenarios as SC
    from traffic import v15_rule_expert as v3
    from traffic.highway_v05_demand import MAIN_ROUTE, RAMP_ROUTE
    from traffic.hivemind_stage import RAMP_LANE
    path = built()
    graph = ContinuousMotionLaneGraph(str(path), SITE.THROUGH_LANES)
    shapes = {lane.get('id'): [tuple(float(v) for v in p.split(',')[:2]) for p in lane.get('shape').split()]
              for lane in ET.parse(path).getroot().iter('lane')}
    expert = v3.RuleExpert(None, record=False)
    env = types.SimpleNamespace(time=0., states={}, graph=graph,
                                conn=types.SimpleNamespace(lane=types.SimpleNamespace(getShape=shapes.__getitem__)))

    def cap(lane, position, route):
        env.time += 1.                                                  # a new decision: no distances cached
        env.states['car'] = dict(lane_id=lane, lane_position=float(position), route=route)
        return v3.curve_cap(expert._curve_points(env, 'car', env.states['car']))

    groups = {g['name']: g for g in SC.LA_MERGE_STAGES[0][1]}
    ceiling = SC.LA_MERGE_LIMIT_M_S
    assert cap(RAMP_LANE, 126.8, RAMP_ROUTE) < 12.5                   # the first run's start, inside the loop
    ramp = [cap(RAMP_LANE, p, RAMP_ROUTE)
            for p in np.arange(groups['ramp']['front_m'], graph.lanes[RAMP_LANE]['length'], 1.)]
    ramp += [cap('sb2_0', p, RAMP_ROUTE) for p in np.arange(0., graph.lanes['sb2_0']['length'], 1.)]
    assert min(ramp) >= ceiling + .5
    tail = groups['line']['front_m'] - 6 * (4.8 + 2.5 + .2 * SC.LA_MERGE_SPEED_M_S)
    line = [cap(lane, p, MAIN_ROUTE)
            for lane, first in (('sb1_0', tail), ('sb2_1', 0.), ('sb3_0', 0.), ('sb4_0', 0.), ('sb5_0', 0.))
            for p in np.arange(first, graph.lanes[lane]['length'], 2.)]
    assert min(line) >= ceiling + .5
