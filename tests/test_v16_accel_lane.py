"""Plan v16's acceleration-lane roads (step A1): the builder's layout, a rebuild against the pinned checksums (skips
without netconvert), the six case ids and the 'v16-study-accel' row set; and step A2b's same start points (the
'v16-study-accel-b' row set, the pool's worker wrapper, moving a start onto the new road). No traffic is run."""
import json
import math
import shutil
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from scripts import build_la_10_110_corridors as v1
from scripts import build_la_10_110_corridors_accel as accel
from scripts import build_la_10_110_corridors_exact as exact
from traffic import highway_flow_rl_v12_contract as v12
from traffic import v16_accel_lane as A

ROOT = Path(__file__).resolve().parents[1]
_PATCHED = ('RULE_DRIVERS', 'ROW_SETS', '_row_set', '_driver', '_worker_main', '_worker_setup',
            '_v16_installed')
NEW_IDS = ['v16-val-la-nb-pasadena-accel-merge-8of16-medium', 'v16-val-la-sb-adams-accel-merge-8of16-medium',
           'v16-val-la-nb-pasadena-accel-merge-focused-1of16-medium',
           'v16-val-la-sb-adams-accel-merge-focused-1of16-medium',
           'v16-val-la-nb-pasadena-accel-following-8of16-dense', 'v16-val-la-sb-adams-accel-passing-4of16-medium']


@pytest.fixture(autouse=True, scope='module')
def _restore_the_pool_module():
    """experiments/v16_pool patches experiments/v15_pool when imported; put the pool module back afterwards."""
    from experiments import v15_pool as P
    saved = {name: getattr(P, name) for name in _PATCHED if hasattr(P, name)}
    from experiments import v16_pool as V
    V.install()
    yield
    for name in _PATCHED:
        if name in saved:
            setattr(P, name, saved[name])
        elif hasattr(P, name):
            delattr(P, name)


@pytest.fixture(scope='module')
def lanes():
    return v1.load_lanes()[0]


@pytest.fixture(scope='module')
def cfg():
    from traffic import highway_flow_rl_v14_contract as contract
    return contract.build_config(24)


@pytest.mark.parametrize('ident', sorted(accel.SITES))
def test_layout_is_round_18s_on_the_models_roads_with_the_lane_from_the_decks(lanes, ident):
    nodes, edges, connections, layout, shapes, reference, (model_ramp, cut, crossing) = accel.plain_xml(lanes, ident)
    n = accel.SITES[ident]['through_lanes']
    counts = {e.get('id'): int(e.get('numLanes')) for e in edges.findall('edge')}
    assert counts == {'sb1': n, 'sb2': n + 1, 'sb3': n + 1, 'sb4': n, 'sb5': n, 'mlk_on': 1}
    links = {(c.get('from'), int(c.get('fromLane')), c.get('to'), int(c.get('toLane'))): c
             for c in connections.findall('connection')}
    assert sorted(links) == sorted([('sb1', i, 'sb2', i + 1) for i in range(n)] + [('mlk_on', 0, 'sb2', 0)]
                                   + [('sb2', i, 'sb3', i) for i in range(n + 1)]
                                   + [('sb3', i, 'sb4', i - 1) for i in range(1, n + 1)]
                                   + [('sb4', i, 'sb5', i) for i in range(n)])      # the lane ends at n3
    assert links[('mlk_on', 0, 'sb2', 0)].get('visibility') is None                   # a plain link: no yield line
    site = A.CORRIDORS[ident]
    assert layout['accel_start_m'] == pytest.approx(site['accel_start_m'], abs=.01)
    assert layout['accel_end_m'] == pytest.approx(accel.ACCEL_END_M[ident]) and accel.ACCEL_END_M[ident] == site['accel_end_m']
    ramp = shapes['mlk_on_0']               # the model's ramp vertices up to where it is one lane width out
    assert np.array_equal(ramp[:-1], model_ramp[v1.arclength(model_ramp) < cut - 1e-6])
    assert np.linalg.norm(ramp[-1, :2] - crossing[:2]) <= accel.MAX_RAMP_SNAP_M
    for edge in ('sb2', 'sb3'):             # the lane: one lane width right of the right lane, vertex by vertex
        gap = np.linalg.norm(shapes[f'{edge}_1'][:, :2] - shapes[f'{edge}_0'][:, :2], axis=1)
        assert np.allclose(gap, v1.LANE_WIDTH, atol=1e-6)
    main, ramp_speed = exact.model_speeds(lanes, accel.SITES[ident])
    assert {e.get('id'): float(e.get('speed')) for e in edges.findall('edge')} == {
        **{f'sb{i}': main for i in range(1, 6)}, 'mlk_on': ramp_speed}
    assert {node.get('id') for node in nodes.findall('node') if node.get('shape')} == {'n2', 'n4'}


def test_rebuild_passes_its_checks_and_reproduces_the_pinned_networks():
    try:
        from traffic.sumo_backend import find_sumo_binary
        find_sumo_binary()
    except Exception:
        pytest.skip('SUMO netconvert is not installed')
    output = ROOT / 'outputs' / 'test-runs' / f'la-accel-{uuid.uuid4().hex[:8]}'
    try:
        for ident, site in A.CORRIDORS.items():
            manifest = accel.build(output / ident, ident)
            checks = manifest['compiled_checks']
            assert checks['passed'] and checks['round18_layout_checks'] and checks['ramp_link_state'] == 'M'
            assert checks['ramp_link_visibility'] is None and checks['accel_lane_drop'] and not checks['degenerate_lanes']
            assert max(abs(o - v1.LANE_WIDTH) for o in checks['accel_offset_m']) <= accel.MAX_ACCEL_OFFSET_ERROR_M
            assert checks['max_ramp_deviation_m'] < exact.MAX_RAMP_DEVIATION_M
            assert checks['max_through_lane_deviation_m'] < v1.MAX_LANE_DEVIATION_M
            assert manifest['network_sha256'] == site['network_sha256']                # deterministic rebuild
            assert manifest['geometry_version'] == A.GEOMETRY_VERSION and manifest['road_grade_lanes'] > 0
            assert 'ODbL' in manifest['attribution'] and manifest['accel_lane']['evidence'] == A.EVIDENCE
    finally:
        shutil.rmtree(output, ignore_errors=True)


@pytest.mark.parametrize('ident', sorted(A.CORRIDORS))
def test_the_built_networks_match_their_pins(ident):
    from traffic.highway_flow_contract import file_digest
    path = ROOT / A.CORRIDORS[ident]['network']
    if not path.is_file():
        pytest.skip('The acceleration-lane networks are not built in this checkout (outputs stay out of Git)')
    assert file_digest(path) == A.CORRIDORS[ident]['network_sha256']
    manifest = json.loads((path.parent / 'corridor-manifest.json').read_text(encoding='utf-8'))
    assert manifest['network_sha256'] == A.CORRIDORS[ident]['network_sha256'] and manifest['compiled_checks']['passed']


def test_six_new_case_ids_change_only_the_road(cfg):
    from traffic import v15_benchmark
    assert A.case_ids(cfg) == NEW_IDS
    for index, row in enumerate(v15_benchmark.cases(cfg)):
        moved = A.on_accel_roads([row])[0]
        if index < 8:                                                 # not an LA model road: unchanged
            assert moved == row
            with pytest.raises(ValueError):
                A.accel_row(row)
            continue
        assert {k: v for k, v in moved.items() if k != 'case'} == {k: v for k, v in row.items() if k != 'case'}
        assert {k for k in row['case'] if moved['case'][k] != row['case'][k]} == {
            'id', 'network', 'network_sha256', 'geometry_version', 'geometry_note', 'visibility_assumption'}
        assert moved['case']['network'] == A.CORRIDORS[row['case']['corridor']]['network']
        assert row['case']['network_sha256'] == v12.LA_CORRIDORS_EXACT[row['case']['corridor']]['network_sha256']


def test_study_accel_rows_are_the_study_rows_on_the_new_roads(cfg):
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    assert V.STUDY_ACCEL_ROW_SET in P.ROW_SETS
    study, moved = V.study_rows(cfg), V.study_accel_rows(cfg)
    assert len(moved) == len(study) == 420
    for index, (old, new) in enumerate(zip(study, moved)):
        assert old['seed'] == new['seed']
        if index % 14 < 8:
            assert new == old
        else:
            assert new['case']['id'] == NEW_IDS[index % 14 - 8]
    assert P._row_set(cfg, V.STUDY_ACCEL_ROW_SET) == moved and P._row_set(cfg, V.STUDY_ROW_SET) == study


# --------------------------------------------------------------------------- the same start points (step A2b)

def test_point_at_and_project_follow_sumos_position_scaling():
    lane = dict(shape=[(0., 0.), (10., 0.), (10., 10.)], length=20.)
    assert A.point_at(lane, 15.) == pytest.approx((10., 5.))
    position, distance, outside = A.project(lane, (10., 5.))
    assert position == pytest.approx(15.) and distance == pytest.approx(0.) and outside is False
    position, distance, outside = A.project(lane, (-3., 0.))
    assert position == 0. and distance == pytest.approx(3.) and outside is True
    position, distance, outside = A.project(lane, (4., 1.))
    assert position == pytest.approx(4.) and distance == pytest.approx(1.) and outside is False
    scaled = dict(lane, length=40.)                 # SUMO spreads a lane's 40 m of positions over its 20 m shape
    assert A.point_at(scaled, 30.) == pytest.approx((10., 5.)) and A.project(scaled, (10., 5.))[0] == pytest.approx(30.)


def test_accel_b_rows_name_todays_road_for_every_start(cfg):
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    assert V.STUDY_ACCEL_B_ROW_SET in P.ROW_SETS
    study, accel, moved = V.study_rows(cfg), V.study_accel_rows(cfg), V.study_accel_b_rows(cfg)
    assert len(moved) == 420
    for index, (old, plain, new) in enumerate(zip(study, accel, moved)):
        if index % 14 < 8:                                            # not an LA model road: unchanged
            assert new == old and 'start_points' not in new['case']
            continue
        assert {k: v for k, v in new.items() if k != 'case'} == {k: v for k, v in plain.items() if k != 'case'}
        assert {k: v for k, v in new['case'].items() if k != 'start_points'} == plain['case']
        assert new['case']['start_points'] == dict(method=A.START_METHOD, network=old['case']['network'],
                                                   network_sha256=old['case']['network_sha256'])
    assert P._row_set(cfg, V.STUDY_ACCEL_B_ROW_SET) == moved


def test_the_worker_setup_wraps_the_runners_env_for_once(monkeypatch):
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    written, moved = [], []

    class Env:
        def _write_demand(self, path, seed):
            written.append((path, seed))
            return 'manifest'

    def env_for(cfg, row, *args, **kwargs):
        return Env()
    base = SimpleNamespace(env_for=env_for)
    monkeypatch.setattr(P, '_W', dict(base=base))
    monkeypatch.setitem(V._ORIGINAL, 'worker_setup', lambda *args, **kwargs: 'set up')
    assert V._worker_setup('libsumo', 24, 'policies') == 'set up'
    wrapped = base.env_for
    assert wrapped is not env_for and wrapped.same_start
    assert V._worker_setup('libsumo', 24, 'policies') == 'set up' and base.env_for is wrapped         # only once
    assert wrapped(None, dict(case=dict(id='today')))._write_demand('p', 1) == 'manifest' and written == [('p', 1)]

    def same_start(env, write, path, seed, start_points):
        moved.append((write('q', seed), path, seed, start_points))
        return 'moved'
    monkeypatch.setattr(A, 'write_same_start', same_start)
    points = dict(network='n', network_sha256='s')
    env = wrapped(None, dict(case=dict(id='accel-b', start_points=points)))
    assert env._write_demand('r', 2) == 'moved' and moved == [('manifest', 'r', 2, points)]


@pytest.mark.parametrize('ident', sorted(A.CORRIDORS))
def test_a_start_on_todays_road_moves_to_the_same_world_point(ident):
    from environments.highway_environment_v05 import ContinuousMotionLaneGraph
    road_path, today_path = ROOT / A.CORRIDORS[ident]['network'], ROOT / v12.LA_CORRIDORS_EXACT[ident]['network']
    if not road_path.is_file() or not today_path.is_file():
        pytest.skip('The networks are not built in this checkout (outputs stay out of Git)')
    today, road = ContinuousMotionLaneGraph(today_path, 3), ContinuousMotionLaneGraph(road_path, 3)
    today_lanes, road_lanes = A.lane_table(today_path), A.lane_table(road_path)
    same = 0
    for lid, lane in sorted(today_lanes.items()):
        kind = today.identity(lid).get('kind')
        if lane['internal'] or kind not in ('through', 'ramp'):
            continue
        for fraction in (.25, .5, .75):
            row = dict(route='ramp' if kind == 'ramp' else 'main', lane_id=lid, position=fraction * lane['length'],
                       slot=f'{lid} at {fraction}')
            try:
                new, edge, index, position, shift, how = A.move_start(row, today, road, today_lanes, road_lanes)
            except ValueError as error:                   # only beyond the new road's lanes, never beside them
                assert 'starts' in str(error) and 'to the side' not in str(error)
                continue
            assert road.identity(new) == today.identity(lid) and road.lanes[new]['edge'] == road.lanes[new]['edge']
            if how == 'same':
                same += 1
                assert math.dist(A.point_at(today_lanes[lid], row['position']),
                                 A.point_at(road_lanes[new], position)) <= A.SAME_POINT_M + 1e-9
            else:
                assert how == 'junction' and shift <= A.JUNCTION_LIMIT_M
    assert same >= 20
