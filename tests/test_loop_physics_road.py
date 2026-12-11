"""The whole-loop road files for the physics server (traffic/loop_physics_road.py): the manifest written for the
rounded road passes the server's own reader against the loop network, as the as-built one does, with the same 341
lanes. No simulator. Skipped when the loop network (under outputs/, not in the repository) is not on disk.

    python -m pytest tests/test_loop_physics_road.py -q
"""
import json

import pytest

from traffic import loop_physics_road as R

NETWORK = R.ROOT / R.NETWORK
OUT = R.ROOT / 'outputs/learned-driver/physics-loop/road-test'      # the tests' own copy of the written manifest
pytestmark = pytest.mark.skipif(not (NETWORK.is_file() and (NETWORK.parent / 'corridor-manifest.json').is_file()),
                                reason='the loop network is not on disk')


def test_both_manifests_pass_the_servers_reader():
    found = R.check(OUT)
    assert found['model']['lanes'] == found['smooth']['lanes'] == 341
    for road in ('model', 'smooth'):
        assert found[road]['manifest_network_sha256'] == found['network_sha256']
    assert found['model']['lanegraph_sha256'] != found['smooth']['lanegraph_sha256']
    moved = found['rounded_against_as_built']
    assert moved['largest_plan_move_m'] == 0. and moved['ways_with_a_height_change'] == 22


def test_the_rounded_manifest_is_the_as_built_one_with_the_rounded_lane_graph():
    path = R.smooth_manifest(OUT)
    written, source = (json.loads(p.read_text(encoding='utf-8')) for p in (path, R.as_built_manifest()))
    assert path.name == 'la-sandbox-net-01-smooth-manifest.json' and path.is_relative_to(R.ROOT / 'outputs')
    assert written['lanegraph'] == 'highway_usd/la_10_110_smooth/lanegraph.json'
    assert written['smoothed_from'] == {k: source[k] for k in ('lanegraph', 'lanegraph_sha256')}
    for key in source:
        if key not in ('lanegraph', 'lanegraph_sha256'):
            assert written[key] == source[key]
    stamp = path.stat().st_mtime_ns
    assert R.smooth_manifest(OUT) == path and path.stat().st_mtime_ns == stamp      # not written again when unchanged
    assert R.road_files('smooth', out_dir=OUT) == (R.smooth_road.SMOOTH_MODEL, path)
    assert R.road_files('model')[1] == R.as_built_manifest()


def test_nothing_is_written_outside_outputs(tmp_path):
    with pytest.raises(ValueError, match='outputs'):
        R.smooth_manifest(tmp_path)
    with pytest.raises(ValueError, match='outputs'):
        R.smooth_manifest(R.ROOT / 'highway_usd/la_10_110_smooth/corridors')
    with pytest.raises(ValueError):
        R.road_files('rounded')
