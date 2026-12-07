"""The live scene's merge settings (traffic/live_profiles.py, traffic/la_live.merge_network).

The live scene's SUMO drivers follow closer and pull away faster than the benchmark's, and the LA corridor's merge
node is a SUMO zipper node in a live-only copy of the corridor network. The benchmark's profiles and networks, and
the physics scene, are unchanged. The zipper copy needs netconvert; that test is skipped without it.
"""
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_live_profiles_are_the_benchmarks_names_closer_and_quicker():
    from traffic.highway_v05_demand import PROFILES
    from traffic.live_profiles import LIVE_PROFILES
    assert PROFILES == {                                  # the benchmark's own, pinned: the live scene does not change them
        'native_cautious': dict(tau=2.0, accel=1.6, decel=4.5, speedFactor=.94),
        'native_balanced': dict(tau=1.75, accel=2.0, decel=4.5, speedFactor=.97),
        'native_attentive': dict(tau=1.5, accel=2.2, decel=4.5, speedFactor=1.0)}
    assert sorted(LIVE_PROFILES) == sorted(PROFILES)
    for name, live in LIVE_PROFILES.items():
        bench = PROFILES[name]
        assert 1.0 <= live['tau'] < bench['tau'] and bench['accel'] < live['accel'] <= 3.0
        assert live['decel'] == bench['decel'] and live['speedFactor'] == bench['speedFactor']


def _types(root):
    return {t.get('id'): t for t in root.iter('vType')}


def test_live_loop_writes_the_profiles_it_is_given():
    live_loop = pytest.importorskip('traffic.live_loop')    # needs the environment's packages
    from traffic.highway_v05_demand import PROFILES
    from traffic.live_profiles import LIVE_PROFILES
    root = ET.Element('routes')
    live_loop.vehicle_types(root)                         # default: the benchmark's
    assert {n: float(t.get('tau')) for n, t in _types(root).items() if n != 'controlled'} == \
        {n: p['tau'] for n, p in PROFILES.items()}
    root = ET.Element('routes')
    live_loop.vehicle_types(root, profiles=LIVE_PROFILES)
    types = _types(root)
    assert {n: (float(types[n].get('tau')), float(types[n].get('accel'))) for n in LIVE_PROFILES} == \
        {n: (p['tau'], p['accel']) for n, p in LIVE_PROFILES.items()}
    assert types['controlled'].get('tau') == '1.5' and types['controlled'].get('accel') == '2'   # our cars' type: unchanged
    # the SUMO scene's loop uses the live profiles, the physics scene's the benchmark's
    assert live_loop.LiveLoop.human_profiles is LIVE_PROFILES and live_loop.LiveLoopEnv.human_profiles is None
    source = (ROOT / 'traffic/live_physics.py').read_text(encoding='utf-8')
    assert 'human_profiles = None' in source and "merge_node = 'priority'" in source


def test_background_types_use_the_live_profiles(tmp_path):
    from traffic.la_live import vehicle_types_file
    from traffic.live_profiles import LIVE_PROFILES
    vehicle_types_file(tmp_path / 'types.xml')
    types = _types(ET.parse(tmp_path / 'types.xml').getroot())
    for name, profile in LIVE_PROFILES.items():
        assert float(types[name].get('tau')) == profile['tau'] and float(types[name].get('accel')) == profile['accel']
        assert types[name].get('lcStrategic') == '4' and types[name].get('lcAssertive') == '1.5'


def _netconvert():
    try:
        import os
        from traffic.sumo_backend import find_sumo_binary
        binary = find_sumo_binary().with_name('netconvert.exe' if os.name == 'nt' else 'netconvert')
        return binary if binary.is_file() else None
    except Exception:
        return None


def _plain_corridor(folder, network_sha='0' * 64):
    """A small corridor in the builder's plain files: a three-lane road and a one-lane ramp joining its right lane."""
    folder.mkdir(parents=True)
    (folder / 'nodes.nod.xml').write_text(
        '<nodes>'
        '<node id="n0" x="0" y="0" type="priority"/><node id="ramp_start" x="0" y="-60" type="priority"/>'
        '<node id="n1" x="300" y="0" type="priority"/><node id="n2" x="600" y="0" type="priority"/>'
        '</nodes>', encoding='utf-8')
    (folder / 'edges.edg.xml').write_text(
        '<edges>'
        '<edge id="sb1" from="n0" to="n1" numLanes="3" speed="29" priority="3"/>'
        '<edge id="sb2" from="n1" to="n2" numLanes="3" speed="29" priority="3"/>'
        '<edge id="mlk_on" from="ramp_start" to="n1" numLanes="1" speed="20" priority="2"/>'
        '</edges>', encoding='utf-8')
    (folder / 'connections.con.xml').write_text(
        '<connections>'
        + ''.join(f'<connection from="sb1" to="sb2" fromLane="{i}" toLane="{i}"/>' for i in range(3))
        + '<connection from="mlk_on" to="sb2" fromLane="0" toLane="0"/>'
        '</connections>', encoding='utf-8')
    (folder / 'corridor-manifest.json').write_text(json.dumps(dict(
        network=f'{folder.parent.name}/{folder.name}/network.net.xml', network_sha256=network_sha,
        lane_graph_ways=dict(upstream=[1], downstream=[2], ramp_lanes=['3_0']))), encoding='utf-8')


def test_merge_network_priority_is_the_corridor_as_cut():
    from traffic.la_live import CORRIDOR, corridor_network, merge_network
    assert merge_network(ROOT, CORRIDOR, 'priority') == corridor_network(ROOT, CORRIDOR)
    with pytest.raises(ValueError):
        merge_network(ROOT, CORRIDOR, 'roundabout')


@pytest.mark.skipif(_netconvert() is None, reason='netconvert is not installed')
def test_zipper_copy_changes_the_merge_node_only(tmp_path):
    from traffic import la_live
    corridor = 'la-110-sb-adams-onramp'
    source = tmp_path / la_live.BENCHMARK_CORRIDORS / corridor
    _plain_corridor(source, 'a' * 64)
    relative, sha = la_live.merge_network(tmp_path, corridor)
    assert relative == f'{la_live.ZIPPER_CORRIDORS}/{corridor}/network.net.xml'
    made = tmp_path / relative
    net = ET.parse(made).getroot()
    kinds = {j.get('id'): j.get('type') for j in net.iter('junction') if not j.get('id').startswith(':')}
    assert kinds['n1'] == 'zipper' and all(kind != 'zipper' for node, kind in kinds.items() if node != 'n1')
    states = {(c.get('from'), c.get('fromLane')): c.get('state') for c in net.iter('connection') if c.get('to') == 'sb2'}
    assert states[('mlk_on', '0')] == 'Z' and states[('sb1', '0')] == 'Z'       # the two ways that share the right lane
    assert states[('sb1', '1')] != 'Z' and states[('sb1', '2')] != 'Z'
    manifest = json.loads((made.parent / 'corridor-manifest.json').read_text(encoding='utf-8'))
    assert manifest['network'] == relative and manifest['network_sha256'] == sha and len(sha) == 64
    assert manifest['merge_node'] == 'n1' and manifest['merge_node_type'] == 'zipper'
    assert manifest['merge_node_source_sha256'] == 'a' * 64 and manifest['lane_graph_ways']['upstream'] == [1]
    assert json.loads((source / 'corridor-manifest.json').read_text(encoding='utf-8'))['network_sha256'] == 'a' * 64
    # kept while the corridor's network is the same, built again when it has changed
    stamp = made.stat().st_mtime_ns
    assert la_live.merge_network(tmp_path, corridor) == (relative, sha) and made.stat().st_mtime_ns == stamp
    data = json.loads((source / 'corridor-manifest.json').read_text(encoding='utf-8'))
    (source / 'corridor-manifest.json').write_text(json.dumps(dict(data, network_sha256='b' * 64)), encoding='utf-8')
    la_live.merge_network(tmp_path, corridor)
    assert json.loads((made.parent / 'corridor-manifest.json').read_text(encoding='utf-8'))[
        'merge_node_source_sha256'] == 'b' * 64


def test_the_la_scene_asks_for_the_zipper_merge_and_reports_it():
    from traffic.la_live import LaPolicyLoop
    assert LaPolicyLoop.merge_node == 'zipper'
    source = (ROOT / 'traffic/la_live.py').read_text(encoding='utf-8')
    assert 'merge_network(ROOT, self.corridor, self.merge_node)' in source and 'merge_node=self.merge_node' in source
