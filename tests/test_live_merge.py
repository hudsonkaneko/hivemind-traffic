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
    # the SUMO scene's loop uses the merge scene's profiles, the physics scene's the benchmark's
    from traffic.live_profiles import LIVE_MERGE_PROFILES
    assert live_loop.LiveLoop.human_profiles is LIVE_MERGE_PROFILES and live_loop.LiveLoopEnv.human_profiles is None
    source = (ROOT / 'traffic/live_physics.py').read_text(encoding='utf-8')
    assert 'human_profiles = None' in source and "merge_node = 'priority'" in source


def test_the_merge_scenes_sumo_drivers_do_not_change_lane_for_speed():
    # step 11 of documentation/merge-slowdowns-v01.md: the live profiles with lcSpeedGain 0, for SUMO's cars only
    live_loop = pytest.importorskip('traffic.live_loop')
    from traffic.live_profiles import LIVE_MERGE_PROFILES, LIVE_PROFILES
    assert LIVE_MERGE_PROFILES == {name: dict(profile, lcSpeedGain=0) for name, profile in LIVE_PROFILES.items()}
    assert all('lcSpeedGain' not in profile for profile in LIVE_PROFILES.values())
    root = ET.Element('routes')
    live_loop.vehicle_types(root, profiles=live_loop.LiveLoop.human_profiles)
    types = _types(root)
    assert {name: types[name].get('lcSpeedGain') for name in LIVE_PROFILES} == {name: '0' for name in LIVE_PROFILES}
    assert types['controlled'].get('lcSpeedGain') is None            # our cars' lane changes are the policy's
    for name, profile in LIVE_PROFILES.items():                     # following and pulling away: as before
        assert float(types[name].get('tau')) == profile['tau'] and float(types[name].get('accel')) == profile['accel']


def test_background_types_use_the_live_profiles(tmp_path):
    from traffic.la_live import vehicle_types_file
    from traffic.live_profiles import LIVE_PROFILES
    vehicle_types_file(tmp_path / 'types.xml')
    types = _types(ET.parse(tmp_path / 'types.xml').getroot())
    for name, profile in LIVE_PROFILES.items():
        assert float(types[name].get('tau')) == profile['tau'] and float(types[name].get('accel')) == profile['accel']
        assert types[name].get('lcStrategic') == '4' and types[name].get('lcAssertive') == '1.5'
        assert types[name].get('lcSpeedGain') is None               # the whole-model background: SUMO's default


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


def test_the_zipper_copy_is_given_the_ramps_yield_entries_marked_zipper():
    """A zipper node compiles the ramp's connection as 'Z', so the lane graph of the copy has no yield entry and the
    ramp driver's plan never ran (the live scene from 3ab376c to December 7, 2026)."""
    from traffic.la_live import declare_ramp_entries

    class Graph:
        def __init__(self, path=None, through=None):
            self.through_lanes = through
            self.lanes = {'ramp_0': dict(length=190.), 'main_0': dict(length=300.), ':n_0': dict(length=34.)}
            self.yield_entries = {} if path is None else {'ramp_0': dict(target='main_0', via=':n_0')}

    class Env:
        graph = Graph()

    env = Env()
    assert declare_ramp_entries(env, 'the-corridor-as-cut.net.xml') == ['ramp_0']
    assert env.graph.yield_entries == {'ramp_0': dict(target='main_0', via=':n_0', zipper=True)}
    env.graph.lanes['main_0']['length'] = 290.                        # not the same road: refused
    with pytest.raises(ValueError):
        declare_ramp_entries(env, 'the-corridor-as-cut.net.xml')


def test_the_live_scene_picks_its_ramp_driver_by_the_merge_node():
    pytest.importorskip('gymnasium')
    live_loop = pytest.importorskip('traffic.live_loop')
    from traffic import merge_drive
    from traffic.ramp_driver import NAME_V20
    assert live_loop.DRIVER == 'rule:hivemind-v09-ramp' and live_loop.ZIPPER_DRIVER == NAME_V20
    source = (ROOT / 'traffic/live_loop.py').read_text(encoding='utf-8')
    assert 'self.driver_name = ZIPPER_DRIVER if self.entries_reference is not None else DRIVER' in source
    assert 'la_live.declare_ramp_entries(env, self.entries_reference)' in source
    source = (ROOT / 'traffic/la_live.py').read_text(encoding='utf-8')
    assert "entries_from=(self.corridor if self.merge_node != 'priority' else None)" in source
    # the merge drive's staged scenes use the same driver as the scene whose traffic they copy
    assert merge_drive.live_driver('live') == live_loop.ZIPPER_DRIVER == merge_drive.ZIPPER_DRIVER
    assert merge_drive.live_driver('benchmark') == live_loop.DRIVER == merge_drive.DRIVER


def test_the_merge_check_counts_ramp_passes_slow_ones_and_hard_braking():
    from experiments import live_merge_check as C
    rows = [(1., 'agent_0', C.RAMP, 192.8, 20., 0.)]                  # the ramp's length; inside the warm-up
    # one car of ours over the ramp's last 70 m and the junction at 12 m/s, braking hard for three steps to 4 m/s
    for k in range(40):
        speed = 12. if k < 20 else max(4., 12. - 4.5 * .1 * (k - 19))
        rows.append((40. + k * .1, 'agent_1', C.RAMP if k < 30 else C.JUNCTION + '_0', 125. + 2. * k if k < 30 else
                     2. * (k - 30), speed, -4.5 if 20 <= k < 23 else 0.))
    # a second pass by the same car a minute later, steady; a SUMO car braking on the right lane; a car far up the ramp
    rows += [(100. + k * .1, 'agent_1', C.RAMP, 130. + 2. * k, 15., 0.) for k in range(30)]
    rows += [(50., 'sumo_7', C.RIGHT_LANE, 400., 18., -5.), (50.1, 'sumo_7', C.RIGHT_LANE, 401.8, 17.5, -3.2)]
    rows += [(60. + k * .1, 'agent_2', C.RAMP, 20. + k, 10., 0.) for k in range(20)]
    passes = C.ramp_passes(rows)
    assert len(passes) == 2 and passes[0][0][1] == pytest.approx(125. - 192.8) and passes[0][-1][1] == 18.
    total = C.totals(rows)
    assert total['ramp_passes'] == 2 and total['passes_under_11_mph'] == 1 and total['passes_under_20_mph'] == 1
    assert total['lowest_pass_mph'] == pytest.approx(4. * C.MPH, abs=.05)
    assert total['hard_brake_steps_ours'] == 3 and total['hard_brake_steps_sumo'] == 1
    assert total['steps_at_3_m_s2_ours'] == 3 and total['steps_at_3_m_s2_sumo'] == 2


def _drive(car, start_s, from_m, to_m, speed, ramp=False):
    """Rows for one car at a steady speed along the ramp or the joined lane, by metres before the conflict point."""
    from experiments import live_merge_check as C
    rows, metres, time = [], from_m, start_s
    while metres >= to_m:
        way = metres + C.CONFLICT_M                     # metres before the shared lane's start (the junction's end)
        if way > C.JUNCTION_M:
            lane, position = (C.RAMP, C.RAMP_M) if ramp else (C.RIGHT_LANE, C.MAIN_M)
            position -= way - C.JUNCTION_M
        elif way > 0.:
            lane, position = (C.JUNCTION if ramp else C.MAIN_JUNCTION) + '_0', C.JUNCTION_M - way
        else:
            edge = max((e for e in C.AFTER if C.AFTER[e] <= -way), key=C.AFTER.get)
            lane, position = edge + '_0', -way - C.AFTER[edge]
        rows.append((round(time, 1), car, lane, round(position, 2), speed, 0.))
        metres, time = metres - speed * .1, time + .1
    return rows


def test_the_merge_check_places_cars_by_metres_before_the_conflict_point():
    from experiments import live_merge_check as C
    assert C.place(C.RAMP, C.RAMP_M) == (pytest.approx(C.JUNCTION_M - C.CONFLICT_M), 'ramp')
    assert C.place(C.RIGHT_LANE, C.MAIN_M - 100.) == (pytest.approx(100. + C.JUNCTION_M - C.CONFLICT_M), 'main')
    assert C.place(C.MAIN_JUNCTION + '_0', C.JUNCTION_M - C.CONFLICT_M) == (pytest.approx(0.), 'main')
    assert C.place('sb3_0', 10.) == (pytest.approx(-C.CONFLICT_M - C.AFTER['sb3'] - 10.), None)
    assert C.place('sb1_1', C.MAIN_M)[1] is None and C.place('sb1_1', C.MAIN_M)[0] is not None
    assert C.place('sb1_1', C.MAIN_M, own_lane_only=True) == (None, None)
    assert C.place('elsewhere_0', 5.) == (None, None)


def test_the_merge_area_times_each_car_against_free_driving():
    from experiments import live_merge_check as C
    rows = _drive('sumo_1', 30., 305., -255., C.FREE_MAIN_M_S)                  # free: no delay
    rows += _drive('sumo_2', 40., 305., -255., C.FREE_MAIN_M_S / 2.)            # half speed: twice the time
    rows += _drive('agent_1', 50., 185., -255., C.FREE_RAMP_M_S, ramp=True)     # a ramp car at the ramp's free speed
    rows += _drive('sumo_3', 5., 305., -255., C.FREE_MAIN_M_S)                  # enters before 20 s: left out
    rows += _drive('sumo_4', 60., 305., -100., C.FREE_MAIN_M_S)                 # never leaves the area: left out
    area = C.merge_area(sorted(rows))
    free = (C.AREA_MAIN_M + C.AREA_AFTER_M) / C.FREE_MAIN_M_S
    assert len(area['main']) == 2 and len(area['ramp']) == 1
    assert sorted(area['main']) == pytest.approx([free, 2. * free], abs=.6)
    slower = C.AREA_AFTER_M / C.FREE_RAMP_M_S - C.AREA_AFTER_M / C.FREE_MAIN_M_S   # the ramp car after the point
    assert area['delay_s'] == pytest.approx(free + slower, abs=1.5)


def test_a_queue_start_is_a_slow_main_road_car_behind_a_fast_crosser():
    from experiments import live_merge_check as C
    rows = _drive('agent_9', 20., 60., -80., 18., ramp=True)                    # a ramp car of ours crosses fast
    rows += _drive('agent_3', 20., 150., -40., 9.)                              # our main-road car behind it, slow
    rows += _drive('sumo_5', 24., 150., -40., 9.)                               # the next is slow too: no new start
    rows += _drive('sumo_6', 60., 120., -40., 20.)                              # fast again
    rows += _drive('sumo_7', 62., 120., -40., 20.)                              # fast behind fast
    starts = C.queue_starts(sorted(rows))
    assert [(s['car'], s['ours'], s['behind_ramp_car']) for s in starts] == [('agent_3', True, True)]
    assert starts[0]['mph'] == pytest.approx(9. * C.MPH, abs=.1)


def test_the_next_lane_is_timed_apart_and_a_move_left_is_found_with_its_gaps_and_braking():
    from experiments import live_merge_check as C
    rows = []
    for k in range(60):                                    # 6 s; our car moves over at 3 s, 20 m/s throughout
        time = round(30. + k * .1, 1)
        rows.append((time, 'agent_4', C.RIGHT_LANE if k < 30 else C.NEXT_LANE, 100. + 2. * k, 20., 0.))
        rows.append((time, 'sumo_1', C.NEXT_LANE, 135. + 2. * k, 20., 0.))            # 30 m ahead, bumper to bumper
        # the car behind, 25 m back bumper to bumper, brakes at 3.2 m/s^2 for a moment after the move
        rows.append((time, 'sumo_2', C.NEXT_LANE, 70. + 2. * k, 20., -3.2 if 32 <= k < 35 else 0.))
        rows.append((time, 'sumo_3', C.NEXT_LANE, 20. + 2. * k, 20., -5. if k < 10 else 0.))   # further back: not it
    move, = C.moves_left(sorted(rows))
    assert (move['car'], move['time'], move['behind_ours']) == ('agent_4', 33., False)
    assert move['ahead_s'] == pytest.approx(30. / 20.) and move['behind_s'] == pytest.approx(25. / 20.)
    assert move['metres'] == pytest.approx(C.MAIN_M - 160. + C.JUNCTION_M - C.CONFLICT_M)
    assert move['hardest_m_s2'] == 0. and move['behind_hardest_m_s2'] == -3.2
    # a car that enters the area in the next lane is timed as `beside`, and is no part of the delay
    area = C.merge_area(sorted(_drive('sumo_8', 30., 305., -255., C.FREE_MAIN_M_S)
                               + [(r[0], 'sumo_9', r[2].replace('_0', '_1'), *r[3:])
                                  for r in _drive('', 30., 305., -255., C.FREE_MAIN_M_S / 2.)]))
    free = (C.AREA_MAIN_M + C.AREA_AFTER_M) / C.FREE_MAIN_M_S
    assert len(area['main']) == 1 and area['beside'] == pytest.approx([2. * free], abs=.6)
    assert area['delay_s'] == pytest.approx(0., abs=.6)


def test_the_hole_a_lane_change_needs_and_the_holes_found_beside_our_cars():
    from experiments import live_merge_check as C
    from traffic.highway_flow_rl_v03_rewards import required_gap
    # today's rule at equal speeds: the environment's own required gap ahead and behind, and the car between
    assert C.hole_needed(22.5, 1.5) == pytest.approx(2. * required_gap(22.5, 22.5) + C.CAR_M)
    assert C.hole_needed(22.5, 1.5) == pytest.approx(79.75)
    assert C.hole_needed(22.5, 1.) == C.hole_needed(22.5, 1.5)          # at this speed the braking term decides
    assert C.hole_needed(22.5, 1., braking_term=False) == pytest.approx(2. * (2.5 + 22.5) + C.CAR_M)
    assert C.hole_needed(10., 1.5) == pytest.approx(2. * (2.5 + 15.) + C.CAR_M)   # slow: the time gap decides
    place = C.MAIN_M - 200.                                 # 200 m before the lane's end: inside 90 to 300 m
    rows = [(40., 'agent_1', C.RIGHT_LANE, place, 20., 0.), (40., 'sumo_1', C.NEXT_LANE, place + 30., 22., 0.),
            (40., 'sumo_2', C.NEXT_LANE, place - 19., 23., 0.), (40., 'sumo_3', C.NEXT_LANE, place - 60., 21., 0.),
            (40., 'sumo_4', C.RIGHT_LANE, place - 5., 20., 0.),            # not ours
            (40., 'agent_2', C.RIGHT_LANE, C.MAIN_M - 20., 20., 0.),       # ours, too near the merge
            (20., 'agent_1', C.RIGHT_LANE, place, 20., 0.), (20., 'sumo_1', C.NEXT_LANE, place + 30., 22., 0.),
            (20., 'sumo_2', C.NEXT_LANE, place - 19., 23., 0.),            # the warm-up
            (41., 'agent_1', C.RIGHT_LANE, place, 20., 0.), (41., 'sumo_1', C.NEXT_LANE, place + 30., 22., 0.)]
    assert C.next_lane_holes(rows) == [(pytest.approx(30. + 19. - C.CAR_M), 20., 23.)]   # 41 s: no car behind


def test_the_time_gap_mask_drops_the_braking_term_and_nothing_else():
    import types
    from experiments import hivemind_gap_rule as G
    from experiments import live_merge_check as C

    def env(speed, front, rear, last_change=0., internal=False):
        near = lambda gap: None if gap is None else dict(bumper_gap_m=gap, relative_speed_m_s=0.)
        this = types.SimpleNamespace(
            states=dict(a=dict(speed=speed, lane_id='lane')), time=10., last_change=dict(a=last_change),
            graph=types.SimpleNamespace(lanes=dict(lane=dict(internal=internal))))
        context = dict(lane_exists=dict(left=True, right=False), adjacent_context_known=True,
                       neighbors=dict(left=dict(front=near(front), rear=near(rear)),
                                      right=dict(front=None, rear=None)))
        return this, 'a', context

    mask = C._time_gap_mask(1.)
    assert mask(*env(25., 28., 28.)) == [0., 1., 1.]                  # 2.5 m + 1.0 s at 25 m/s is 27.5 m
    assert G.base_mask(1.)(*env(25., 28., 28.)) == [0., 1., 0.]       # the rule's own form at 1.0 s still refuses it
    assert mask(*env(25., 27., 28.)) == [0., 1., 0.] and mask(*env(25., 28., 27.)) == [0., 1., 0.]
    assert mask(*env(25., None, None)) == [0., 1., 1.]
    assert mask(*env(25., 28., 28., last_change=7.)) == [0., 1., 0.]  # the 5 s cool-down is kept
    assert mask(*env(25., 28., 28., internal=True)) == [0., 1., 0.]   # and no change on a junction lane
    assert mask(*env(10., 12.5, 12.5)) == G.base_mask(1.)(*env(10., 12.5, 12.5)) == [0., 1., 1.]


def test_the_la_scene_starts_at_1500_cars_and_24_of_ours_unless_told_otherwise():
    from experiments import live_merge_check, live_traffic_server as S
    assert S.defaults('la') == S.defaults('la-sumo') == (1500, 24)
    assert S.defaults('i110') == (80, 8)
    assert S.defaults('la', 800, None) == (800, 24) and S.defaults('la', None, 0) == (1500, 0)
    # the viewer names the same level (it runs in Isaac's Python and cannot import the server)
    viewer = (Path(__file__).resolve().parents[1] / 'scripts/live_isaac_viewer.py').read_text(encoding='utf-8')
    assert "total, ours = (1500, 24) if args.scene.startswith('la') else (80, 8)" in viewer


def test_the_viewer_finds_the_traffic_python_of_the_checkout_it_runs_in(tmp_path):
    import os
    from scripts import live_isaac_viewer as V
    exe = 'Scripts/python.exe' if os.name == 'nt' else 'bin/python'

    def python(folder):
        path = tmp_path / folder / exe
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('', encoding='utf-8')
        return path

    away = tmp_path / 'maintainer'
    find = lambda environ=None: V.traffic_python(tmp_path, environ or {}, away)
    assert find() == away / '.venv-traffic' / exe                 # nothing found: the maintainer's, as before
    ci = python('.venv')
    assert find() == ci                                           # a clean clone's own environment
    traffic = python('.venv-traffic')
    assert find() == traffic
    named = python('elsewhere')
    (tmp_path / 'hivemind.local.json').write_text(json.dumps(dict(traffic_python='elsewhere/' + exe)),
                                                  encoding='utf-8')
    assert find() == named                                        # the checkout's local settings, relative to it
    assert find(dict(HIVEMIND_TRAFFIC_PYTHON=str(ci))) == ci      # the environment variable first
    assert find(dict(HIVEMIND_TRAFFIC_PYTHON=str(tmp_path / 'missing.exe'))) == named
    assert V.simready_vehicle(tmp_path, away) == away / 'vehicles/sim_ready/americano-i7-ev/v14/assets/vehicle.usda'
    car = tmp_path / 'vehicles/sim_ready/americano-i7-ev/v14/assets/vehicle.usda'
    car.parent.mkdir(parents=True)
    car.write_text('', encoding='utf-8')
    assert V.simready_vehicle(tmp_path, away) == car



def test_human_cars_take_a_model_and_paint_by_their_id(tmp_path):
    """SUMO (human) cars are drawn with the local traffic models when they are prepared, and as the one Sumo
    prototype when they are not (a clean clone has none: they are never in the repository)."""
    from scripts import live_isaac_viewer as V
    away = tmp_path / 'maintainer'
    assert V.traffic_models(tmp_path, away) == []                   # no files: the viewer draws as before
    pack = away / 'vehicles/sim_ready/traffic-pack/v01'
    pack.mkdir(parents=True)
    models = [dict(name='Sedan', file='Sedan.usdc', length_m=4.7, width_m=1.9, height_m=1.4, weight=3,
                   paints=dict(white=[.85, .85, .83], blue=[.02, .08, .4])),
              dict(name='Van', file='Van.usdc', length_m=4.5, width_m=2.2, height_m=2.2, weight=1,
                   paints=dict(white=[.85, .85, .83])),
              dict(name='Gone', file='Gone.usdc', length_m=4., width_m=2., height_m=1.5, paints=dict(black=[0, 0, 0]))]
    (pack / 'manifest.json').write_text(json.dumps(dict(models=models)), encoding='utf-8')
    for name in ('Sedan.usdc', 'Van.usdc'):                         # Gone's file is missing: it is left out
        (pack / name).write_text('', encoding='utf-8')
    humans = V.traffic_models(tmp_path, away)
    assert [(h['name'], h['model'], h['paint']) for h in humans] == [
        ('Human_00', 'Sedan', 'white'), ('Human_01', 'Sedan', 'blue'), ('Human_02', 'Van', 'white')]
    assert [h['weight'] for h in humans] == [1.5, 1.5, 1.]          # a model's share is split over its paints
    cumulative = V.human_cumulative(humans)
    assert cumulative == [1.5, 3., 4.]
    picks = [V.human_pick(f'sumo_{i}', cumulative) for i in range(4000)]
    assert picks == [V.human_pick(f'sumo_{i}', cumulative) for i in range(4000)]      # fixed by the id
    assert set(picks) == {0, 1, 2}
    share = [picks.count(k) / len(picks) for k in range(3)]
    assert all(abs(a - b) < .04 for a, b in zip(share, (.375, .375, .25)))
