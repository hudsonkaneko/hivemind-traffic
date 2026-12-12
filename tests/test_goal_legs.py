"""Travel time to goal (traffic/goal_legs.py, experiments/goal_legs_report.py) on a small network of its own:
a two-lane road that splits into two one-lane branches (right lane -> right branch, left lane -> left branch), each
branch coming back round to the start. Needs SUMO (netconvert and libsumo)."""
from __future__ import annotations

import csv
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from traffic import goal_legs as G  # noqa: E402

NODES = """<nodes>
 <node id="A" x="0" y="0"/><node id="B" x="1000" y="0"/>
 <node id="C" x="1600" y="500"/><node id="D" x="1600" y="-500"/>
</nodes>"""
EDGES = """<edges>
 <edge id="main" from="A" to="B" numLanes="2" speed="30"/>
 <edge id="right" from="B" to="D" numLanes="1" speed="30"/>
 <edge id="left" from="B" to="C" numLanes="1" speed="30"/>
 <edge id="rback" from="D" to="A" numLanes="1" speed="30" shape="1600,-500 800,-900 0,0"/>
 <edge id="lback" from="C" to="A" numLanes="1" speed="20" shape="1600,500 800,900 0,0"/>
</edges>"""
CONNECTIONS = """<connections>
 <connection from="main" to="right" fromLane="0" toLane="0"/>
 <connection from="main" to="left" fromLane="1" toLane="0"/>
 <connection from="right" to="rback" fromLane="0" toLane="0"/>
 <connection from="left" to="lback" fromLane="0" toLane="0"/>
 <connection from="rback" to="main" fromLane="0" toLane="0"/>
 <connection from="lback" to="main" fromLane="0" toLane="1"/>
</connections>"""


def _tools():
    try:
        import libsumo  # noqa: F401
        from traffic.sumo_backend import find_sumo_binary
        sumo = find_sumo_binary()
    except Exception:  # noqa: BLE001
        pytest.skip('SUMO is not installed')
    netconvert = shutil.which('netconvert') or str(Path(sumo).with_name('netconvert'))
    return str(sumo), netconvert


@pytest.fixture(scope='module')
def net(tmp_path_factory):
    sumo, netconvert = _tools()
    d = tmp_path_factory.mktemp('goalnet')
    for name, text in (('n.nod.xml', NODES), ('e.edg.xml', EDGES), ('c.con.xml', CONNECTIONS)):
        (d / name).write_text(text)
    subprocess.run([netconvert, '-n', 'n.nod.xml', '-e', 'e.edg.xml', '-x', 'c.con.xml', '-o', 'net.net.xml',
                    '--no-turnarounds', 'true', '--junctions.limit-turn-speed', '-1'], cwd=d, check=True,
                   capture_output=True)
    return dict(dir=d, net=d / 'net.net.xml', sumo=sumo)


def _run(net, out, cars, seconds, warmup_s=0., no_lane_change=(), min_m=500., max_m=4000., seed=3, on_step=None,
         early=(), lane_router=None):
    import libsumo as traci
    routes = net['dir'] / f'r{len(cars)}.rou.xml'
    lines = ['<routes><vType id="t" speedDev="0" speedFactor="1" maxSpeed="40" accel="2.6" decel="4.5" '
             'sigma="0"/>']
    for k, (car, edge, lane, pos) in enumerate(cars):
        lines.append(f'<vehicle id="{car}" type="t" depart="0" departLane="{lane}" departPos="{pos}" '
                     f'departSpeed="max"><route edges="{edge}"/></vehicle>')
    routes.write_text('\n'.join(lines) + '</routes>')
    traci.start([net['sumo'], '-n', str(net['net']), '-r', str(routes), '--step-length', '.1', '--no-step-log',
                 'true', '--no-warnings', 'true', '--time-to-teleport', '-1', '--seed', str(seed)])
    try:
        traci.simulationStep()
        for car in no_lane_change:
            traci.vehicle.setLaneChangeMode(car, 0)
        roads = G.RoadMap(net['net'])
        starts = {car: (edge, float(pos)) for car, edge, _, pos in cars}
        legs = G.GoalLegs(traci, roads, [c[0] for c in cars], seed, out, starts=starts, warmup_s=warmup_s,
                          min_m=min_m, max_m=max_m, early=early, lane_router=lane_router)
        while traci.simulation.getTime() < seconds:
            legs.tick(traci.simulation.getTime(), G.read_states(traci))
            if on_step is not None:
                on_step(traci, legs)
            traci.simulationStep()
        return legs, legs.close(traci.simulation.getTime())
    finally:
        traci.close()


def _rows(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def test_route_fastest_and_shortest(net):
    roads = G.RoadMap(net['net'])
    ways, metres, secs = roads.route('main', 100., 'main', 900.)
    assert ways == ['main'] and metres == pytest.approx(800.) and secs == pytest.approx(800. / 30.)
    # behind the start on the same way: round a loop. The right loop is longer but faster (30 vs 20 m/s)
    ways_t, m_t, s_t = roads.route('main', 900., 'main', 100.)
    assert ways_t[0] == 'main' and ways_t[-1] == 'main' and len(ways_t) == 4
    alt_m = roads.length['main'] - 900. + roads.length['left'] + roads.length['lback'] + 100.
    alt_s = (roads.length['main'] - 900.) / 30. + roads.length['left'] / 30. + roads.length['lback'] / 20. + 100. / 30.
    assert ways_t[1] == ('right' if s_t <= alt_s else 'left')
    assert s_t <= alt_s + 1e-6
    assert m_t == pytest.approx(sum(roads.length[w] for w in ways_t[1:-1]) + roads.length['main'] - 900. + 100.,
                                abs=30.)  # plus the junction lanes


def test_goal_sequence_is_fixed_by_seed_car_and_leg(net):
    roads = G.RoadMap(net['net'])
    a = G.GoalSequence(roads, 7, 'car1', 'main', 10., min_m=500., max_m=4000.)
    b = G.GoalSequence(roads, 7, 'car1', 'main', 10., min_m=500., max_m=4000.)
    first = [a[k] for k in range(6)]
    assert [b[5], b[2]] == [first[5], first[2]]          # same goals whatever order they are asked for in
    other = [G.GoalSequence(roads, 8, 'car1', 'main', 10., min_m=500., max_m=4000.)[k] for k in range(6)]
    assert other != first
    origin = ('main', 10.)
    for g in first:
        _, metres, _ = roads.route(*origin, g.edge, g.pos)
        assert 500. <= metres <= 4000.
        assert G.EDGE_MARGIN_M <= g.pos <= roads.length[g.edge] - G.EDGE_MARGIN_M
        origin = (g.edge, g.pos)


def test_counting_rule():
    assert G.counts(10., 100., 1000., warmup_s=120.) == (False, 'warmup')
    assert G.counts(200., 300., 1000., warmup_s=120.) == (False, 'late_start')     # 200 + 900 > 1000
    assert G.counts(200., 250., 1000., warmup_s=120.) == (True, '')


def test_lone_car_travel_time_index_is_one(net, tmp_path):
    """Calibration: a lone car on an empty network drives every leg at its free-flow time."""
    _, summary = _run(net, tmp_path, [('solo', 'main', 0, 50.)], 900.)
    legs = [r for r in _rows(tmp_path / 'legs.csv') if r['status'] == 'arrived']
    assert len(legs) >= 5
    for r in legs:
        assert float(r['tti']) == pytest.approx(1., abs=.01), r
        assert int(r['missed_splits']) == 0
    # each leg starts where the last ended, the goals are the pre-drawn sequence
    goals = __import__('json').loads((tmp_path / 'goals.json').read_text())['solo']
    for r, g in zip(legs, goals):
        assert [r['goal_edge'], float(r['goal_pos'])] == g
    cars = _rows(tmp_path / 'cars.csv')
    assert float(cars[0]['lost_s']) < .01 * float(cars[0]['time_s'])
    assert summary['unfinished_counted'] + summary['arrived_counted'] == summary['counted']


def test_missed_split_is_rerouted_and_counted(net, tmp_path):
    """A car that cannot change lane stands at the end of the wrong lane, is routed round to the same goal, arrives,
    and the detour is delay."""
    def free_after_miss(traci, legs):           # lane changes allowed again once the first split is missed
        if legs.stats['missed_splits'] and not getattr(legs, 'freed', False):
            traci.vehicle.setLaneChangeMode('stuck', 1621)
            legs.freed = True
    legs, _ = _run(net, tmp_path, [('stuck', 'main', 0, 20.)], 700., no_lane_change=('stuck',),
                   on_step=free_after_miss)
    rows = _rows(tmp_path / 'legs.csv')
    missed = [r for r in rows if int(r['missed_splits'])]
    # whether a leg needs the left branch depends on its goal; the seed's goals include one that does
    assert missed, rows
    r = missed[0]
    assert r['status'] == 'arrived' and float(r['delay_s']) > 10. and int(r['reroutes']) >= 1


def test_unfinished_legs_are_kept(net, tmp_path):
    _, summary = _run(net, tmp_path, [('a', 'main', 0, 50.), ('b', 'main', 1, 400.)], 120., warmup_s=0.,
                      min_m=3000., max_m=4000.)
    rows = _rows(tmp_path / 'legs.csv')
    assert {r['car'] for r in rows} == {'a', 'b'}
    assert all(r['status'] == 'unfinished' for r in rows if float(r['end_t']) >= 119.)
    assert summary['legs'] == len(rows)


def test_paired_report_a_a_is_zero(net, tmp_path):
    from experiments import goal_legs_report as R
    for name in ('on', 'off'):
        _run(net, tmp_path / name / 'seed-3', [('a', 'main', 0, 50.), ('b', 'main', 1, 400.)], 600.,
             warmup_s=60.)
    report = R.paired([tmp_path / 'on' / 'seed-3'], [tmp_path / 'off' / 'seed-3'])
    seed = report['seeds'][0]
    assert seed['paired_legs'] > 0
    assert seed['diff']['delay_median_s'] == pytest.approx(0.)
    assert seed['diff']['total_lost_s_all_cars'] == pytest.approx(0.)


def test_lane_following_driver_misses_are_replanned(net, tmp_path):
    """A car whose driver takes the way its lane leads to (as the sandbox's policy cars do): its SUMO route follows
    its lane, a way off its goal route is a missed split, and it is routed back to the same goal and arrives."""
    import libsumo as traci
    roads = G.RoadMap(net['net'])

    def along_lane(car, lane_id, plan):
        lane_id = lane_id or traci.vehicle.getLaneID(car)
        ways, lane = [lane_id.rsplit('_', 1)[0]], lane_id
        for want in plan[1:]:
            leads = sorted(roads.leads_to(lane))
            nxt = want if want in leads else leads[0]
            ways.append(nxt)
            lane = f'{nxt}_0'                     # every way after a split has one lane here
            if nxt != want:
                break
        return ways + roads.tail(ways[-1], __import__('random').Random(0), 3)

    # it never changes lane, so a goal past the left branch is missed every lap: the leg stays open, its delay
    # so far kept as a lower bound
    _, summary = _run(net, tmp_path, [('lf', 'main', 0, 20.)], 700., no_lane_change=('lf',), early=('lf',),
                      lane_router=along_lane)
    rows = _rows(tmp_path / 'legs.csv')
    missed = [r for r in rows if int(r['missed_splits'])]
    assert missed and summary['reroute_failures'] == 0
    r = missed[0]
    assert int(r['reroutes']) == int(r['missed_splits'])
    assert r['route'].split()[0] == 'right' and r['route'].split()[-2:] == ['left', 'lback']   # round to the goal
    assert r['status'] == 'unfinished' and float(r['travel_s']) > 0.
    assert all(int(x['missed_splits']) == 0 for x in rows if x['goal_edge'] != 'lback' and x['status'] == 'arrived')


def test_transitions_limit_routes_and_goal_ways(net):
    """With only some way-to-way steps allowed (a lane-following driver kept off some lanes), routes use only those
    and goals lie only on ways that can all reach each other by them."""
    full = G.RoadMap(net['net'])
    steps = {(e, n) for e, nxt in full.after.items() for n in nxt} - {('main', 'left')}
    roads = G.RoadMap(net['net'], transitions=steps)
    assert roads.goal_edges == ['main', 'rback', 'right']
    seq = G.GoalSequence(roads, 1, 'c', 'main', 10., min_m=500., max_m=4000.)
    assert all(seq[k].edge in roads.goal_edges for k in range(10))
    with pytest.raises(ValueError):
        roads.route('main', 10., 'lback', 100.)


def test_goals_leave_notice_for_lane_changes(net):
    """A goal's route gives the car room for the lane changes at its first split, and no goal sits so near the end
    of a splitting way that the next one could not."""
    roads = G.RoadMap(net['net'])
    room, lanes = roads.notice(['main', 'left', 'lback'], 900.)
    assert lanes == 1 and room == pytest.approx(roads.length['main'] - 900.)
    assert roads.notice(['right', 'rback'], 10.) == (math.inf, 0)
    ahead, lanes = roads.room_ahead('rback', 100.)          # rback -> main, which splits
    assert lanes == 1 and ahead == pytest.approx(roads.length['rback'] - 100. + roads.after['rback']['main'][0]
                                                 + roads.length['main'])

    def violations(notice, seed):
        seq = G.GoalSequence(roads, seed, 'c', 'rback', 100., min_m=500., max_m=4000., notice=notice)
        origin, bad = ('rback', 100.), 0
        for k in range(20):
            g = seq[k]
            ways, _, _ = roads.route(*origin, g.edge, g.pos)
            room, lanes = roads.notice(ways, origin[1])
            ahead, ahead_lanes = roads.room_ahead(g.edge, g.pos)
            bad += room < 100. + 250. * lanes or ahead < 100. + 250. * ahead_lanes
            origin = (g.edge, g.pos)
        return bad, seq
    without = sum(violations(None, seed)[0] for seed in range(1, 11))
    assert without > 0                                   # the rule has something to do on this road
    for seed in range(1, 11):
        bad, seq = violations((100., 250.), seed)
        assert bad == 0 and seq.fallbacks == 0
