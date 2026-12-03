"""Cooperative planner, phase 0: the forward model (traffic/hivemind_predict.py) and its offline check
(experiments/hivemind_predict_check.py). No SUMO.

The scenes are small and made by hand: a free car, a follower closing on a slower car, a car with a plan, a car
injected ahead, a slower car in the lane to the left, a yield line. The lane paths are tested on the I-110 network
kept in the repository, against the driver's own lane map (`traffic.i110_policy_interface.LaneGraph.distances`,
what `_distances` returns). The check is run end to end on two episodes written by the forward model itself, so
what is tested there is the reading, the travelled metres, the paths and the report, not the model."""
import hashlib
import json
from pathlib import Path

import pytest

from experiments import hivemind_predict_check as C
from traffic import hivemind_predict as P

ROOT = Path(__file__).resolve().parents[1]
NET = ROOT / 'documentation/evidence/i110-merge-blocking-v01/network-v02.net.xml'
MAIN = ['sb0', 'sb1', 'sb2', 'sb3', 'sb4', 'sb5']
RAMP = ['mlk_on', 'sb2', 'sb3', 'sb4', 'sb5']
THROUGH = 29.1                              # the ramp roads' through-lane limit in the saved networks, m/s
BALANCED = .97 * 26.8224                    # a balanced car's desired speed there


def car(name, pos, speed, lane='a', limit=THROUGH, **more):
    return dict(id=name, ours=0, lane=lane, pos=pos, speed=speed, length=4.8, path=[(lane, -pos, 5000., limit)], **more)


def steady(speed, seconds=120.):
    return [(0., 0., speed), (seconds, speed * seconds, speed)]


# --------------------------------------------------------------------------- the numbers

def test_the_numbers_are_the_ones_the_code_gives_sumo():
    from traffic import highway_v05_demand as demand
    from traffic import v15_rule_expert as v3
    for name, profile in demand.PROFILES.items():
        assert P.PROFILES[name] == dict(accel=profile['accel'], decel=profile['decel'], tau=profile['tau'],
                                        speed_factor=profile['speedFactor'])
    assert (P.COMMON['min_gap'], P.COMMON['max_speed'], P.LENGTH) == (demand.MIN_GAP, demand.CAP, demand.LENGTH)
    assert P.COMMON['range_m'] == v3.SETTINGS['idm_range_m']
    s = v3.SETTINGS
    assert (P.NOMINAL['accel'], P.NOMINAL['decel'], P.NOMINAL['tau'], P.NOMINAL['min_gap']) == (
        s['background_accel_m_s2'], s['background_decel_m_s2'], s['background_tau_s'], s['background_min_gap_m'])
    assert P.INNER_S == v3.DT and P.COMMON['no_pass_right_m_s'] == pytest.approx(60. / 3.6)
    assert P.COMMON['junction'] is False and P.COMMON['wait_at_yield'] is False


def test_idm_is_the_experts_formula_for_a_background_car():
    from traffic import v15_rule_expert as v3
    for speed, leader, gap in ((20., 15., 30.), (10., 12., 8.), (25., 25., 60.)):
        expert = v3.background_response(speed, leader, gap, 26.)
        assert P.idm(speed, 26., gap, leader) == pytest.approx(max(-9., expert))
    assert P.idm(26., 26., None, 0.) == pytest.approx(0.) and P.idm(0., 26., None, 0.) == pytest.approx(2.)
    assert P.idm(25., 26., .5, 0.) == -9.                       # never below the type's emergency deceleration
    assert P.desired_speed(THROUGH) == pytest.approx(BALANCED) and P.desired_speed(20.1) == pytest.approx(.97 * 20.1)


def test_the_band_family():
    cautious, eager = P.widened(1.)
    assert {k: cautious[k] for k in P.PROFILES['native_cautious']} == P.PROFILES['native_cautious']
    assert {k: eager[k] for k in P.PROFILES['native_attentive']} == P.PROFILES['native_attentive']
    assert cautious['wait_at_yield'] and not eager['wait_at_yield'] and not P.widened(1., False)[0]['wait_at_yield']
    cautious, eager = P.widened(2.)
    assert (cautious['tau'], cautious['accel'], cautious['speed_factor']) == pytest.approx((2.25, 1.2, .91))
    assert (eager['tau'], eager['accel'], eager['speed_factor']) == pytest.approx((1.25, 2.4, 1.03))
    with pytest.raises(ValueError):
        P.widened(5.)                                           # no acceleration left
    assert P.BAND == dict(zip(('cautious', 'eager'), P.widened(P.BAND_K)), nominal=P.NOMINAL)
    assert P.reach_m(10.) == pytest.approx(26.8224 * 10. + 200.)


# --------------------------------------------------------------------------- the forward model on small scenes

def test_a_free_car_reaches_its_desired_speed_and_no_more():
    run = P.rollout([car('x', 0., 10.)], P.NOMINAL, horizon_s=120.)
    speeds = run['x']['v']
    assert len(speeds) == 241 and len(P.rollout([car('x', 0., 10.)], P.NOMINAL)['x']['m']) == 21
    assert all(later >= earlier for earlier, later in zip(speeds, speeds[1:]))
    assert speeds[-1] == pytest.approx(BALANCED, abs=.01) and max(speeds) <= BALANCED
    slow = P.rollout([car('x', 0., 10., limit=20.1)], P.NOMINAL, horizon_s=120.)
    assert slow['x']['v'][-1] == pytest.approx(.97 * 20.1, abs=.01)
    eager = P.rollout([car('x', 0., 10.)], P.settings('native_attentive'), horizon_s=120.)
    assert eager['x']['v'][-1] == pytest.approx(26.8224, abs=.01)        # the type's top speed, not the lane's limit
    assert run['x']['m'][2] == pytest.approx(sum(.1 * v for v in _inner_speeds(10., 10)))      # speed first, then place


def _inner_speeds(speed, steps):
    out = []
    for _ in range(steps):
        speed = speed + P.idm(speed, BALANCED, None, 0.) * .1
        out.append(speed)
    return out


def test_a_follower_closing_on_a_slower_car_slows_and_never_drives_through_it():
    info = {}
    run = P.rollout([car('f', 0., 25.), car('l', 60., 10.)], P.NOMINAL, horizon_s=60., plans={'l': steady(10.)},
                    info=info)
    gaps = [60. + ahead - 4.8 - behind for ahead, behind in zip(run['l']['m'], run['f']['m'])]
    assert min(gaps) > 0. and info['held'] == dict(f=0, l=0)
    assert min(run['f']['a_min']) < -1. and run['f']['v'][-1] == pytest.approx(10., abs=.2)
    assert gaps[-1] == pytest.approx(2.5 + 10. * 1.75, abs=1.)             # the balanced driver's own gap at 10 m/s
    assert run['l']['m'][-1] == pytest.approx(600.) and run['l']['v'][-1] == 10.


def test_the_guard_holds_a_car_that_cannot_stop_behind_the_one_ahead():
    info = {}
    run = P.rollout([car('f', 0., 25.), car('l', 30., 0.)], P.NOMINAL, horizon_s=10., plans={'l': [(0., 0., 0.)]},
                    info=info)
    assert all(30. - 4.8 - metres >= -1e-6 for metres in run['f']['m']) and info['held']['f'] > 0
    assert run['f']['v'][-1] == 0. and run['l']['m'] == [0.] * 21
    assert min(run['f']['a_min'][1:3]) == pytest.approx(-9.)               # the emergency deceleration, no harder


def test_constant_keeps_every_speed():
    run = P.rollout([car('f', 0., 25.), car('l', 30., 10.)], 'constant')
    assert run['f']['m'] == pytest.approx([25. * .5 * k for k in range(21)]) and set(run['f']['v']) == {25.}
    assert run['l']['m'][-1] == pytest.approx(100.) and run['f']['a_min'] == [0.] * 21


def test_a_car_with_a_plan_follows_it_and_the_car_behind_sees_it_there():
    stop = [(0., 0.), (2., 20.), (60., 20.)]                    # 10 m/s for 2 s, then standing
    run = P.rollout([car('f', 0., 20.), car('l', 80., 10.)], P.NOMINAL, horizon_s=60., plans={'l': stop})
    assert run['l']['m'][:5] == pytest.approx([0., 5., 10., 15., 20.]) and run['l']['m'][-1] == pytest.approx(20.)
    assert run['l']['v'][2] == pytest.approx(10.) and run['l']['v'][-1] == 0.
    assert all(80. + ahead - 4.8 - behind > 0. for ahead, behind in zip(run['l']['m'], run['f']['m']))
    assert run['f']['v'][-1] < .05 and run['f']['m'][-1] == pytest.approx(80. + 20. - 4.8 - 2.5, abs=.5)
    # with speeds at its points the plan's speed is theirs, and it keeps the last one afterwards
    run = P.rollout([car('l', 0., 10.)], P.NOMINAL, plans={'l': [(0., 0., 10.), (1., 12., 14.)]})
    assert run['l']['v'][1] == pytest.approx(12.) and run['l']['v'][2] == pytest.approx(14.)
    assert run['l']['m'][-1] == pytest.approx(12. + 14. * 9.)
    # a plan of one point has no speed of its own: the car keeps the speed it has
    assert P.rollout([car('l', 0., 10.)], P.NOMINAL, plans={'l': [(0., 0.)]})['l']['m'][-1] == pytest.approx(100.)
    # a plan also drives the car under the constant model
    assert P.rollout([car('l', 0., 10.)], 'constant', plans={'l': steady(4.)})['l']['m'][-1] == pytest.approx(40.)


def test_an_injected_car_makes_the_car_behind_brake_from_the_moment_it_is_there():
    behind = [car('b', 0., 20.)]
    merging = dict(id='in', t=2., lane='a', pos=70., speed=12., length=4.8, path=[('a', -70., 5000., THROUGH)],
                   plan=[(2., 0., 12.), (12., 120., 12.)])
    alone, info = P.rollout(behind, P.NOMINAL), {}
    run = P.rollout(behind, P.NOMINAL, extra=[merging], info=info)
    assert run['b']['m'][:5] == alone['b']['m'][:5]                         # nothing changes before it enters
    assert run['b']['m'][-1] < alone['b']['m'][-1] - 10. and min(run['b']['a_min'][5:]) < -2.
    assert min(alone['b']['a_min'][1:]) > 0.
    assert run['in']['m'][:4] == [None] * 4 and run['in']['v'][:4] == [None] * 4
    assert run['in']['m'][4] == 0. and run['in']['v'][4] == 12. and run['in']['m'][-1] == pytest.approx(96.)
    assert all(70. + ahead - 4.8 - back >= -1e-6 for ahead, back in zip(run['in']['m'][4:], run['b']['m'][4:]))
    # without a plan the injected car is driven by the model from where it enters
    free = P.rollout(behind, P.NOMINAL, extra=[{k: v for k, v in merging.items() if k != 'plan'}])
    assert free['in']['m'][4] == 0. and free['in']['v'][-1] > 12. and free['b']['m'][-1] < alone['b']['m'][-1]
    with pytest.raises(ValueError):
        P.rollout(behind, P.NOMINAL, extra=[dict(merging, id='b')])


def test_a_lane_change_is_a_path_that_leaves_one_lane_for_the_one_beside_it():
    # a car of ours 100 m ahead in lane r leaves it 45 m further on for lane l, where a faster car comes up behind
    changer = dict(id='c', ours=1, lane='r', pos=100., speed=15., length=4.8,
                   path=[('r', -100., 145., THROUGH), ('l', -100., 5000., THROUGH)])
    behind = dict(id='b', ours=0, lane='l', pos=0., speed=25., length=4.8, path=[('l', -0., 5000., THROUGH)])
    run = P.rollout([behind, changer], P.NOMINAL, plans={'c': steady(15.)})
    assert run['c']['m'][6] == pytest.approx(45.)                           # 3 s at 15 m/s: it is in lane l from here
    assert min(run['b']['a_min'][1:7]) > 0. and min(run['b']['a_min'][7:]) < -2.
    assert all(100. + ahead - 4.8 - back > 0. for ahead, back in zip(run['c']['m'], run['b']['m']))
    alone = P.rollout([behind], P.NOMINAL)
    assert run['b']['m'][:7] == alone['b']['m'][:7] and run['b']['m'][-1] < alone['b']['m'][-1] - 10.


def test_a_car_does_not_pass_a_slower_car_in_the_lane_to_its_left_above_60_km_h():
    left = [('l', 0., 5000., THROUGH)]
    slow = dict(id='s', ours=1, lane='l', pos=40., speed=20., length=4.8, path=[('l', -40., 5000., THROUGH)])
    plans = {'s': steady(20.)}
    held = P.rollout([car('a', 0., 25., lane='r', left=left), slow], P.NOMINAL, horizon_s=30., plans=plans)
    free = P.rollout([car('a', 0., 25., lane='r'), slow], P.NOMINAL, horizon_s=30., plans=plans)
    assert all(mine <= 40. + other for mine, other in zip(held['a']['m'], held['s']['m']))     # never past its front
    assert held['a']['v'][-1] == pytest.approx(20., abs=.01) and min(held['a']['v']) >= 20. - 1e-9
    assert min(held['a']['a_min']) >= -4.5 - 1e-9                         # no harder than the type's deceleration
    assert free['a']['m'][-1] > 40. + free['s']['m'][-1] and free['a']['v'][-1] > 25.
    off = dict(P.NOMINAL, no_pass_right_m_s=None)
    assert P.rollout([car('a', 0., 25., lane='r', left=left), slow], off, horizon_s=30., plans=plans) == free
    # under 60 km/h SUMO calls the road congested and the rule does not apply
    crawl = dict(slow, speed=8.)
    below = [P.rollout([car('a', 0., 14., lane='r', limit=15., **more), crawl], P.NOMINAL, horizon_s=30.,
                       plans={'s': steady(8.)}) for more in (dict(left=[('l', 0., 5000., 15.)]), {})]
    assert below[0] == below[1] and below[0]['a']['m'][-1] > 40. + below[0]['s']['m'][-1]
    # a faster car in the left lane holds nobody back
    fast = dict(slow, speed=26.8)
    assert P.rollout([car('a', 0., 25., lane='r', left=left), fast], P.NOMINAL, plans={'s': steady(26.8)})['a'] == \
        P.rollout([car('a', 0., 25., lane='r'), fast], P.NOMINAL, plans={'s': steady(26.8)})['a']


def test_the_cautious_run_waits_at_a_yield_line_and_the_others_do_not():
    cautious, eager = P.widened(P.BAND_K)
    ramp = car('y', 0., 15., limit=20.1, yields=[100.])
    waits = P.rollout([ramp], cautious, horizon_s=30.)
    assert max(waits['y']['m']) < 100. and waits['y']['m'][-1] > 95. and waits['y']['v'][-1] < .05
    assert P.rollout([ramp], P.NOMINAL, horizon_s=30.)['y']['m'][-1] > 300.
    assert P.rollout([ramp], eager, horizon_s=30.)['y']['m'][-1] > 300.
    band = P.band([ramp], horizon_s=30.)['y']
    assert band['lo'][-1] < 100. < band['mid'][-1] <= band['hi'][-1]
    # a line the car cannot stop for, or one already behind it, does not hold it
    late = P.rollout([car('y', 0., 20., limit=20.1, yields=[-3., 5.])], cautious, horizon_s=30.)
    assert late['y']['m'][-1] > 200.
    assert P.rollout([car('y', 0., 15., limit=20.1)], cautious)['y']['m'][-1] > 100.        # no line given: no wait


def test_the_band_is_the_lowest_the_nominal_and_the_highest_of_three_runs():
    cars = [car('f', 0., 18.), car('l', 70., 15.), car('free', 500., 12.)]
    band = P.band(cars)
    runs = [P.rollout(cars, P.BAND[name]) for name in ('cautious', 'nominal', 'eager')]
    for name in ('f', 'l', 'free'):
        assert band[name]['mid'] == runs[1][name]['m'] and len(band[name]['lo']) == 21
        for k in range(21):
            values = [run[name]['m'][k] for run in runs]
            assert band[name]['lo'][k] == min(values) and band[name]['hi'][k] == max(values)
            assert band[name]['lo'][k] <= band[name]['mid'][k] <= band[name]['hi'][k]
    assert band['free']['lo'][-1] < band['free']['mid'][-1] < band['free']['hi'][-1]
    wide = P.band(cars, dict(zip(('cautious', 'eager'), P.widened(3.)), nominal=P.NOMINAL))
    assert wide['free']['hi'][-1] - wide['free']['lo'][-1] > band['free']['hi'][-1] - band['free']['lo'][-1]
    merging = dict(id='in', t=1., lane='a', pos=30., speed=10., length=4.8, path=[('a', -30., 5000., THROUGH)])
    injected = P.band(cars, extra=[merging])
    assert injected['in']['lo'][:2] == [None, None] and injected['in']['lo'][2] == 0.
    assert injected['f']['hi'][-1] < band['f']['lo'][-1]


def test_a_car_at_the_end_of_its_route_leads_nobody():
    ahead = dict(id='l', ours=0, lane='a', pos=90., speed=5., length=4.8, path=[('a', -90., 100., THROUGH)])
    behind = dict(id='f', ours=0, lane='a', pos=0., speed=20., length=4.8, path=[('a', -0., 100., THROUGH)])
    stays = P.rollout([behind, ahead], P.NOMINAL, plans={'l': steady(5.)})
    leaves = P.rollout([behind, dict(ahead, exits=True)], P.NOMINAL, plans={'l': steady(5.)})
    assert leaves['f']['m'][-1] > stays['f']['m'][-1] + 50. and leaves['l']['m'] == stays['l']['m']
    assert leaves['f']['m'][:4] == stays['f']['m'][:4]                       # the same until the car ahead has left


def test_the_junction_option_takes_a_car_on_an_internal_lane_for_a_leader():
    stream = dict(id='a', ours=0, lane='in', pos=40., speed=20., length=4.8,
                  path=[('in', -40., 100., THROUGH), ('out', 60., 5000., THROUGH)])
    ramp = dict(id='b', ours=1, lane=':j_0', pos=10., speed=8., length=4.8,
                path=[(':j_0', -10., 30., 20.), ('out', 20., 5000., THROUGH)])
    plain = P.rollout([stream, ramp], P.NOMINAL, plans={'b': steady(8.)})
    early = P.rollout([stream, ramp], dict(P.NOMINAL, junction=True), plans={'b': steady(8.)})
    assert plain['a']['a_min'][1] > 0. > early['a']['a_min'][1] and early['a']['m'][4] < plain['a']['m'][4]


def test_what_a_rollout_refuses():
    with pytest.raises(ValueError):
        P.rollout([dict(car('x', 0., 10.), lane='b')], P.NOMINAL)             # the path starts on another lane
    with pytest.raises(ValueError):
        P.rollout([dict(car('x', 0., 10.), path=[('a', 5., 100., 30.)])], P.NOMINAL)     # it starts ahead of the car
    with pytest.raises(ValueError):
        P.rollout([car('x', 0., 10.)], P.NOMINAL, horizon_s=1., step_s=.3)
    with pytest.raises(ValueError):
        P.rollout([car('x', 0., 10.)], dict(accel=2.))
    with pytest.raises(ValueError):
        P.rollout([car('x', 0., 10.), car('x', 50., 10.)], P.NOMINAL)


# --------------------------------------------------------------------------- lane paths on the I-110 network

@pytest.fixture(scope='module')
def net():
    pytest.importorskip('sumolib')
    return P.paths_from_net(NET)


def test_the_network_table(net):
    assert net.length['sb1_0'] == 223.21 and net.limit['sb1_0'] == 26.82 and net.limit['mlk_on_0'] == 13.41
    assert net.length[':n2_5_0'] == 2. and ':n2_5_0' in net.internal and 'sb2_0' not in net.internal
    assert net.next['mlk_on_0'] == [':n2_5_0'] and net.next[':n2_5_0'] == ['sb2_0']
    assert sorted(net.next['sb2_0']) == [':n3_0_0', ':n3_1_0'] and net.next['sb3_0'] == []
    assert net.minor == {('mlk_on_0', ':n2_5_0')} and net.yield_lanes == {'mlk_on_0', ':n2_5_0'}
    assert net.left['sb1_0'] == 'sb1_1' and net.left['sb1_4'] is None and net.left['mlk_on_0'] is None
    assert net.left[':n2_0_0'] == ':n2_0_1' and net.out_of(':n2_5_0') == 'sb2_0' and net.out_of('sb2_0') == 'sb2_0'


def test_a_path_follows_the_route_in_the_cars_own_lane(net):
    info = P.path_info(net, 'sb0_1', 10., MAIN)
    assert [lane for lane, _, _, _ in info['path']] == [
        'sb0_1', ':n1_0_1', 'sb1_2', ':n2_0_2', 'sb2_2', ':n3_1_2', 'sb3_2', ':n4_0_1', 'sb4_1', ':n5_0_1', 'sb5_1']
    assert info['end'] == 'route' and info['yields'] == []
    starts = [start for _, start, _, _ in info['path']]
    assert starts[0] == -10. and starts[1] == pytest.approx(53.99 - 10.) and starts[2] == pytest.approx(55.99 - 10.)
    for (_, start, length, _), (_, after, _, _) in zip(info['path'], info['path'][1:]):
        assert after == pytest.approx(start + length)
    assert info['path'][2][2:] == (223.21, 26.82)
    assert P.path_for(net, 'sb0_1', 10., MAIN) == info['path']
    assert P.path_for(net, 'sb0_1', 10., MAIN[1:]) == info['path']           # the edge it is on may be left out
    assert P.path_for(net, 'sb0_1', 10., [lane for lane, _, _, _ in info['path']]) == info['path']   # lanes or edges
    short = P.path_info(net, 'sb0_1', 10., MAIN, reach_m=100.)
    assert short['end'] == 'reach' and [lane for lane, _, _, _ in short['path']] == ['sb0_1', ':n1_0_1', 'sb1_2']
    assert P.path_for(net, 'sb1_2', 5., []) == [('sb1_2', -5., 223.21, 26.82)]


def test_a_ramp_path_has_its_yield_line_and_a_lane_that_ends_is_a_dead_end(net):
    info = P.path_info(net, 'mlk_on_0', 100., RAMP)
    assert [lane for lane, _, _, _ in info['path']] == ['mlk_on_0', ':n2_5_0', 'sb2_0', ':n3_1_0', 'sb3_0']
    assert info['end'] == 'dead_end' and info['yields'] == [pytest.approx(296.89 - 100.)]
    on_junction = P.path_info(net, ':n2_5_0', 1., RAMP)
    assert [lane for lane, _, _, _ in on_junction['path']][:2] == [':n2_5_0', 'sb2_0'] and on_junction['yields'] == []
    assert on_junction['path'][0][1] == -1. and on_junction['path'][1][1] == pytest.approx(1.)
    assert P.path_info(net, 'sb3_0', 20., MAIN)['end'] == 'dead_end'
    assert P.path_info(net, 'sb3_1', 20., MAIN)['end'] == 'route'
    off = P.path_info(net, 'sb2_0', 20., ['sb0', 'sb1', 'sb2', 'vernon_off'])
    assert [lane for lane, _, _, _ in off['path']] == ['sb2_0', ':n3_0_0', 'vernon_off_0'] and off['end'] == 'route'
    with pytest.raises(ValueError):
        P.path_for(net, 'nowhere_0', 0., MAIN)
    with pytest.raises(ValueError):
        P.path_for(net, 'sb1_0', 0., ['sb1', 'nowhere'])


def test_a_path_is_what_the_drivers_lane_map_gives(net):
    """`RuleExpert._distances(env, vid)` is `env.graph.distances(lane, position, route)`: the same lanes at the
    same distances, whether the path is asked for with the route or with that map's lanes in order."""
    from traffic.i110_policy_interface import LaneGraph
    graph = LaneGraph(NET)
    for lane, position, route in (('sb0_1', 10., MAIN), ('sb1_3', 150., MAIN), ('mlk_on_0', 100., RAMP),
                                  (':n2_5_0', 1., RAMP), ('sb1_0', 30., MAIN), ('sb3_0', 20., MAIN)):
        ahead = graph.distances(lane, position, route)
        path = P.path_for(net, lane, position, route)
        assert {name: start for name, start, _, _ in path} == pytest.approx(ahead)
        assert P.path_for(net, lane, position, sorted(ahead, key=ahead.get)) == path
        for name, _, length, limit in path:
            assert length == graph.lanes[name]['length'] and limit == net.limit[name]


def test_the_lanes_to_the_left_of_a_path(net):
    path = P.path_for(net, 'sb1_3', 150., MAIN)
    left = P.left_path(net, path)
    assert [lane for lane, _, _, _ in left][:3] == ['sb1_4', ':n2_0_4', 'sb2_4']
    assert [start for _, start, _, _ in left][:3] == [start for _, start, _, _ in path][:3]
    assert P.left_path(net, P.path_for(net, 'sb1_4', 150., MAIN)) == []
    assert P.left_path(net, P.path_for(net, 'mlk_on_0', 100., RAMP))[0][0] == 'sb2_1'      # none beside the ramp


# --------------------------------------------------------------------------- the offline check

def test_the_checks_arithmetic():
    assert C.rank(list(range(1, 11)), .9) == 9 and C.rank(list(range(1, 11)), .5) == 5 and C.rank([7.], .9) == 7.
    assert C.summary([-1., 2., -3., 4.]) == dict(n=4, median=2., p90=4., max=4., bias=-1.)
    assert C.summary([]) == dict(n=0, median=None, p90=None, max=None, bias=None)
    assert C.tolerance_m(3.) == pytest.approx(.01 + .0005 * 3.)
    assert C.road('v12-val-la-nb-pasadena-model-merge-12of16-medium') == 'pasadena'
    assert C.road('v12-val-la-sb-adams-model-merge-16of16-medium') == 'adams'
    assert C.road('v05-validation-i110-merge-16of16') == 'i110'
    sample = dict(truth={3.: 50.}, band={1.5: {3.: ((49., 51.), (50.5, 52.), (49.995, 51.))}})
    assert C.held(sample, 1.5, 3.) and not C.held(sample, 1.5, 3., kind=1) and C.held(sample, 1.5, 3., kind=2)
    assert C.cover([sample, dict(sample, truth={})], 1.5, 3., kind=1) == dict(n=1, held=0, share=0.)
    assert C.held(dict(sample, truth={3.: 51.011}), 1.5, 3.) and not C.held(dict(sample, truth={3.: 51.012}), 1.5, 3.)


def test_travelled_metres_between_two_lines(net):
    assert C.metres_between(net, 'sb1_2', 10., 'sb1_2', 22.5) == 12.5
    assert C.metres_between(net, 'sb1_2', 10., 'sb1_3', 22.5) == 12.5                   # a lane change
    assert C.metres_between(net, 'sb1_2', 220., ':n2_0_2', 1.) == pytest.approx(3.21 + 1.)
    assert C.metres_between(net, 'sb1_2', 220., 'sb2_2', 5.) == pytest.approx(3.21 + 2. + 5.)     # over a 2 m lane
    assert C.metres_between(net, 'sb1_2', 220., 'sb2_3', 5.) == pytest.approx(3.21 + 2. + 5.)     # and a lane change
    assert C.metres_between(net, 'mlk_on_0', 290., 'sb2_0', 4.) == pytest.approx(6.89 + 2. + 4.)
    assert C.metres_between(net, 'sb5_0', 10., 'sb1_0', 4.) is None


TYPES = dict(controlled=('Krauss', 1.5, 2., 1.), native_cautious=('IDM', 2., 1.6, .94),
             native_balanced=('IDM', 1.75, 2., .97), native_attentive=('IDM', 1.5, 2.2, 1.))
FIRST = (('main_0', 'native_cautious', 'sb1_1', 60., 21.), ('main_1', 'native_attentive', 'sb1_1', 10., 24.),
         ('main_2', 'native_balanced', 'sb1_3', 5., 25.), ('agent_0', 'controlled', 'sb1_2', 80., 19.))


def write_episode(runs, net, key, attempt, seed, row_set='hivemind-val', shift=0.):
    """An episode as the probe saves one, driven by the forward model: three human cars with their own types and
    one car of ours at a steady 19 m/s in the lane to the left of two of them."""
    folder = runs / 'benchmark/p0-01/episodes' / key[:16] / attempt / f'episode-{seed}-abcd1234'
    folder.mkdir(parents=True)
    cars, plans = [], {}
    for name, kind, lane, pos, speed in FIRST:
        path = P.path_for(net, lane, pos + shift, MAIN)
        cars.append(dict(id=name, ours=int(kind == 'controlled'), lane=lane, pos=pos + shift, speed=speed, length=4.8,
                         path=path))
        if kind == 'controlled':
            plans[name] = steady(speed)
        else:
            _, tau, accel, factor = TYPES[kind]
            cars[-1].update(left=P.left_path(net, path), idm=dict(tau=tau, accel=accel, speed_factor=factor))
    run = P.rollout(cars, P.NOMINAL, horizon_s=20., plans=plans)
    with open(folder / 'room.jsonl', 'w', encoding='utf-8') as handle:
        for k in range(41):
            row = {}
            for one in cars:
                metres = run[one['id']]['m'][k]
                lane, start = [(lane, start) for lane, start, _, _ in one['path'] if start <= metres][-1]
                row[one['id']] = [one['ours'], lane, round(metres - start, 2), round(run[one['id']]['v'][k], 3), 4.8,
                                  round(metres, 2), 0.]
            handle.write(json.dumps(dict(kind='tick', t=round(.1 + .5 * k, 3), cars=row, points={})) + '\n')
            handle.write(json.dumps(dict(kind='car', t=round(.1 + .5 * k, 3), agent='agent_0')) + '\n')
    (folder / 'network.net.xml').write_bytes(NET.read_bytes())
    kinds = ''.join(f'<vType id="{name}" carFollowModel="{model}" tau="{tau}" accel="{accel}" decel="4.5" '
                    f'speedFactor="{factor}" length="4.8" minGap="2.5" emergencyDecel="9" maxSpeed="26.8224" '
                    f'speedDev="0" sigma="0" />' for name, (model, tau, accel, factor) in TYPES.items())
    vehicles = ''.join(f'<vehicle id="{name}" type="{kind}" route="main" depart="0.0" />' for name, kind, *_ in FIRST)
    (folder / 'routes.rou.xml').write_text(f'<routes>{kinds}<route id="main" edges="{" ".join(MAIN)}" />{vehicles}'
                                           '</routes>', encoding='utf-8')
    (folder / 'lanechanges.xml').write_text(
        '<?xml version="1.0"?>\n<!-- generated by Eclipse SUMO libsumo 1.27.1\n<step-length value=".1"/>\n-->\n'
        '<lanechanges></lanechanges>\n', encoding='utf-8')
    with open(runs / 'benchmark/p0-01/results.jsonl', 'a', encoding='utf-8') as handle:
        if attempt == 'first':
            handle.write(json.dumps(dict(key=key, attempt=attempt, fields=dict(
                row=seed, row_set=row_set, case='v05-validation-i110-merge-1of4', seed=seed, driver='test',
                background='idm'))) + '\n')
    return folder


def test_the_check_end_to_end_on_episodes_the_model_wrote(net, tmp_path):
    runs, out = tmp_path / 'saved', tmp_path / 'out' / 'check.json'
    first = write_episode(runs, net, 'a' * 64, 'first', 2)
    write_episode(runs, net, 'a' * 64, 'canary', 2)                           # the same bytes: read, not counted twice
    write_episode(runs, net, 'b' * 64, 'first', 3, shift=7.)
    report = C.check(runs, 'p0-01', out=out)
    assert json.loads(out.read_text(encoding='utf-8')) == json.loads(json.dumps(report))
    assert report['source'] == dict(report['source'], runs='saved', logs_read=3, episodes_used=2,
                                    episodes_with_human_cars=2, row_sets=['hivemind-val'])
    listed = {(e['key'], e['attempt']): e for e in report['episodes']}
    assert listed[('a' * 16, 'canary')]['same_bytes_as'] == 'a' * 16 + '/first' and 'starts' not in \
        listed[('a' * 16, 'canary')]
    assert listed[('a' * 16, 'first')] == dict(listed[('a' * 16, 'first')], half='even', ours=1, humans=3, lines=41,
                                               road='i110', same_bytes_as=None)
    assert listed[('b' * 16, 'first')]['half'] == 'odd'
    files = {entry['file']: entry for entry in report['files']}
    name = first.relative_to(runs).as_posix() + '/room.jsonl'
    assert files[name]['sha256'] == hashlib.sha256((first / 'room.jsonl').read_bytes()).hexdigest()
    assert files[name]['used'] == 'statistics' and len(files) == 1 + 3 * 4
    assert report['truth_check'] == dict(report['truth_check'], half_seconds=2 * 4 * 40, not_connected=0,
                                         outside_their_two_speeds=0)
    assert report['sumo']['human_cars_by_type'] == dict(native_attentive=2, native_balanced=2, native_cautious=2)
    assert report['sumo']['written_by'] == {'libsumo 1.27.1': 2} and report['sumo']['logged_lane_changes'] == {}
    # the model that knows every type and our car's track is the one that wrote the episodes: only rounding is left
    human = report['errors'][C.KNOWN]['human']['i110']['all']
    assert human['1']['n'] == 2 * 3 * 10 and human['10']['n'] == 2 * 3 * 6
    assert all(human[h]['max'] < .1 for h in ('1', '3', '5', '10'))
    assert report['errors'][C.KNOWN]['ours']['all']['all']['10']['max'] < .02
    assert report['errors']['constant']['human']['all']['through']['10']['max'] > 5.
    assert report['errors']['idm']['human']['pasadena']['all']['3'] == C.summary([])
    assert report['errors'][C.KNOWN]['human']['all']['ramp_or_ending']['3']['n'] == 0
    # one car comes up on our slower car in the lane to its left; without the rule the model misses it
    assert report['errors']['idm_type_plans']['human']['all']['all']['5']['max'] > 1.
    causes = report['band']['what_the_model_itself_misses_at_3_s']['by_cause']
    assert causes['a slower car ahead in the lane to its left']['starts'] > 0 and sum(
        row['off'] for row in causes.values()) == 0
    assert report['lane_changes']['human']['all'] == dict(starts=60, starts_left_path=0, cars=6, cars_left_path=0,
                                                          starts_on_a_lane_that_ends=0)
    band = report['band']
    assert band['grid'] == list(C.BAND_GRID) and set(band['fit_on_even_seeds']) == {f'{k:g}' for k in C.BAND_GRID}
    assert band['settings'] == dict(zip(('cautious', 'eager'), P.widened(band['chosen_k'])), nominal=P.NOMINAL)
    assert band['cars'] == dict(even=3, odd=3) and band['cover']['odd']['3']['n'] == 3 * 9
    assert band['cover']['odd']['3']['with_our_plans'] >= band['cover']['odd']['3']['share'] > .5
    assert 'k = ' in C.table(report) and 'human, i110' in C.table(report)


def test_the_check_refuses_rows_it_may_not_read(net, tmp_path):
    write_episode(tmp_path / 'held', net, 'c' * 64, 'first', 2, row_set='hivemind-held-out')
    with pytest.raises(SystemExit):
        C.find_episodes(tmp_path / 'held', 'p0-01')
    write_episode(tmp_path / 'other', net, 'd' * 64, 'first', 2, row_set='v15-development')
    with pytest.raises(SystemExit):
        C.find_episodes(tmp_path / 'other', 'p0-01')
    with pytest.raises(SystemExit):
        C.find_episodes(tmp_path / 'held', 'p4-01')
    with pytest.raises(SystemExit):
        C.find_episodes(tmp_path / 'nothing', 'p0-01')
    assert set(C.REFUSED).isdisjoint(C.ROW_SETS)


# --------------------------------------------------------------------------- the evidence

def test_the_band_in_the_module_is_the_one_the_check_fixed():
    assert C.OUT.is_file(), 'run python -m experiments.hivemind_predict_check <saved runs folder> first'
    text = C.OUT.read_text(encoding='utf-8')
    report = json.loads(text)
    band = report['band']
    assert report['schema'] == C.SCHEMA and report['source']['step'] == 'p0-01'
    assert report['source']['row_sets'] == ['hivemind-val']
    assert band['chosen_k'] == P.BAND_K and band['settings'] == P.BAND and band['module_band_matches'] is True
    fit = band['fit_on_even_seeds']
    smaller = [fit[f'{k:g}']['share'] for k in C.BAND_GRID if k < band['chosen_k']]
    assert band['reached'] is (fit[f'{band["chosen_k"]:g}']['share'] >= C.COVER_GOAL)
    assert all(share < C.COVER_GOAL for share in smaller)                    # the smallest k that reaches the goal
    assert report['nominal'] == P.NOMINAL and report['watch_model'] == C.WATCH
    assert all(len(entry['sha256']) == 64 for entry in report['files'])
    assert len(report['files']) == 1 + 4 * report['source']['logs_read']
    forbidden = 'cl' + 'aude'
    assert forbidden not in text.lower()
