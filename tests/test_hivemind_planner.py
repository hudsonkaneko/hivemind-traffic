"""Cooperative planner, phase 1: the planner core (traffic/hivemind_planner.py). No SUMO, no environment, no driver.

Every scene is made by hand on the module's own made-up network (`synthetic_net`): a ramp that meets a two-lane
road at a yield line, and a two-lane road whose right lane ends. What is tested: that every number is the one the
code it cites has, that every profile keeps every limit, that each check refuses what it should and is the first
to refuse it, that the worst side of the band is the side a check looks at, and that the chosen plan is the
cheapest of the candidates that pass."""
import inspect
import math

import pytest

from traffic import highway_flow_rl_v14_follow_gate as F
from traffic import hivemind_planner as PL
from traffic import hivemind_predict as P
from traffic import v15_rule_expert as v3

NET = PL.synthetic_net()
RAMP, MAIN, DROP = ['r', 'm2', 'm3'], ['m1', 'm2', 'm3'], ['d', 'e']


def car(name, lane, pos, speed, ours=False):
    route = RAMP if lane.startswith('r') else DROP if lane[0] in 'de' else MAIN if lane.startswith('m1') else MAIN[1:]
    return PL.scene_car(NET, name, ours, lane, pos, speed, route)


def ramp_scene(others=(), pos=130., speed=12., graded=True, **limits):
    """agent_0 on the ramp `pos` metres along it (the stop line is at 200 m, the merge point 15 m on), and
    `others`: (name, lane, pos, speed) of human cars. Returns (task, scene, limits)."""
    me = car('agent_0', 'r_0', pos, speed, ours=True)
    scene = PL.predict([me] + [car(*other) for other in others])
    point = PL._starts(me['path'])['m2_0']
    task = PL.yield_task('agent_0', 4.8, me['path'], 'm2_0', point - NET.length[':j_0'], graded=graded)
    return task, scene, PL.limits(speed, limits.get('a0', 0.), limits.get('ceiling', 2.), task['cap'])


def drop_scene(others=(), pos=100., speed=15., **limits):
    """agent_0 on the lane that ends (`d_0`, 400 m long) and `others` on that road."""
    me = car('agent_0', 'd_0', pos, speed, ours=True)
    scene = PL.predict([me] + [car(*other) for other in others])
    beside = P.path_info(NET, 'd_1', pos, DROP, P.reach_m(10.))
    task = PL.lane_end_task('agent_0', 4.8, me['path'], beside['path'], 'd_1', beside['end'] == 'dead_end')
    return task, scene, PL.limits(speed, limits.get('a0', 0.), limits.get('ceiling', 2.), task['cap'])


def same_on_every_side(scene):
    """The scene with the cautious and the eager run replaced by the nominal one: a band of no width."""
    return dict(scene, runs={name: scene['runs']['nominal'] for name in PL.RUNS})


# --------------------------------------------------------------------------- the numbers

def test_every_number_is_the_one_the_code_it_cites_has():
    s, e = PL.SETTINGS, v3.SETTINGS
    assert PL.DT == v3.DT == P.INNER_S == .1
    assert s['jerk_m_s3'] == 3. and s['jerk_m_s3'] * PL.DT == pytest.approx(e['rate_m_s2'])
    # the request band's top: compose's clip, which is the top of the environment's action
    assert s['accel_m_s2'] == 2. == v3.ACCELERATION_MIN + 2. * v3.ACCELERATION_SPAN
    assert 'return max(-4.5, min(2., request)), terms' in inspect.getsource(v3.compose)
    assert s['ceiling_margin_m_s2'] == e['ceiling_margin_m_s2'] == .05
    from traffic import v16_rule_expert_v13 as v13
    assert s['brake_m_s2'] == v13.SETTINGS['approach_brake_m_s2'] == e['crawl_brake_m_s2'] == 2.
    assert s['crawl_m_s'] == e['crawl_m_s'] and s['free_road_m_s'] == e['free_road_m_s'] == P.COMMON['max_speed']
    assert s['speed_margin_m_s'] == e['speed_margin_m_s']
    assert (s['yield_rear_brake_m_s2'], s['yield_headway_s']) == (e['entry_safe_m_s2'], e['yield_headway_s']) == (2., 1.)
    assert s['change_rear_brake_m_s2'] == e['mobil_safe_m_s2'] == 1.5
    assert (s['new_front_margin_m_s'], s['new_front_idm_m_s2']) == (e['new_front_margin_m_s'], e['new_front_idm_m_s2'])
    from traffic.highway_v05_metrics import PostMergeTracker
    tracker = inspect.signature(PostMergeTracker.__init__).parameters
    assert (s['headway_s'], s['ttc_s']) == (tracker['min_headway_s'].default, tracker['min_ttc_s'].default) == (1.5, 3.)
    from traffic.highway_flow_rl_v04_rewards import TARGET_SETTINGS as gate
    assert (s['stop_s'], s['match_share'], s['match_window_s']) == (
        gate['quality_max_stop_seconds'], gate['quality_min_speed_match_fraction'], gate['quality_window_s'])
    assert gate['maneuver_horizon_s'] == s['change_s'] == 3.1 and F.SETTINGS['tolerance_m_s'] == 2.
    assert s['horizon_s'] == 10. and s['step_s'] == .5 and s['seen_m'] == s['neighbour_m'] == 120.
    assert (s['weight_own'], s['weight_others'], s['cost_candidates'], s['gaps_each_side']) == (1., 1., 5, 3)
    assert (s['weight_lost'], s['floor_share']) == (1., .5)
    assert set(PL.CHECKS) >= {'reach', 'following_bound', 'cross_after_front', 'rear_brake', 'runway',
                              'env_gap_front', 'env_gap_rear', 'new_front', 'headway', 'ttc', 'stop', 'speed_match'}


def test_the_environments_own_formulas_are_the_ones_copied():
    """The lane mask's gap and the runway are written inside environment methods, which cannot be called without a
    simulator: the copies here are checked against the methods' own text."""
    from environments.highway_environment_v05 import HighwayEnvironmentV05Env as V05
    from environments.i110_merge_env import I110MergeEnv
    from experiments import hivemind_planner_view as V
    mask = inspect.getsource(I110MergeEnv._mask)
    assert 'required=2.5+max(1.5*follower,follower*.1+follower*follower/9-leader*leader/18)' in mask
    assert PL.mask_gap(20., 15.) == pytest.approx(2.5 + max(30., 2. + 400. / 9. - 225. / 18.))
    assert PL.mask_gap(10., 30.) == pytest.approx(2.5 + 15.)
    runway = inspect.getsource(V05._lane_change_runway)
    assert "duration = self.lane_change_duration + DT" in runway
    assert "required = state['speed'] * duration + .5 * 2. * duration ** 2 + 2.5" in runway
    assert inspect.signature(V05.__init__).parameters['lane_change_duration'].default == 3.
    s = PL.SETTINGS
    assert (s['change_s'], s['runway_accel_m_s2'], s['runway_clear_m']) == (3. + PL.DT, 2., 2.5)
    assert V.LANE_CHANGE_S == s['change_s'] and V.SCHEMA == PL.SCHEMA
    from environments.highway_flow_rl_v04_env import HighwayFlowRLV04Env as V04
    assert 'stopped=next_speed is not None and next_speed < .1' in inspect.getsource(V04) and s['stop_m_s'] == .1
    from environments import highway_environment_v05 as v05_env
    assert "headway = (front['bumper_gap_m'] / state['speed'] if state['speed'] > .1 else math.inf)" in inspect.getsource(
        v05_env.HighwayEnvironmentV05Env._update_merge_metrics)


def test_the_band_is_the_forward_models_and_a_car_is_placed_in_the_planning_cars_frame():
    task, scene, _ = ramp_scene([('h1', 'm1_0', 1900., 22.), ('h2', 'm2_0', 40., 20.), ('h3', 'm1_1', 1900., 22.)])
    assert scene['band'] == P.band(scene['order']) and set(scene['runs']) == set(PL.RUNS)
    found = PL.tracks(scene, PL._starts(task['path']), ('agent_0',))
    assert set(found) == {'h1', 'h2'}                           # h3's lane never meets the ramp car's lanes
    # h1 is 115 m before the merge point (100 m of m1_0 and the 15 m junction lane), which is 85 m ahead of us
    assert found['h1']['mid'][0] == pytest.approx(85. - 115.) and found['h1']['joins'] == 'm2_0'
    assert found['h2']['mid'][0] == pytest.approx(85. + 40.) and found['h2']['length'] == 4.8
    assert found['h1']['on'][0] is False and found['h2']['on'][0] is True           # only h2 is on our lanes yet
    assert found['h1']['on'][-1] is True                                            # h1 is, once it has merged
    for tr in found.values():
        for k in range(21):
            assert tr['lo'][k] <= tr['mid'][k] <= tr['hi'][k] and tr['v_lo'][k] <= tr['v_mid'][k] <= tr['v_hi'][k]
    assert PL._at([0., 10., 30.], .75, .5) == pytest.approx(20.) and PL._at([0., 10.], 9., .5) == 10.
    assert PL._reach_time([0., 10., 30.], [20.] * 3, 20., .5) == pytest.approx(.75)
    assert PL._reach_time([5., 10.], [10.] * 2, 0., .5) == pytest.approx(-.5)       # it passed half a second ago
    assert PL._reach_time([0., 10.], [20.] * 2, 11., .5) is None


# --------------------------------------------------------------------------- profiles

def within_limits(profile, lim, cap=None):
    xs, vs, acs = profile
    cap = lim['cap'] if cap is None else cap
    step = lim['jerk'] * PL.DT
    for k in range(1, len(xs)):
        assert abs(acs[k] - acs[k - 1]) <= step + 1e-9                               # jerk
        assert vs[k] == pytest.approx(max(0., vs[k - 1] + acs[k] * PL.DT), abs=1e-9)  # the speed is the acceleration's
        assert xs[k] == pytest.approx(xs[k - 1] + vs[k] * PL.DT, abs=1e-9)           # speed first, then place
        assert -1e-9 <= vs[k] <= max(cap, vs[0]) + 1e-9
        # inside the band, or on its way into it at the jerk limit from where the car was
        assert acs[k] <= max(lim['accel'], acs[0] - k * step) + 1e-9
        assert acs[k] >= min(-lim['brake'], acs[0] + k * step) - 1e-9


@pytest.mark.parametrize('speed, a0, ceiling, cap', [(12., 0., 2., 19.8), (0., 0., 1.3, 13.1), (19., 1.5, 2.5, 19.8),
                                                    (8., -4., .9, 26.5), (15., .5, -.4, 20.), (.3, -1., 2., 5.)])
def test_every_profile_of_every_family_keeps_every_limit(speed, a0, ceiling, cap):
    lim = PL.limits(speed, a0, ceiling, cap)
    assert lim['accel'] == pytest.approx(max(0., min(2., ceiling - .05))) and lim['brake'] == 2. and lim['jerk'] == 3.
    grown = PL.families(lim, 100)
    assert set(grown) == set(PL.SHAPES)
    for shape, members in grown.items():
        for member in members:
            assert len(member[0]) == len(member[1]) == len(member[2]) == 101
            assert (member[0][0], member[1][0], member[2][0]) == (0., speed, a0)
            within_limits(member, lim)
        for slower, faster in zip(members, members[1:]):         # ordered: never fewer metres at any time
            assert all(b >= a - 1e-9 for a, b in zip(slower[0], faster[0]))
    # the launching families start from their slowest member, which never launches
    assert grown['late and quick'][0][1][-1] == pytest.approx(grown['late and quick'][0][1][20], abs=.05)
    crawl = min(speed, PL.SETTINGS['crawl_m_s'])
    assert grown['wait then run up'][0][1][-1] == pytest.approx(crawl, abs=.02) or speed > 15.


def test_a_profile_comes_up_to_its_cap_and_down_to_its_floor_without_passing_them():
    lim = PL.limits(18., 2., 2., 19.8)
    xs, vs, acs = PL._drive((0., 18., 2.), 100, 2., lim)
    assert max(vs) <= 19.8 and vs[-1] == pytest.approx(19.8, abs=.01) and abs(acs[-1]) < .01
    xs, vs, acs = PL._drive((0., 6., 0.), 100, -2., PL.limits(6., 0., 2., 19.8), floor=.5)
    assert min(vs) >= .5 - 1e-9 and vs[-1] == pytest.approx(.5, abs=.01)
    xs, vs, acs = PL._drive((0., 6., 0.), 100, -2., PL.limits(6., 0., 2., 19.8))
    assert min(vs) >= 0. and vs[-1] < .01                                            # with no floor it stops
    # a car that is already too near its cap for the jerk limit goes over it by what that limit forces, and no more
    lim = PL.limits(19.6, 1.8, 2., 19.8)
    hot = ([0.] + (out := PL._drive((0., 19.6, 1.8), 100, 2., lim))[0], [19.6] + out[1], [1.8] + out[2])
    within_limits(hot, lim, cap=19.6 + 1.8 ** 2 / 6. + 1.8 * PL.DT)
    assert max(hot[1]) > 19.8 and hot[1][-1] <= 19.8 + 1e-9


def test_a_mixed_profile_is_at_the_place_at_the_time_and_keeps_the_limits():
    lim = PL.limits(12., 0., 2., 19.8)
    grown = PL.families(lim, 100)
    for shape in PL.SHAPES:
        for n, target in ((55, 85.), (80, 85.), (100, 60.), (60, 70.)):
            mixed = PL.blend(grown[shape], n, target)
            if mixed is None:
                continue
            assert len(mixed[0]) == n + 1 and mixed[0][n] == pytest.approx(target, abs=1e-6)
            within_limits(mixed, lim)
    assert PL.blend(grown['steady'], 30, 85.) is None                 # 85 m in 3 s is out of reach from 12 m/s
    assert PL.blend(grown['late and quick'], 100, 60.) is None        # holding 12 m/s it is past 60 m long before 10 s
    assert PL.blend(grown['wait then run up'], 100, 60.) is not None  # braking to the crawl first, it can be
    steady, quick = PL.blend(grown['steady'], 80, 110.), PL.blend(grown['late and quick'], 80, 110.)
    assert quick[1][80] > steady[1][80] + .5                          # late and quick crosses faster than steady
    assert quick[0][40] < steady[0][40]                               # having been further back on the way


def test_the_cap_is_v3s_free_road_speed_of_each_lane_under_the_curve_cap():
    path = car('agent_0', 'r_0', 130., 12., ours=True)['path']
    caps = PL.speed_caps(path)
    assert [round(c, 4) for _, _, c in caps[:3]] == [19.8, 19.8, 26.5224]            # 20.1 - 0.3, then 26.8224 - 0.3
    assert PL.cap_before(caps, 85.) == pytest.approx(19.8) and PL.cap_before(caps, 86.) == pytest.approx(19.8)
    assert PL._cap_at(caps, 84.9) == pytest.approx(19.8) and PL._cap_at(caps, 85.) == pytest.approx(26.5224)
    state = dict(allowed_speed=13.41)
    assert PL.speed_caps(path, allowed_now=13.41)[0][2] == pytest.approx(v3.RuleExpert._free_road(state))
    assert [c for _, _, c in PL.speed_caps(path, curve=9.)] == [9.] * len(path)
    assert [round(c, 4) for _, _, c in PL.lane_limits(path)[:3]] == [20.1, 20.1, 26.8224]


# --------------------------------------------------------------------------- a yield line

def test_an_open_road_gives_the_soonest_crossing_that_passes_every_check():
    task, scene, lim = ramp_scene()
    found = PL.plan(task, scene, lim)
    chosen = found['chosen']
    assert found['candidates'] == 60 and found['feasible'] > 0 and found['costed'] == 5
    assert sum(found['refused'].values()) + found['feasible'] == found['candidates']
    assert chosen['front'] is None and chosen['rear'] is None and chosen['lane_change_s'] is None
    earliest = PL._crossing(*PL.families(lim, 100)['steady'][-1][:2], task['to_point_m'])[0]
    assert earliest <= chosen['cross_s'] < earliest + .5 and found['refused']['reach'] >= 3 * int(earliest / .5)
    profile = chosen['profile']
    assert len(profile) == 21 and profile[0] == [0., 0., 12.] and [p[0] for p in profile] == [k * .5 for k in range(21)]
    at = profile[round(chosen['cross_s'] / .5)]
    assert at[1] == pytest.approx(task['to_point_m'], abs=.01) and at[2] == chosen['cross_m_s']
    assert all(b[1] >= a[1] for a, b in zip(profile, profile[1:])) and max(p[2] for p in profile) <= 26.5224 + 1e-6
    assert max(p[2] for p in profile if p[1] <= 85.) <= 19.8 + 1e-6               # the ramp's cap up to the point
    cost = chosen['cost']
    assert cost['own_s'] == chosen['cross_s'] and cost['others_s'] == 0.
    assert cost['total'] == pytest.approx(cost['own_s'] + cost['lost_s'] + cost['others_s'] + cost['comfort'], abs=2e-3)
    target = min(task['cap'], lim['cap'])                                   # the ramp's 19.8 m/s
    assert cost['lost_s'] == pytest.approx(max(0., target * 10. - profile[-1][1]) / target, abs=2e-3)
    assert chosen['checks']['stop'] == 0. and chosen['checks']['speed_match'] >= .9
    assert chosen['checks']['speed_match_before_line'] is None and chosen['checks']['rear_brake'] is None


def test_a_car_close_behind_the_gap_is_refused_by_the_rear_brake_check_and_a_far_one_is_not():
    far = PL.plan(*ramp_scene([('h1', 'm1_0', 1800., 22.)]))               # 215 m before the merge point
    assert far['chosen']['rear'] == 'h1' and 0. < far['chosen']['checks']['rear_brake'] <= 2.
    assert far['chosen']['cost']['others_s'] > 0.                           # h1 is held up a little, and it is counted
    near = PL.plan(*ramp_scene([('h1', 'm1_0', 1870., 22.)]))              # 145 m: it arrives as we would
    assert near['refused']['rear_brake'] > 0 and near['chosen']['front'] == 'h1'      # what passes goes in behind it
    assert near['chosen']['cross_s'] > far['chosen']['cross_s'] and near['chosen']['checks']['cross_after_front'] >= 1.
    dense = PL.plan(*ramp_scene([(f'h{i}', 'm1_0', 1990. - 38. * i, 22.) for i in range(8)]))
    assert dense['chosen'] is None and dense['feasible'] == 0 and dense['costed'] == 0
    assert sum(dense['refused'].values()) == dense['candidates'] == 60
    assert set(dense['refused']) <= set(PL.CHECKS) and dense['refused']['rear_brake'] > 0


def test_the_car_ahead_of_the_gap_must_have_passed_a_second_before():
    task, scene, lim = ramp_scene([('h1', 'm1_0', 1890., 22.)])            # passes the merge point after about 5.5 s
    found = PL.plan(task, scene, lim)
    assert found['refused']['cross_after_front'] > 0
    assert found['chosen']['front'] == 'h1' and 1. <= found['chosen']['checks']['cross_after_front'] < 1.5
    # by hand: the first candidate behind h1 crosses its stop line under a second after h1 passes that point
    tr = PL.tracks(scene, PL._starts(task['path']), ('agent_0',))['h1']
    passes = PL._reach_time(tr['lo'], tr['v_lo'], task['stop_line_m'], .5)
    grown = PL.families(lim, 100)
    refused = [n for n in range(5, 101, 5) for shape in PL.SHAPES
               if (pre := PL.blend(grown[shape], n, task['to_point_m'])) is not None
               and PL._reach_time(tr['mid'], tr['v_mid'], task['to_point_m'], .5) < n * .1
               and PL._crossing(pre[0], pre[1], task['stop_line_m'])[0] - passes < 1.]
    assert len(refused) >= found['refused']['cross_after_front'] > 0


def test_a_slow_car_ahead_on_its_own_lane_is_the_following_bound():
    task, scene, lim = ramp_scene([('h1', 'r_0', 150., 2.)])               # 20 m ahead on the ramp, at walking pace
    found = PL.plan(task, scene, lim)
    assert found['chosen'] is None and found['refused']['following_bound'] > 0
    assert set(found['refused']) <= {'reach', 'following_bound', 'cross_after_front', 'stop'}
    # a car coming up BEHIND on the ramp is no car of the stream and bounds nothing
    behind = PL.plan(*ramp_scene([('h1', 'r_0', 90., 12.)]))
    assert behind['chosen'] is not None and behind['chosen']['front'] is None and behind['chosen']['rear'] is None


def test_after_the_merge_headway_and_time_to_collision_are_checked_against_the_car_ahead():
    # a car that passes the merge point at 25 m/s about a second before we can, and 4.5 s from now brakes at
    # 9 m/s^2 down to 2 m/s (its runs are written by hand: the forward model has no such driver). Before the merge
    # the following bound holds, since it is faster; behind it afterwards v3's own following cannot keep clear
    task, scene, lim = ramp_scene([('h1', 'm1_0', 1942.5, 25.)], pos=150., speed=15., graded=False)
    m, v, x, speed = [], [], 0., 25.
    for k in range(21):
        m.append(x)
        v.append(speed)
        for part in range(5):
            speed = 25. if k * .5 + part * .1 < 4.5 else max(2., speed - .9)
            x += speed * .1
    scene = dict(scene, runs={name: dict(rows, h1=dict(m=m, v=v, a_min=[0.] * 21)) for name, rows in scene['runs'].items()})
    found = PL.plan(task, scene, lim)
    assert found['refused'].get('headway', 0) + found['refused'].get('ttc', 0) > 0
    assert set(found['refused']) <= {'reach', 'following_bound', 'cross_after_front', 'headway', 'ttc'}
    chosen = found['chosen']                    # what passes keeps both
    assert chosen is None or chosen['front'] != 'h1' or (
        chosen['checks']['headway'] >= 1.5 and (chosen['checks']['ttc'] is None or chosen['checks']['ttc'] >= 3.))
    profile = (list(range(0, 101)), [10.] * 101, [0.] * 101)
    lead = dict(lo=[30. + 5. * k for k in range(21)], v_lo=[8.] * 21, length=5., on=[True] * 21)
    headway, ttc = PL._headway_ttc(profile, 0, 5, lambda j, x: PL._ahead([lead], j, x))
    assert headway == pytest.approx((30. - 5. - 0.) / 10.) and ttc == pytest.approx(25. / 2.)
    assert PL._headway_ttc(profile, 0, 5, lambda j, x: (None, None)) == (None, None)


def test_a_standing_car_may_launch_but_not_stand_for_more_than_a_second():
    task, scene, lim = ramp_scene(pos=195., speed=0., ceiling=0.)          # no acceleration left under its ceiling
    assert lim['accel'] == 0.
    found = PL.plan(task, scene, lim)
    assert found['chosen'] is None and set(found['refused']) == {'reach'}  # it cannot be at the point at all
    stood = ([0.] * 101, [0.] * 101, [0.] * 101)
    assert PL._stopped_s(stood) == pytest.approx(10.) and PL._stopped_s(([0.] * 11, [.2] * 11, [0.] * 11)) == 0.
    # with its acceleration back: launched at once it is under way inside a second, which is allowed; every later
    # crossing has it stand first, and is refused for the stop
    go = PL.plan(*ramp_scene(pos=195., speed=0., graded=False))
    assert go['chosen'] is not None and 0. < go['chosen']['checks']['stop'] <= 1.
    assert go['refused']['stop'] > 0 and set(go['refused']) == {'reach', 'stop'}


def test_the_speed_match_is_the_gates_own_reference_after_the_stop_line():
    lim = PL.limits(10., 0., 2., 19.8)
    road = lambda j, x, v: 26.8224                                                           # noqa: E731
    # a car that runs up at the reference's own rate matches every decision
    xs, vs, acs = PL._drive((0., 10., 0.), 100, 1.5, PL.limits(10., 0., 2., 26.5))
    run_up = ([0.] + xs, [10.] + vs, [0.] + acs)
    assert PL.speed_match(run_up, 0, 80, 5, road, F.rise_rate(2.)) == dict(share=1., samples=80)
    # a car that holds 10 m/s falls 2 m/s under the reference after about 1.9 s and never matches again
    held = ([float(k) for k in range(101)], [10.] * 101, [0.] * 101)
    graded = PL.speed_match(held, 0, 80, 5, road, F.rise_rate(2.))
    reference, matched = F.start(10., 0., 26.8224, 1.5, 0.), 0
    for k in range(80):
        if k:
            reference, _ = F.advance(reference, 26.8224, 26.8224, 1.5, 10., 0., k * .1)
        matched += F.matches(10., *F.band(reference['value'], 26.8224))
    assert graded == dict(share=matched / 80, samples=80) and .15 < graded['share'] < .3
    # under a low drive ceiling the reference rises as slowly as the car can, and holding costs less
    assert PL.speed_match(held, 0, 80, 5, road, F.rise_rate(.3))['share'] > graded['share']
    assert PL.speed_match(held, 100, 180, 5, road, 1.5) is None            # nothing inside the horizon to grade
    # where the gate does not grade this merge, the check says None and refuses nothing
    task, scene, lim = ramp_scene(graded=False)
    ungraded = PL.plan(task, scene, lim)
    assert ungraded['chosen']['checks']['speed_match'] is None and 'speed_match' not in ungraded['refused']
    graded = PL.plan(*ramp_scene(graded=True))
    assert graded['refused'].get('speed_match', 0) > 0 and graded['feasible'] < ungraded['feasible']
    assert PL.plan(*ramp_scene(graded=None))['feasible'] == ungraded['feasible']


def test_each_check_looks_at_the_worst_side_of_the_band():
    # the car behind the gap: the nominal run leaves room, the eager run does not
    task, scene, lim = ramp_scene([('h1', 'm1_0', 1800., 22.)])
    narrow = same_on_every_side(scene)
    base = PL.plan(task, narrow, lim)
    assert base['chosen']['rear'] == 'h1'
    eager = {name: dict(rows) for name, rows in narrow['runs']['nominal'].items()}
    eager['h1'] = dict(eager['h1'], m=[m + 9. * k for k, m in enumerate(eager['h1']['m'])],     # 18 m/s faster
                       v=[v + 18. for v in eager['h1']['v']])
    wide = dict(narrow, runs=dict(narrow['runs'], eager=eager))
    worse = PL.plan(task, wide, lim)
    assert worse['refused'].get('rear_brake', 0) > base['refused'].get('rear_brake', 0)
    assert worse['chosen'] is None or worse['chosen']['rear'] != 'h1' or \
        worse['chosen']['checks']['rear_brake'] > base['chosen']['checks']['rear_brake']
    # ... whichever run is the fastest (the band's far edge), while a run that is SLOWER changes nothing for it
    assert PL.plan(task, dict(narrow, runs=dict(narrow['runs'], cautious=eager)), lim)['refused'] == worse['refused']
    slower = {name: dict(rows) for name, rows in narrow['runs']['nominal'].items()}
    slower['h1'] = dict(slower['h1'], m=[.9 * m for m in slower['h1']['m']], v=[.9 * v for v in slower['h1']['v']])
    for side in ('cautious', 'eager'):
        assert PL.plan(task, dict(narrow, runs=dict(narrow['runs'], **{side: slower})), lim)['refused'] == base['refused']
    # the value recorded is v3's own response to the eager side's place and speed at our crossing of the line
    tr = PL.tracks(wide, PL._starts(task['path']), ('agent_0',))['h1']
    assert tr['hi'] == pytest.approx([m + 9. * k for k, m in enumerate(tr['mid'])]) and tr['lo'] == tr['mid']
    chosen = base['chosen']
    pre = PL.blend(PL.families(lim, 100)[chosen['shape']], round(chosen['cross_s'] * 10), task['to_point_m'])
    line_s, line_v = PL._crossing(pre[0], pre[1], task['stop_line_m'])
    mid = PL.tracks(narrow, PL._starts(task['path']), ('agent_0',))['h1']
    behind = task['stop_line_m'] - 4.8 - PL._at(mid['hi'], line_s, .5)
    speed = PL._at(mid['v_hi'], line_s, .5)
    assert chosen['checks']['rear_brake'] == pytest.approx(
        -v3.background_response(speed, line_v, behind, max(speed, 1.)), abs=1e-3)
    # the car ahead of the gap: the cautious run has it pass later, and the crossing must wait for THAT
    task, scene, lim = ramp_scene([('h1', 'm1_0', 1960., 22.)])            # passes the merge point after about 2 s
    narrow = same_on_every_side(scene)
    base = PL.plan(task, narrow, lim)
    slow = {name: dict(rows) for name, rows in narrow['runs']['nominal'].items()}
    slow['h1'] = dict(slow['h1'], m=[.2 * m for m in slow['h1']['m']], v=[.2 * v for v in slow['h1']['v']])
    late = PL.plan(task, dict(narrow, runs=dict(narrow['runs'], cautious=slow)), lim)
    assert base['chosen']['front'] == 'h1' and base['refused'].get('cross_after_front', 0) == 0
    assert late['refused']['cross_after_front'] > 0 and late['feasible'] < base['feasible']
    quick = {name: dict(rows) for name, rows in narrow['runs']['nominal'].items()}     # a FASTER run changes nothing
    quick['h1'] = dict(quick['h1'], m=[1.2 * m for m in quick['h1']['m']], v=[1.2 * v for v in quick['h1']['v']])
    for side in ('cautious', 'eager'):
        assert PL.plan(task, dict(narrow, runs=dict(narrow['runs'], **{side: quick})), lim)['refused'] == base['refused']


def test_the_rear_cars_own_sumo_numbers_are_used_where_they_are_known():
    task, scene, lim = ramp_scene([('h1', 'm1_0', 1800., 22.)])
    balanced = PL.plan(task, scene, lim)['chosen']['checks']['rear_brake']
    typed = dict(task, idm=dict(h1=(1.6, 4.5, 2.0, 2.5)))                   # SUMO's cautious type: a longer time gap
    found = PL.plan(typed, scene, lim)
    assert found['chosen']['rear'] == 'h1' and balanced < found['chosen']['checks']['rear_brake'] <= 2.


def test_the_chosen_plan_is_the_cheapest_of_the_soonest_five_that_pass(monkeypatch):
    task, scene, lim = ramp_scene()
    asked = []

    def lost(scene_, entry):
        asked.append(entry)
        return {0: 9., 1: 9., 2: 0.25, 3: 9., 4: 0.}[len(asked) - 1]
    monkeypatch.setattr(PL, 'others_lost_s', lost)
    found = PL.plan(task, scene, lim)
    assert len(asked) == 5 == found['costed'] and found['feasible'] > 5
    times = [entry['t'] for entry in asked]
    assert times == sorted(times) and len(set(times)) == 2                 # soonest first: three shapes, then two
    chosen = found['chosen']
    # the fifth costs nobody anything but crosses half a second later; the third, 0.25 s to the others, is cheapest
    assert chosen['cost']['others_s'] == .25 and chosen['cross_s'] == times[0]
    assert chosen['cost']['total'] == pytest.approx(times[0] + chosen['cost']['lost_s'] + .25 + chosen['cost']['comfort'],
                                                    abs=2e-3)
    for entry in asked:                                                     # what the forward model is handed
        assert entry['id'] == 'agent_0#planned' and entry['lane'] == 'm2_0' and entry['pos'] == pytest.approx(0., abs=1e-3)
        assert entry['path'][0][0] == 'm2_0' and entry['path'][0][1] <= 0. and entry['plan'][0][0] == entry['t']
        assert entry['plan'][0][1] == 0. and entry['plan'][-1][0] == pytest.approx(10.)
    asked.clear()
    monkeypatch.setattr(PL, 'others_lost_s', lambda scene_, entry: asked.append(entry) or 0.)
    assert PL.plan(task, scene, lim)['chosen']['cross_s'] == times[0] and len(asked) == 5


def test_what_the_others_lose_is_a_second_run_with_the_car_in_the_lane():
    task, scene, lim = ramp_scene([('h1', 'm1_0', 1800., 22.), ('h2', 'm1_1', 1800., 22.), ('h3', 'm2_0', 300., 25.)])
    found = PL.plan(task, scene, lim)
    chosen = found['chosen']
    assert chosen['rear'] == 'h1' and 0. < chosen['cost']['others_s'] < 3.
    profile = (chosen['profile'][-1][1], chosen['profile'][-1][2])
    # by hand: the same second run; only h1, behind us in our lane, is short at the horizon
    n = round(chosen['cross_s'] * 10)
    entry = dict(id='x', t=chosen['cross_s'], lane='m2_0', pos=0., speed=chosen['cross_m_s'], length=4.8,
                 path=[(lane, start - 85., long, limit) for lane, start, long, limit in task['path'][2:]],
                 plan=[(p[0], p[1] - 85., p[2]) for p in chosen['profile'][n // 5:]])
    again = P.rollout(scene['order'], P.NOMINAL, extra=[entry])
    base = scene['runs']['nominal']
    short = {name: base[name]['m'][-1] - again[name]['m'][-1] for name in base}
    assert short['h1'] > 0. and short['h2'] == 0. and short['h3'] == 0. and short['agent_0'] == 0.
    assert chosen['cost']['others_s'] == pytest.approx(short['h1'] / base['h1']['v'][-1], abs=.02)
    assert again['x']['m'][-1] == pytest.approx(profile[0] - 85., abs=.05)


# --------------------------------------------------------------------------- a lane that ends

def test_with_the_lane_beside_it_empty_the_change_starts_now():
    task, scene, lim = drop_scene()
    assert task['to_point_m'] == pytest.approx(300.) and task['target_end_m'] is None
    assert task['target_path'][0][:2] == ('d_1', -100.) and [p[0] for p in task['own_path']] == ['d_0']
    found = PL.plan(task, scene, lim)
    chosen = found['chosen']
    assert found['candidates'] == 1 + 13 * 3 and found['feasible'] == found['candidates'] and found['refused'] == {}
    assert chosen['lane_change_s'] == chosen['cross_s'] == 0. and chosen['cross_m_s'] == 15.
    assert chosen['cost']['own_s'] == pytest.approx(3.1) and chosen['checks']['speed_match'] is None
    assert chosen['checks']['runway'] == pytest.approx(300. - (15. * 3.1 + 3.1 ** 2 + 2.5), abs=1e-3)
    assert chosen['front'] is None and chosen['rear'] is None and len(chosen['profile']) == 21


def test_a_car_alongside_closes_the_gap_until_it_has_pulled_ahead():
    task, scene, lim = drop_scene([('h1', 'd_1', 100., 20.)])              # level with us, 5 m/s faster
    found = PL.plan(task, scene, lim)
    chosen = found['chosen']
    assert found['refused']['env_gap_front'] > 0 and found['refused']['reach'] > 0
    assert chosen['front'] == 'h1' and chosen['rear'] is None and chosen['lane_change_s'] > 0.
    assert chosen['checks']['env_gap_front'] >= 0. and chosen['checks']['new_front'] >= 1.
    assert chosen['checks']['headway'] >= 1.5 and chosen['cost']['own_s'] == pytest.approx(chosen['lane_change_s'] + 3.1)
    # by hand, at the moment the change starts: the environment's gap now and 3.1 s on, at the profile's speed
    k = round(chosen['lane_change_s'] / .5)
    tr = PL.tracks(scene, PL._starts(task['target_path']), ('agent_0',))['h1']
    x, v = chosen['profile'][k][1], chosen['profile'][k][2]
    gap, leader = tr['lo'][k] - 4.8 - x, tr['v_lo'][k]
    from traffic.highway_flow_rl_v03_rewards import required_gap
    margin = min(gap - PL.mask_gap(v, leader), min(gap, gap + (leader - v) * 3.1) - required_gap(v, leader))
    assert chosen['checks']['env_gap_front'] == pytest.approx(margin, abs=.05)


def test_a_car_coming_up_fast_behind_is_the_rear_gap_and_the_lane_end_is_the_runway():
    found = PL.plan(*drop_scene([('h1', 'd_1', 60., 26.)]))                # 35 m behind our rear, 11 m/s faster
    assert found['refused']['env_gap_rear'] > 0
    assert found['chosen']['front'] == 'h1' and found['chosen']['lane_change_s'] > 0.     # only once it has gone by
    # v3's own test: its two parts here are lane_change_ok's verdict
    for speed, front, rear in ((15., dict(bumper_gap_m=30., relative_speed_m_s=2.), dict(bumper_gap_m=20., relative_speed_m_s=6.)),
                               (20., dict(bumper_gap_m=12., relative_speed_m_s=-6.), None),
                               (12., None, dict(bumper_gap_m=60., relative_speed_m_s=3.))):
        ok, detail = v3.lane_change_ok(speed, front, rear)
        mine = True
        if front:
            other = speed + front['relative_speed_m_s']
            mine = v3.bound_speed(speed, other, front['bumper_gap_m']) - speed >= PL.SETTINGS['new_front_margin_m_s'] \
                and v3.idm_interaction(speed, other, front['bumper_gap_m']) >= PL.SETTINGS['new_front_idm_m_s2']
        response = v3.mobil_safe(speed, rear)[1]
        mine = mine and (response is None or response >= -PL.SETTINGS['change_rear_brake_m_s2'])
        assert mine == ok and response == detail['follower_response']
    # 45 m from the end of its lane at 15 m/s a change no longer fits: 15 x 3.1 + 3.1^2 + 2.5 = 58.6 m
    task, scene, lim = drop_scene(pos=355.)
    close = PL.plan(task, scene, lim)
    assert task['to_point_m'] == pytest.approx(45.) and close['chosen'] is None
    assert close['refused'] == dict(runway=close['candidates'])
    # a slow car ahead on the lane that ends is the following bound
    blocked = PL.plan(*drop_scene([('h1', 'd_0', 125., 3.)]))
    assert blocked['chosen'] is None and blocked['refused']['following_bound'] > 30


def test_a_car_on_the_road_before_the_lane_beside_us_is_the_car_behind():
    """The lanes it changes into start beside the car. A car further back in that lane counts as soon as it is on
    it, and a car that only joins those lanes further on is no neighbour until it is there."""
    task, scene, lim = drop_scene([('h1', 'd_1', 5., 20.)], pos=100.)
    beside = PL.tracks(scene, PL._starts(task['target_path']), ('agent_0',))
    assert beside['h1']['joins'] == 'd_1' and beside['h1']['mid'][0] == pytest.approx(-95.)
    assert set(PL.tracks(scene, PL._starts(task['own_path']), ('agent_0',))) == set()


# --------------------------------------------------------------------------- the car's own lost progress and the floor

def lane_end_candidates(task, lim, plans):
    """Passing candidates for `_choose` by hand: (name, family profile, change time s), as `plan_lane_end` adds them."""
    out = []
    for i, (name, profile, change_s) in enumerate(plans):
        n = round(change_s / PL.DT)
        out.append(dict(order=i, front=name, rear=None, cross_s=change_s, cross_m_s=profile[1][n], shape='steady',
                        lane_change_s=change_s, profile=profile, n=n, own_s=change_s + 3.1,
                        comfort_s=PL._comfort(profile, lim), checks={}, path=task['target_path']))
    return out


def drop_back_and_steady(speed=15.5):
    """Row 181's agent_6 (pw-01, t 18.6 s) made up: braking to the crawl to fall in behind a car, changing at 3 s,
    and the present speed held into a gap beside it, changing at 4 s."""
    task, scene, lim = drop_scene(speed=speed)
    grown = PL.families(lim, 100)
    back, held = grown['wait then run up'][0], grown['late and quick'][0]
    return task, scene, lim, lane_end_candidates(task, lim, [('back', back, 3.), ('beside', held, 4.)])


def test_lost_progress_makes_the_steady_plan_beside_the_car_cheaper_than_dropping_back(monkeypatch):
    monkeypatch.setattr(PL, 'others_lost_s', lambda scene_, entry: 0.)
    task, scene, lim, passing = drop_back_and_steady()
    back, held = passing[0]['profile'], passing[1]['profile']
    assert min(back[1]) < .5 * min(task['cap'], lim['cap']) and min(held[1]) == pytest.approx(15.5)
    # counting only the time to merge (the old cost, and no floor), dropping back is the sooner merge and is chosen
    old = dict(PL.SETTINGS, weight_lost=0., floor_share=0.)
    assert PL._choose(lane_end_candidates(task, lim, [('back', back, 3.), ('beside', held, 4.)]), scene, task, lim, 5,
                      old)['front'] == 'back'
    chosen = PL._choose(passing, scene, task, lim, 5, PL.SETTINGS)
    assert chosen['front'] == 'beside' and chosen['lane_change_s'] == 4.
    target = min(task['cap'], lim['cap'])
    by = {c['front']: c for c in passing}                                   # `_choose` sorts the list it is given
    for c, profile in ((by['back'], back), (by['beside'], held)):          # by hand: metres short over the target
        assert c['cost']['lost_s'] == pytest.approx((target * 10. - profile[0][-1]) / target, abs=2e-3)
        assert c['cost']['total'] == pytest.approx(c['cost']['own_s'] + c['cost']['lost_s'] + c['cost']['comfort'],
                                                   abs=2e-3)
    assert by['back']['cost']['lost_s'] > by['beside']['cost']['lost_s'] + 2.
    assert PL.lost_progress_s(([0.] * 100 + [200.],), 19.8, 10.) == 0.     # never below nothing


def test_a_plan_under_the_floor_is_chosen_only_when_no_passing_plan_stays_above_it(monkeypatch):
    # the steady plan costs the others 20 s, so by cost alone the drop-back plan, under the floor, is the cheaper
    monkeypatch.setattr(PL, 'others_lost_s', lambda scene_, entry: 20. if entry['t'] == pytest.approx(4.) else 0.)
    task, scene, lim, passing = drop_back_and_steady()
    back, held = passing[0]['profile'], passing[1]['profile']
    chosen = PL._choose(passing, scene, task, lim, 5, PL.SETTINGS)
    by = {c['front']: c for c in passing}
    assert by['back']['cost']['total'] < by['beside']['cost']['total'] and chosen['front'] == 'beside'
    alone = lane_end_candidates(task, lim, [('back', back, 3.)])
    assert PL._choose(alone, scene, task, lim, 5, PL.SETTINGS)['front'] == 'back'          # none above it: cheapest
    # with the floor at nothing, the cheaper is chosen
    again = lane_end_candidates(task, lim, [('back', back, 3.), ('beside', held, 4.)])
    assert PL._choose(again, scene, task, lim, 5, dict(PL.SETTINGS, floor_share=0.))['front'] == 'back'
    # the floor goes before the time to merge when picking the plans to cost: five quick plans under the floor
    # and one slow one above it, and the slow one is still costed and chosen
    many = lane_end_candidates(task, lim, [('back', back, 3.)] * 5 + [('beside', held, 6.)])
    assert PL._choose(many, scene, task, lim, 5, PL.SETTINGS)['front'] == 'beside'
    # a car already slower than the floor: a plan that holds its speed is not under it
    task, scene, lim = drop_scene(speed=6.)
    grown = PL.families(lim, 100)
    slow = lane_end_candidates(task, lim, [('back', grown['steady'][0], 3.), ('held', grown['late and quick'][0], 4.)])
    monkeypatch.setattr(PL, 'others_lost_s', lambda scene_, entry: 20. if entry['t'] == pytest.approx(4.) else 0.)
    assert PL._choose(slow, scene, task, lim, 5, PL.SETTINGS)['front'] == 'held'
    assert {c['front']: c['low'] for c in slow} == dict(back=True, held=False)


def test_the_plan_is_a_yield_or_a_lane_end_and_nothing_else():
    task, scene, lim = ramp_scene()
    with pytest.raises(ValueError):
        PL.plan(dict(task, kind='passing'), scene, lim)
    assert set(PL.plan(task, scene, lim)) == {'candidates', 'feasible', 'costed', 'chosen', 'refused', 'by_gap'}


def test_each_gap_has_its_own_tally_that_adds_up_to_the_plans():
    task, scene, lim = ramp_scene()
    found = PL.plan(task, scene, lim)
    refused = {}
    for gap, tally in found['by_gap'].items():
        assert '|' in gap
        for check, n in tally.items():
            if check != 'passed':
                refused[check] = refused.get(check, 0) + n
    assert refused == found['refused']
    assert sum(t.get('passed', 0) for t in found['by_gap'].values()) == found['feasible']
    if found['chosen'] is not None:
        assert found['by_gap'][PL.gap_label(found['chosen']['front'], found['chosen']['rear'])]['passed'] >= 1


def test_the_timing_scene_and_its_table():
    net, cars, tasks = PL.synthetic(3)
    assert len(cars) == 16 and len(tasks) == 3 and sum(c['ours'] for c in cars) == 3 + 4
    assert all(c['idm'] == dict(wait_at_yield=True) and 'left' not in c for c in cars if c['ours'])
    assert all('left' in c and 'idm' not in c for c in cars if not c['ours'])
    assert [t['to_point_m'] for t in tasks] == [85., 115., 145.] and tasks[0]['stop_line_m'] == 70.
    rows = PL.timing(repeats=1)
    assert [(r['apart_m'], r['merging']) for r in rows] == [(38., 1), (38., 3), (250., 1), (250., 3)]
    assert rows[0]['second_runs'] == [0] and rows[2]['second_runs'] == [5] and all(r['tick_ms'] > r['band_ms'] for r in rows)
    assert not math.isnan(rows[0]['tick_ms'])
