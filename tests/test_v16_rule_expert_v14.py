"""Expert v14 (traffic/v16_rule_expert_v14.py): v11 with a lane mode on plan v16's acceleration-lane roads (step A2b,
decision v16-15, "Yes, make it fair", November 30, 2026) and its registration in the pool. No SUMO run; two tests read
the built acceleration-lane networks and skip without them (outputs stay out of Git)."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from traffic import v15_rule_expert as v3
from traffic import v16_accel_lane as A
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v14 as v14
from traffic.highway_flow_rl_v04_rewards import TARGET_SETTINGS as V04_TARGETS, maneuver_gap_evidence

ROOT = Path(__file__).resolve().parents[1]
_PATCHED = ('RULE_DRIVERS', 'ROW_SETS', '_row_set', '_driver', '_worker_main', '_worker_setup',
            '_v16_installed')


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


def test_v14_is_v11_with_a_lane_mode():
    assert v14.DRIVER == 'rule:expert-v14' and v14.RuleExpert.__mro__[1] is v11.RuleExpert
    assert all(v14.SETTINGS[k] == v for k, v in v11.SETTINGS.items())                     # v11's settings unchanged
    new = {k: v for k, v in v14.SETTINGS.items() if k not in v11.SETTINGS}
    assert new == dict(lane_up_m_s2=1.5, lane_down_m_s2=2., lane_speed_step_m_s=.5, lane_min_speed_m_s=1.,
                       lane_view_m=250., lane_visible_m=120., lane_horizon_s=15., lane_follow_gap_m=4.,
                       lane_follow_time_s=1., lane_match_tie_m_s=.5, lane_keep_m_s=1., maneuver_s=3.1)
    assert (new['lane_up_m_s2'], new['lane_down_m_s2'], new['maneuver_s']) == (
        V04_TARGETS['preparation_accel_m_s2'], V04_TARGETS['preparation_decel_m_s2'],
        V04_TARGETS['maneuver_horizon_s'])
    assert v14.NEW_SETTINGS == v11.NEW_SETTINGS + tuple(new) and v14.CHANGED_SETTINGS == v11.CHANGED_SETTINGS
    expert = v14.RuleExpert(lambda: None)
    decide = expert._v11_decide.__func__
    assert decide.__code__ is v8.RuleExpert.decide.__code__ and decide.__closure__ is None
    names, theirs = decide.__globals__, v11.RuleExpert.decide.__globals__
    assert {k for k in names if names[k] is not theirs.get(k)} == {'lane_change_ok', 'compose'}
    assert names['lane_change_ok'].__func__ is v14.RuleExpert._lane_change_ok and names['lane_change_ok'].__self__ is expert
    assert names['compose'].__func__ is v14.RuleExpert._compose and names['SETTINGS'] is v11.SETTINGS
    assert theirs['lane_change_ok'] is v3.lane_change_ok and theirs['compose'] is v11.compose      # v11 unchanged


# --------------------------------------------------------------------------- the gaps the tests accept

SPEEDS = (0., 3., 8., 14., 20., 26.)


@pytest.mark.parametrize('u', SPEEDS)
@pytest.mark.parametrize('other', SPEEDS)
def test_the_needs_are_the_smallest_gaps_the_mask_and_v3s_test_accept(u, other):
    def front_ok(gap):
        front = dict(bumper_gap_m=gap, relative_speed_m_s=other - u)
        return bool(maneuver_gap_evidence(u, dict(front=front, rear=None))['permitted']
                    and v3.lane_change_ok(u, front, None)[0])

    def rear_ok(gap):
        rear = dict(bumper_gap_m=gap, relative_speed_m_s=other - u)
        return bool(maneuver_gap_evidence(u, dict(front=None, rear=rear))['permitted']
                    and v3.lane_change_ok(u, None, rear)[0])

    for need, ok in ((float(v14.front_need(u, other)), front_ok), (float(v14.rear_need(u, other)), rear_ok)):
        assert ok(need + 1e-6) and ok(need + 50.)
        assert not ok(need - 1e-3)
    assert np.allclose(v14.front_need(np.array(SPEEDS), other), [float(v14.front_need(s, other)) for s in SPEEDS])


def test_the_check_of_the_actual_cars_uses_the_environments_range():
    far = dict(id='far', d=130., speed=10., length=5.)          # bumper gap 125 m: beyond the 120 m range
    near = dict(id='near', d=-60., speed=25., length=5.)        # bumper gap 55 m behind a 5 m car
    out = v14.neighbours([far, near], 5.)
    assert out['front'] is None and out['rear']['id'] == 'near' and out['rear']['bumper_gap_m'] == 55.
    rear = dict(bumper_gap_m=55., relative_speed_m_s=10.)
    mask = maneuver_gap_evidence(15., dict(front=None, rear=rear))['permitted']
    safe = v3.lane_change_ok(15., None, rear)[0]
    ok, record = v14.accepted(15., 5., [far, near])
    assert ok is bool(mask and safe) is False
    assert record == dict(ok=False, mask=bool(mask), safe=bool(safe), front=None, rear='near', front_gap=None,
                          rear_gap=55.)
    assert v14.accepted(15., 5., [])[0] is True


# --------------------------------------------------------------------------- the planner

def test_profiles_change_toward_u_at_the_planners_rates_and_stop_before_the_lane_end():
    u, v, x = v14.profiles(10.3, 120., 20.)
    assert 10.3 in u and u[0] == 1. and u[-1] == 20. and len(u) == 39 + 1
    assert v.shape == x.shape == (40, 151) and np.all(v[:, 0] == 10.3) and np.all(x[:, 0] == 0.)
    fast, slow = int(np.flatnonzero(u == 20.)[0]), int(np.flatnonzero(u == 1.)[0])
    assert v[fast, 1] == pytest.approx(10.3 + .15) and v[slow, 1] == pytest.approx(10.3 - .2)
    assert np.all(v >= 0.) and np.all(x <= 120. - 6. + 1e-6)
    room = 120. - 6. - x[fast, :-1]
    braking = np.flatnonzero(np.diff(v[fast]) < -1e-12)                          # u is above v: only the lane end
    needed = np.where(room[braking] > .1, v[fast, braking] ** 2 / (2. * np.maximum(room[braking], .1)),
                      np.inf)                                         # inside 0.1 m of the stop point: 4.5
    assert len(braking) and np.all(needed >= v3.SETTINGS['lane_end_start_m_s2'] - 1e-9) and v[fast, -1] == 0.
    _, v, x = v14.profiles(10.3, np.inf, 20.)                                    # no lane end: no braking
    assert v[fast, -1] == pytest.approx(20.) and v[slow, -1] == pytest.approx(1.)


def _options(speed, length, distance, stream, own, free):
    """Every profile's first accepted step per gap, by plain loops (the planner's arrays, checked)."""
    s = v14.SETTINGS
    t = np.arange(int(round(s['lane_horizon_s'] / v3.DT)) + 1) * v3.DT
    u, v, x = v14.profiles(speed, distance, free)
    cars = sorted(stream, key=lambda c: c['d'])
    out = {}
    for i in range(-1, len(cars)):
        front, rear = (cars[i + 1] if i + 1 < len(cars) else None), (cars[i] if i >= 0 else None)
        key = (front and front['id'], rear and rear['id'])
        gap_speed = front['speed'] if front else rear['speed'] if rear else free
        for j in range(len(u)):
            for k in range(len(t)):
                if own and own['gap'] + own['speed'] * t[k] - x[j, k] < s['lane_follow_gap_m'] + s['lane_follow_time_s'] * v[j, k]:
                    break
                if front and front['d'] - front['length'] + front['speed'] * t[k] - x[j, k] < min(
                        float(v14.front_need(v[j, k], front['speed'])), 120. + 1e-6):
                    continue
                if rear and x[j, k] - length - rear['d'] - rear['speed'] * t[k] < min(
                        float(v14.rear_need(v[j, k], rear['speed'])), 120. + 1e-6):
                    continue
                out.setdefault(key, []).append(dict(key=key, u=float(u[j]), T=float(t[k]), x=float(x[j, k]),
                                                    v=float(v[j, k]), gap_speed=gap_speed,
                                                    miss=abs(float(v[j, k]) - gap_speed)))
                break
    return out


CASES = dict(
    empty=dict(speed=12., distance=100., stream=[], own=None),
    behind_a_faster_car=dict(speed=15., distance=150., stream=[dict(id='m', d=-30., speed=25., length=5.)], own=None),
    a_platoon=dict(speed=17., distance=155., own=None, stream=[dict(id='a', d=-61.4, speed=25.5, length=5.),
                                                               dict(id='b', d=-146.1, speed=22.8, length=5.),
                                                               dict(id='c', d=-226.2, speed=21.9, length=5.)]),
    a_slow_car_ahead=dict(speed=14., distance=140., own=dict(gap=30., speed=8.),
                          stream=[dict(id='f', d=25., speed=12., length=5.), dict(id='r', d=-90., speed=12., length=5.)]),
    a_wide_gap=dict(speed=20., distance=np.inf, own=None, stream=[dict(id='f', d=60., speed=21., length=5.),
                                                                  dict(id='r', d=-60., speed=19., length=5.)]))


@pytest.mark.parametrize('case', sorted(CASES))
def test_the_planner_takes_the_merge_speed_closest_to_the_gaps(case):
    c, free = CASES[case], 26.5
    plan, gaps = v14.plan_merge(c['speed'], 5., c['distance'], c['stream'], c['own'], free)
    options = _options(c['speed'], 5., c['distance'], c['stream'], c['own'], free)
    assert gaps == len(options)
    if not options:
        assert plan is None
        return
    best = {key: v14.closest(found) for key, found in options.items()}
    assert plan == v14.closest(list(best.values()))
    closest_miss = min(o['miss'] for found in options.values() for o in found)
    assert plan['miss'] <= closest_miss + v14.SETTINGS['lane_match_tie_m_s'] + 1e-9


def test_behind_a_faster_car_it_no_longer_takes_the_slowest_profile():
    c = CASES['behind_a_faster_car']
    plan, _ = v14.plan_merge(c['speed'], 5., c['distance'], c['stream'], c['own'], 26.5)
    slowest = min(_options(c['speed'], 5., c['distance'], c['stream'], c['own'], 26.5)[('m', None)],
                  key=lambda o: o['T'])                                          # the first draft's choice
    assert plan['key'] == ('m', None) and plan['v'] > slowest['v'] + 3. and plan['T'] > slowest['T']


def test_with_no_car_it_merges_now_toward_the_free_road_and_never_past_the_car_ahead():
    plan, gaps = v14.plan_merge(12., 5., 100., [], free=26.5)
    assert gaps == 1 and plan['key'] == (None, None) and plan['T'] == 0. and plan['u'] == 26.5
    assert v14.plan_merge(10., 5., 100., [], own=dict(gap=3., speed=0.), free=26.5) == (None, 0)


def test_it_keeps_its_last_gap_unless_another_is_more_than_a_metre_per_second_closer():
    a = dict(key=('a', None), u=10., T=2., x=0., v=10., gap_speed=11.5, miss=1.5)
    b = dict(key=('b', None), u=12., T=4., x=0., v=12., gap_speed=12.6, miss=.6)
    c = dict(key=('c', None), u=12., T=3., x=0., v=12., gap_speed=12.9, miss=.9)
    assert v14.closest([a, b, c]) == c                                           # within 0.5 m/s: the earliest
    assert v14.closest([a, b]) == b
    assert v14.closest([dict(a, miss=.6), b]) == dict(a, miss=.6)
    c = CASES['a_wide_gap']
    plan, gaps = v14.plan_merge(c['speed'], 5., c['distance'], c['stream'], c['own'], 26.5)
    others = {key: v14.closest(found) for key, found in _options(c['speed'], 5., c['distance'], c['stream'], None,
                                                                   26.5).items() if key != plan['key']}
    for key, other in others.items():
        kept, _ = v14.plan_merge(c['speed'], 5., c['distance'], c['stream'], c['own'], 26.5, keep=key)
        assert kept == (other if other['miss'] <= plan['miss'] + 1. + 1e-9 else plan)


@pytest.mark.parametrize('u, expected', [(20., 10.75), (5., 9.), (10.3, 10.3)])
def test_the_target_asks_v3s_free_term_for_at_most_the_planners_rates(u, expected):
    assert v14.SETTINGS['free_gain_per_s'] == 2.
    assert v14.command(10., u) == pytest.approx(expected)


# --------------------------------------------------------------------------- the driver

def test_the_lane_change_test_is_v3s_unless_lane_mode_checked_the_actual_cars():
    expert = v14.RuleExpert(lambda: None)
    front, rear = dict(bumper_gap_m=40., relative_speed_m_s=0.), dict(bumper_gap_m=60., relative_speed_m_s=0.)
    assert expert._lane_change_ok(20., front, rear) == v3.lane_change_ok(20., front, rear)
    assert v3.lane_change_ok(20., front, rear)[0] is True
    expert._check = dict(ok=False)
    ok, detail = expert._lane_change_ok(20., front, rear)
    assert ok is False and detail == dict(v3.lane_change_ok(20., front, rear)[1], actual=dict(ok=False))
    expert._check = dict(ok=True)
    assert expert._lane_change_ok(20., front, rear)[0] is True


def test_lane_mode_follows_with_v3s_spacing():
    expert = v14.RuleExpert(lambda: None)
    args, leaders = (15., 0., 20., 2.), [(14., 25., 0.)]
    merging = v11.compose(*args, leaders=leaders, merge=True)
    following = v11.compose(*args, leaders=leaders, merge=False)
    assert merging != following                                                  # the spacing matters here
    for lane in (None, dict(phase=None)):
        expert._lane = lane
        assert expert._compose(*args, leaders=leaders, merge=True) == merging
    for phase in ('ramp', 'lane'):
        expert._lane = dict(phase=phase)
        assert expert._compose(*args, leaders=leaders, merge=True) == following


def test_decide_returns_v11s_output_off_the_lane_and_adds_the_lane_record_on_it():
    expert = v14.RuleExpert(lambda: None)
    record = dict(lane=0)
    expert._v11_decide = lambda env, agent, ceiling: (.4, 0, record)
    got = expert.decide(SimpleNamespace(), 'agent_0', 1.)
    assert got[0] == .4 and got[1] == 0 and got[2] is record and 'lane_mode' not in record

    def on_the_lane(env, agent, ceiling):
        expert._lane, expert._check = dict(phase='lane', target=12.), dict(ok=True)
        return .2, 1, record
    expert._v11_decide = on_the_lane
    got = expert.decide(SimpleNamespace(), 'agent_0', 1.)
    assert got == (.2, 1, dict(record, lane_mode=dict(phase='lane', target=12.))) and got[2] is not record
    assert expert._lane is None and expert._check is None


def test_lane_mode_only_on_the_acceleration_lane_roads(tmp_path):
    other = tmp_path / 'network.net.xml'
    other.write_text('<net/>', encoding='utf-8')
    assert v14.accel_road(SimpleNamespace(network=other)) is False and v14.accel_road(SimpleNamespace()) is False
    assert v14.ACCEL_NETWORKS == {site['network_sha256'] for site in A.CORRIDORS.values()}
    for site in A.CORRIDORS.values():
        path = ROOT / site['network']
        if not path.is_file():
            pytest.skip('The acceleration-lane networks are not built in this checkout (outputs stay out of Git)')
        assert v14.accel_road(SimpleNamespace(network=path)) is True


def test_the_stream_finds_the_through_lane_car_the_environments_search_finds():
    """Upstream of the lane's start the environment's rear search follows the other car's route as well as ours
    (environments/i110_merge_env.MergeLaneGraph.neighbor), so it sees a through-lane car on sb1, as v14's stream does."""
    from environments.highway_environment_v05 import ContinuousMotionLaneGraph
    from traffic.highway_v05_demand import MAIN_ROUTE, RAMP_ROUTE
    path = ROOT / A.CORRIDORS['la-110-sb-adams-onramp']['network']
    if not path.is_file():
        pytest.skip('The acceleration-lane networks are not built in this checkout (outputs stay out of Git)')
    graph = ContinuousMotionLaneGraph(path, 3)
    ego = dict(lane_id='sb2_0', lane_position=10., speed=15., length=5., route=RAMP_ROUTE)
    through = dict(lane_id='sb1_0', lane_position=graph.lanes['sb1_0']['length'] - 20., speed=25., length=5.,
                   route=MAIN_ROUTE)
    states = {'agent_0': ego, 'main_0': through}
    left, known = graph.adjacent('sb2_0', 1)
    assert known and left == 'sb2_1'
    position = 10. / graph.lanes['sb2_0']['length'] * graph.lanes['sb2_1']['length']
    rear = graph.neighbor(dict(ego, id='agent_0'), states, left, position, forward=False)
    cars = v14.RuleExpert(lambda: None).stream(SimpleNamespace(graph=graph, states=states), 'agent_0', ego, left)
    assert [c['id'] for c in cars] == ['main_0'] == [rear['id']]
    assert -cars[0]['d'] - ego['length'] == pytest.approx(rear['bumper_gap_m'])          # the same bumper gap
    assert v14.accepted(15., 5., cars)[0] is False                               # 25 m/s, 15 m behind: refused


def test_the_pool_runs_v14():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    assert V.V14 == v14.DRIVER and V.DRIVERS[-1] == V.V14 and V.V14 in P.RULE_DRIVERS
    assert type(P._driver(V.V14)) is v14.RuleExpert
