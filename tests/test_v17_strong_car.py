"""Decision v17-8's stronger car (traffic/v17_strong_car.py), without SUMO: the module's limits, the environment's
hooks on stub environments, the comfort conditioning's top, and the branch driver's ids and compose tail."""
import math
import random

import numpy as np
import pytest

from environments import highway_environment_v05 as v05_module
from environments.highway_environment_v05 import HighwayEnvironmentV05Env
from environments.highway_flow_rl_v14_env import HighwayFlowRLV14Env
from environments.highway_stage1_env import acceleration_constraints as base_constraints
from environments.sumo_mappo_env import action_to_acceleration
from experiments import v17_branch as BR
from traffic import road_grade as G
from traffic import v16_rule_expert_v11 as v11
from traffic import v17_strong_car as S
from traffic.highway_flow_rl_v05_rewards import SETTINGS as V05_SETTINGS, condition_acceleration


# --------------------------------------------------------------------------- the module

def test_the_stronger_car_is_the_americano_with_more_drive_torque_only():
    changed = {k for k in G.AMERICANO_V14 if S.STRONG_CAR[k] != G.AMERICANO_V14[k]}
    assert changed == {'vehicle', 'max_drive_nm_per_wheel'}
    assert set(S.STRONG_CAR) == set(G.AMERICANO_V14)
    assert S.MAX_DRIVE_NM > G.AMERICANO_V14['max_drive_nm_per_wheel']
    assert G.AMERICANO_V14['max_drive_nm_per_wheel'] == 700.          # the physics car is unchanged


def test_the_drive_reaches_the_top_on_the_flat_and_less_up_a_ramp():
    headroom = G.DRIVE_LIMIT['headroom_m_s2']
    assert S.drive_ceiling(15., 0., headroom) == pytest.approx(3.004, abs=.002)
    assert S.drive_ceiling(16., 0., headroom) >= S.TOP_M_S2
    assert S.drive_ceiling(25., 0., headroom) == pytest.approx(2.970, abs=.002)
    assert S.drive_ceiling(13., .047, headroom) == pytest.approx(2.56, abs=.01)
    for speed in (0., 5., 13., 20., 27.):
        for grade in (-.03, 0., .02, .047):
            today = G.drive_ceiling(G.AMERICANO_V14, speed, grade) - headroom
            assert S.drive_ceiling(speed, grade, headroom) > today + .9


def _today(bounds, drive):
    """environments/highway_flow_rl_v14_env.py's drive-limited ceiling, written out."""
    ceiling = float(np.clip(min(2., *(v for v in bounds.values() if v is not None)), -4.5, 2.))
    return float(np.clip(min(ceiling, drive), -4.5, 2.))


def test_the_ceiling_at_a_two_metre_top_is_the_environments_own():
    rng = random.Random(8)
    for _ in range(5000):
        bounds = dict(speed_ceiling=rng.uniform(-60., 60.),
                      following=None if rng.random() < .4 else rng.uniform(-80., 40.),
                      lane_end=None if rng.random() < .6 else rng.uniform(-80., 40.))
        drive = rng.uniform(-1., 3.5)
        assert S.ceiling(bounds, drive, top=2.) == _today(bounds, drive)


def test_the_stronger_ceiling_keeps_every_bound_under_its_top():
    assert S.ceiling(dict(speed_ceiling=50., following=None, lane_end=None), 3.4) == 3.
    assert S.ceiling(dict(speed_ceiling=50., following=None, lane_end=None), 2.6) == 2.6
    assert S.ceiling(dict(speed_ceiling=50., following=1.2, lane_end=None), 3.4) == 1.2
    assert S.ceiling(dict(speed_ceiling=2.4, following=None, lane_end=30.), 3.4) == 2.4
    assert S.ceiling(dict(speed_ceiling=50., following=-9., lane_end=None), 3.4) == -4.5


def test_the_request_is_the_drivers_only_above_the_actions_top():
    top = action_to_acceleration(1.)
    assert top == S.ACTION_TOP_M_S2
    assert S.request(1.3, None) == 1.3
    assert S.request(top, 2.6) == 2.6
    assert S.request(top, 3.7) == S.TOP_M_S2
    assert S.request(top, top) == top
    low = action_to_acceleration(np.float32((1.3 + 4.5) / 3.25 - 1.))
    assert S.request(low, 1.3) == low                                   # float32 rounding of the action
    with pytest.raises(ValueError):
        S.request(1.9, 2.6)                                             # the action isn't at its top
    with pytest.raises(ValueError):
        S.request(1.0, 1.3)                                             # the driver and the action disagree
    with pytest.raises(ValueError):
        S.request(top, math.nan)


# --------------------------------------------------------------------------- the comfort conditioning's top

def _old_condition(requested, measured, ceiling, enabled=True, settings=V05_SETTINGS):
    """traffic/highway_flow_rl_v05_rewards.condition_acceleration before decision v17-8 (2aa8dee), copied."""
    delta = settings['normal_jerk_limit_m_s3'] * settings['step_s']
    lower, upper = measured-delta, measured+delta
    conditioned = max(lower, min(upper, requested)) if enabled else requested
    if enabled and requested < lower and (ceiling < lower or requested <= -4.5 + 1e-6):
        conditioned = requested
    conditioned = max(-4.5, min(2., conditioned))
    applied = min(conditioned, ceiling)
    return dict(requested=requested, measured=measured, conditioned=conditioned,
                expected_applied=applied, ceiling=ceiling, normal_lower=lower, normal_upper=upper,
                changed=abs(conditioned-requested)>1e-4,
                safety_exception=enabled and applied < lower-1e-6,
                raw_requested_jerk=(requested-measured)/settings['step_s'])


def test_the_conditioning_is_unchanged_at_its_default_top():
    rng = random.Random(3)
    for _ in range(5000):
        args = (rng.uniform(-4.5, 2.), rng.uniform(-6., 3.), rng.uniform(-6., 2.))
        enabled = rng.random() < .8
        new = condition_acceleration(*args, enabled=enabled)
        assert new == _old_condition(*args, enabled=enabled)
        assert list(new) == list(_old_condition(*args, enabled=enabled))   # the same keys, in the same order


def test_the_conditioning_rises_to_the_stronger_top_at_the_comfort_rate():
    assert condition_acceleration(3., 2.0, 3., top=3.)['conditioned'] == pytest.approx(2.4)
    assert condition_acceleration(3., 2.8, 3., top=3.)['conditioned'] == 3.
    assert condition_acceleration(3.5, 2.8, 3., top=3.)['conditioned'] == 3.
    assert condition_acceleration(-4.5, 2.8, -4.5, top=3.)['conditioned'] == -4.5     # full braking still bypasses


def test_the_default_top_is_the_actions():
    assert condition_acceleration(2.6, 2.4, 3.)['conditioned'] == 2.
    assert condition_acceleration(2.6, 2.4, 3., top=3.)['conditioned'] == 2.6


# --------------------------------------------------------------------------- the environment's hooks

class _Grade:
    """RoadGrade's ceiling() on a constant grade."""

    def __init__(self, grade):
        self.grade = grade

    def ceiling(self, lane_id, position, speed, *, headroom_m_s2=0., lookahead_s=(0.,)):
        return dict(grade=self.grade, limiting_grade=self.grade,
                    ceiling_m_s2=G.drive_ceiling(G.AMERICANO_V14, speed, self.grade) - headroom_m_s2)


def _env(grade=0., strong=None, variant='full'):
    env = object.__new__(HighwayFlowRLV14Env)
    env.road_grade, env.drive_limit = _Grade(grade), dict(G.DRIVE_LIMIT)
    env._drive_patched = False
    env.drive_stats = dict(decisions=0, limited=0, saturated=0, max_grade=-np.inf, min_ceiling_m_s2=np.inf)
    env.time, env.v05_variant, env._conditioning = 12.3, variant, {}
    env.states = {a: dict(id=a, lane_id='e_0', lane_position=50., speed=14., acceleration=1.9, allowed_speed=30.)
                  for a in ('agent_0', 'agent_1')}
    env._reset_strong()
    if strong is not None:
        env.enable_strong_car(strong)
    return env


def test_no_car_is_stronger_until_a_driver_says_so():
    env = _env()
    assert env.strong_car is None and env.strong_requests == {} and env.strong_stats is None
    env.enable_strong_car('agent_0')
    assert env.strong_car == 'agent_0' and env.strong_stats['from_s'] == 12.3
    env.enable_strong_car('agent_0')                                    # the same car again: nothing changes
    with pytest.raises(ValueError):
        env.enable_strong_car('agent_1')                                # one per episode
    env.road_grade = None
    env._reset_strong()
    with pytest.raises(ValueError):
        env.enable_strong_car('agent_0')                                # it needs the drive limit


def test_the_constraints_change_for_the_stronger_car_only():
    for strong in (None, 'agent_0'):
        env = _env(strong=strong)
        with env._drive_limited():
            got = {a: v05_module.acceleration_constraints(env.states[a], None, None) for a in env.states}
        for agent, (bounds, ceiling) in got.items():
            base, _ = base_constraints(env.states[agent], None, None)
            if agent == strong:
                drive = S.drive_ceiling(14., 0., G.DRIVE_LIMIT['headroom_m_s2'])
                assert bounds == dict(base, drive_grade=drive) and ceiling == S.ceiling(base, drive) == 3.
            else:
                drive = G.drive_ceiling(G.AMERICANO_V14, 14., 0.) - G.DRIVE_LIMIT['headroom_m_s2']
                assert bounds == dict(base, drive_grade=drive) and ceiling == _today(base, drive) < 2.
        assert v05_module.acceleration_constraints is base_constraints


def test_the_stronger_ceiling_for_the_driver_is_the_steps():
    env = _env(grade=.03, strong='agent_0')
    front = dict(bumper_gap_m=30., relative_speed_m_s=-1.)
    env._context = lambda agent: dict(neighbors=dict(own=dict(front=front)))
    env.merge_distance = lambda state: 120.
    with env._drive_limited():
        _, ceiling = v05_module.acceleration_constraints(env.states['agent_0'], front, 120.)
    assert env.strong_ceiling('agent_0') == ceiling
    with pytest.raises(ValueError):
        env.strong_ceiling('agent_1')


def test_a_handed_over_request_is_used_once_and_only_for_the_stronger_car():
    env = _env(strong='agent_0')
    top = np.array([1., 0.], np.float32)
    assert env._requested_acceleration('agent_0', top) == 2.
    env.strong_requests['agent_0'] = 2.7
    assert env._requested_acceleration('agent_0', top) == 2.7
    assert env.strong_requests == {}
    assert env._requested_acceleration('agent_0', top) == 2.
    env.strong_requests['agent_1'] = 2.7
    with pytest.raises(ValueError):
        env._requested_acceleration('agent_1', top)
    plain = object.__new__(HighwayEnvironmentV05Env)
    for value in (-1., -.3, 0., .5, 1.):
        action = np.array([value, 0.], np.float32)
        assert plain._requested_acceleration('agent_0', action) == action_to_acceleration(action[0])


def test_the_stronger_cars_conditioning_has_its_top_and_the_others_keep_theirs():
    env = _env(strong='agent_0')
    env.states['agent_0']['acceleration'] = env.states['agent_1']['acceleration'] = 2.
    assert env._condition_acceleration('agent_0', 3., 3.) == pytest.approx(2.4)
    assert env._conditioning['agent_0']['handoff'] is False
    assert env._condition_acceleration('agent_1', 3., 3.) == 2.
    env.states['agent_0']['acceleration'] = 2.8
    assert env._condition_acceleration('agent_0', 3., 3.) == 3.
    with pytest.raises(ValueError):
        _env(strong='agent_0', variant='startup')._condition_acceleration('agent_0', 2.5, 3.)


def test_the_stronger_cars_decisions_are_counted():
    env = _env(strong='agent_0')
    info = dict(requested_acceleration=2.7, applied_acceleration=2.4, realized_acceleration=2.38,
                feasible_acceleration_ceiling=2.98, acceleration_bounds=dict(drive_grade=2.98),
                override_causes=['comfort_rate_limit'])
    other = dict(info, requested_acceleration=1.)
    infos = dict(agent_0=info, agent_1=other)
    env._strong_sample(infos)
    assert info['v17_strong_car'] == dict(top_m_s2=3., drive_m_s2=2.98, since_s=12.3)
    assert 'v17_strong_car' not in other
    stats = env.strong_stats
    assert (stats['decisions'], stats['requested_above_2'], stats['applied_above_2'], stats['realized_above_2'],
            stats['comfort_limited'], stats['drive_limited']) == (1, 1, 1, 1, 1, 0)
    assert stats['max_applied_m_s2'] == 2.4 and stats['min_ceiling_m_s2'] == 2.98


# --------------------------------------------------------------------------- the branch driver

def test_stronger_ids_round_trip_and_older_ids_read_as_before():
    assert BR.parse('branch:v12/agent_0:c1') == dict(subject='agent_0', candidate=1, t0=None, strong=False)
    assert BR.parse('branch:v12/agent_4:c3:strong') == dict(subject='agent_4', candidate=3, t0=None, strong=True)
    assert BR.parse('branch:v12/agent_0:c7:t21.4:strong') == dict(subject='agent_0', candidate=7, t0=21.4,
                                                                   strong=True)
    assert BR.parse('branch:v12/none') is None
    for subject, k, t0 in (('agent_0', 1, None), ('agent_4', 5, None), ('agent_0', 7, 21.4)):
        for strong in (False, True):
            assert BR.parse(BR.driver_id(subject, k, t0, strong=strong)) == dict(subject=subject, candidate=k,
                                                                                  t0=t0, strong=strong)
    assert BR.driver_id('agent_0', 1) == 'branch:v12/agent_0:c1'          # Phase B's ids are unchanged
    for bad in ('branch:v12/agent_0:c1:x', 'branch:v12/agent_0:c1:strong:strong', 'branch:v12/agent_0:c7:strong',
                'branch:v12/agent_0:c6:strong', 'branch:v12/strong'):
        with pytest.raises(ValueError):
            BR.parse(bad)


def test_the_compose_tail_at_a_two_metre_top_is_composes_own():
    rng = random.Random(17)
    for settings in (BR._FULL, BR._FULL_STRONG):
        for _ in range(4000):
            speed, measured = rng.uniform(0., 30.), rng.uniform(-4.5, 3.)
            leaders = [(rng.uniform(0., 30.), rng.uniform(.5, 120.), rng.uniform(-3., 2.))
                       for _ in range(rng.choice((0, 0, 1, 2)))]
            extra = {name: rng.uniform(-4., 3.5) for name in rng.sample(('cand', 'lane_end', 'ease'), rng.randint(0, 2))}
            pull_away, merge = rng.random() < .1, rng.random() < .5
            ceiling = rng.uniform(-4.5, 3.)
            request, terms = v11.compose(speed, measured, rng.uniform(0., 30.), ceiling, leaders=leaders,
                                         extra=extra, pull_away=pull_away, merge=merge, s=settings)
            assert BR._strong_tail(terms, measured, ceiling, pull_away, settings, 2.) == request
            mine = BR._strong_tail(terms, measured, ceiling, pull_away, settings, S.TOP_M_S2)
            assert max(-4.5, min(2., mine)) == request and mine <= S.TOP_M_S2


def test_the_stronger_driver_can_ask_for_more_than_two():
    s = BR._FULL_STRONG
    assert s['free_max_m_s2'] == s['idm_max_m_s2'] == S.TOP_M_S2
    assert {k for k in s if s[k] != v11.SETTINGS[k]} == {'free_max_m_s2', 'idm_max_m_s2'}
    request, terms = v11.compose(10., 2.5, 25., 3., leaders=(), extra=dict(cand=3.), s=s)
    assert request == 2. and terms['free'] == S.TOP_M_S2
    assert BR._strong_tail(terms, 2.5, 3., False, s, S.TOP_M_S2) == pytest.approx(2.8)
