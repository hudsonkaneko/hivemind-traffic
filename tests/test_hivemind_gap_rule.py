import random

import pytest

import environments.highway_flow_rl_v04_env as V04ENV
from environments.i110_merge_env import I110MergeEnv
from experiments import hivemind_gap_rule as G
from experiments import hivemind_pool as pool
from traffic import hivemind_driver as H
from traffic import v15_rule_expert as v3
from traffic.highway_flow_rl_v04_rewards import maneuver_gap_evidence


def neighbours(rng):
    out = {}
    for direction in ('front', 'rear'):
        if rng.random() < .15:
            out[direction] = None
        else:
            out[direction] = dict(id=direction, bumper_gap_m=rng.uniform(0., 90.), relative_speed_m_s=rng.uniform(-8., 8.))
    return out


class Fake:
    def __init__(self, speed, side, internal=False, since=10.):
        self.states = {'a': dict(speed=speed, lane_id='l')}
        self.graph = type('G', (), {'lanes': {'l': dict(internal=internal)}})()
        self.time, self.last_change = since, {'a': 0.}
        self.context = dict(lane_exists=dict(left=True, right=True), adjacent_context_known=True,
                            neighbors=dict(left=side, right=side))


def test_at_one_and_a_half_seconds_every_replacement_is_the_original():
    rng = random.Random(7)
    for _ in range(3000):
        speed, side = rng.uniform(0., 27.), neighbours(rng)
        side = {k: v for k, v in side.items() if v is None or speed + v['relative_speed_m_s'] >= 0.}
        assert G.evidence(1.5)(speed, side) == maneuver_gap_evidence(speed, side)
        env = Fake(speed, dict(front=side.get('front'), rear=side.get('rear')))
        assert G.base_mask(1.5)(env, 'a', env.context) == G._ORIGINAL_MASK(env, 'a', env.context)
        assert G.lane_change_ok(1.5)(speed, side.get('front'), side.get('rear')) == \
            v3.lane_change_ok(speed, side.get('front'), side.get('rear'))


def test_one_second_lets_a_gap_through_that_one_and_a_half_refuses():
    # 15.5 m/s beside a car 24.5 m ahead at the same speed: 1.5 s asks 25.75 m, 1.0 s asks 18 m; v12's IDM check
    # (T 1.8 s, kept) asks about 23.6 m, so it passes too
    side = dict(front=dict(id='f', bumper_gap_m=24.5, relative_speed_m_s=0.), rear=None)
    env = Fake(15.5, side)
    assert G._ORIGINAL_MASK(env, 'a', env.context)[2] == 0. and G.base_mask(1.)(env, 'a', env.context)[2] == 1.
    assert not maneuver_gap_evidence(15.5, side)['permitted'] and G.evidence(1.)(15.5, side)['permitted']
    assert not v3.lane_change_ok(15.5, side['front'], None)[0] and G.lane_change_ok(1.)(15.5, side['front'], None)[0]
    env = Fake(15.5, side, since=3.)                       # the other layers stay: a change 3 s ago still blocks
    assert G.base_mask(1.)(env, 'a', env.context) == [0., 1., 0.]


def test_the_replacements_last_one_call_and_are_undone_even_on_an_error():
    with G.environment_rules(1.):
        assert I110MergeEnv._mask is not G._ORIGINAL_MASK and V04ENV.maneuver_gap_evidence is not G._ORIGINAL_EVIDENCE
    assert I110MergeEnv._mask is G._ORIGINAL_MASK and V04ENV.maneuver_gap_evidence is G._ORIGINAL_EVIDENCE
    names = H.RuleExpert.v11_decide.__globals__
    before = names['lane_change_ok']
    with pytest.raises(RuntimeError):
        with G.environment_rules(1.), G.driver_rule(names, 1.):
            assert names['lane_change_ok'] is not before
            raise RuntimeError
    assert names['lane_change_ok'] is before and I110MergeEnv._mask is G._ORIGINAL_MASK


def test_v12s_decision_code_reads_the_test_from_the_globals_the_driver_replaces():
    assert H.RuleExpert.v11_decide.__globals__['lane_change_ok'] is v3.lane_change_ok
    assert 'lane_change_ok' in H.RuleExpert.v11_decide.__code__.co_names


def test_the_two_drivers_are_registered_as_v05_with_the_rule_at_their_headway():
    assert pool.WATCH_GAP15 == G.GAP15 and pool.WATCH_GAP10 == G.GAP10
    assert pool.DRIVERS[G.GAP15] == pool.DRIVERS[pool.V05] == pool.DRIVERS[G.GAP10]
    assert G.HEADWAY == {G.GAP15: 1.5, G.GAP10: 1.}
