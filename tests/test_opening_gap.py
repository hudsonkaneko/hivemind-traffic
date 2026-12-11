"""traffic/opening_gap.py: the following bound behind a faster car that moved in close ahead (no SUMO)."""
import pytest

from traffic import opening_gap as G


def stage1(state, front):
    """environments/highway_stage1_env.acceleration_constraints' following bound, restated."""
    leader = max(0., state['speed'] + front['relative_speed_m_s'])
    safe = max(0., leader + .5 * (front['bumper_gap_m'] - 2.5 - 1.5 * state['speed']))
    return dict(speed_ceiling=50., following=(safe - state['speed']) / .1, lane_end=None)


def case(speed, leader, gap):
    state, front = dict(speed=speed), dict(bumper_gap_m=gap, relative_speed_m_s=leader - speed)
    return stage1(state, front), state, front


def test_faster_leader_with_stopping_room_is_eased_not_braked():
    bounds, state, front = case(20.1, 22.8, 25.8)            # traced: agent_102 behind sumo_122, 50% share
    assert bounds['following'] < -4.5
    out, ceiling, changed = G.soften(bounds, state, front)
    assert changed and out['following'] == G.SOFT_M_S2 and ceiling == G.SOFT_M_S2


def test_gap_shorter_than_stopping_room_keeps_the_environment_bound():
    bounds, state, front = case(18.46, 24.97, 3.2)           # traced: a car moving in 3 m ahead
    out, ceiling, changed = G.soften(bounds, state, front)
    assert not changed and out == bounds and ceiling == -4.5


def test_slower_leader_is_never_softened():
    bounds, state, front = case(20., 19.9, 30.)
    assert bounds['following'] < G.SOFT_M_S2
    out, ceiling, changed = G.soften(bounds, state, front)
    assert not changed and ceiling == -4.5


def test_mild_bounds_and_no_leader_are_untouched():
    bounds, state, front = case(20., 20., 40.)
    assert bounds['following'] > G.SOFT_M_S2
    assert G.soften(bounds, state, front)[2] is False
    free = dict(speed_ceiling=5., following=None, lane_end=None)
    out, ceiling, changed = G.soften(free, dict(speed=20.), None)
    assert not changed and ceiling == 2.


def test_another_bound_still_wins():
    bounds, state, front = case(20.1, 22.8, 25.8)
    bounds['lane_end'] = -3.5
    out, ceiling, changed = G.soften(bounds, state, front)
    assert changed and ceiling == -3.5


@pytest.mark.parametrize('leader_braking, expected', [(9., False), (4.5, True)])
def test_the_leader_braking_assumption_decides_the_middle_cases(leader_braking, expected):
    assert G.covered(20.1, 24.35, 15.5, leader_braking) is expected   # traced: agent_139 behind sumo_197
