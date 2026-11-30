"""Hive-mind MAPPO plan v01, Phase 1: the gap table (traffic/hivemind_gaps.py). Arithmetic and a kinematic line of
cars: no SUMO, no physics. The table is switched off until decisions H-1 to H-3 are answered."""
import pytest

from environments.highway_stage1_env import acceleration_constraints
from traffic import hivemind_gaps as G

V60 = 26.8224                                   # 60 mph
ON = dict(G.SETTINGS, enabled=True)


def test_the_table_is_off_until_the_user_decides():
    assert G.SETTINGS['enabled'] is False
    for leader in (G.TALKING, G.SILENT, G.HUMAN):
        assert G.time_gap(leader) == 1.5


def test_who_is_ahead():
    ours = {'agent_0', 'agent_1'}
    assert G.kind('agent_1', ours, .1) == G.TALKING and G.kind('agent_1', ours, .2) == G.TALKING
    assert G.kind('agent_1', ours, .3) == G.SILENT and G.kind('agent_1', ours, None) == G.SILENT
    assert G.kind('main_3', ours, .1) == G.HUMAN and G.kind('slow_leader', ours, None) == G.HUMAN


def test_the_table_when_on():
    assert G.time_gap(G.TALKING, s=ON) == .6
    assert G.time_gap(G.SILENT, s=ON) == 1.5 and G.time_gap(G.HUMAN, s=ON) == 1.5
    assert G.time_gap(G.TALKING, human_close_behind=True, s=ON) == 1.5        # room ahead when a human is close behind
    assert G.time_gap(G.TALKING, place=7, s=ON) == .6 and G.time_gap(G.TALKING, place=8, s=ON) == 1.5   # lines of 8


def test_place_in_line_and_a_human_close_behind():
    assert G.line_place([]) == 0 and G.line_place([G.HUMAN]) == 0
    assert G.line_place([G.TALKING, G.TALKING, G.SILENT, G.TALKING]) == 2
    assert G.human_close_behind(G.HUMAN, 1.2) and not G.human_close_behind(G.HUMAN, 1.6)
    assert not G.human_close_behind(G.TALKING, .6) and not G.human_close_behind(G.HUMAN, None)


@pytest.mark.parametrize('speed, relative, gap', [(20., 0., 40.), (26.8, -3., 30.), (12., 2., 8.), (5., -5., 3.)])
def test_switched_off_the_bound_is_the_environments_own(speed, relative, gap):
    state = dict(speed=speed, allowed_speed=40.)
    bounds, _ = acceleration_constraints(state, dict(bumper_gap_m=gap, relative_speed_m_s=relative), None)
    leader = max(0., speed + relative)
    for who in (G.TALKING, G.SILENT, G.HUMAN):
        assert G.following_bound(speed, leader, gap, who) == bounds['following']
    assert G.following_bound(speed, leader, gap, G.HUMAN, ON) == bounds['following']       # never changed for humans


def test_the_braking_arithmetic_at_60_mph():
    assert G.min_gap_m(V60, V60) == pytest.approx(2.5 + .3 * V60)            # 10.5 m, 0.39 s: the plan's table
    assert G.min_gap_m(V60, V60) / V60 == pytest.approx(.393, abs=.001)
    assert G.safe_speed(V60, G.min_gap_m(V60, V60)) == pytest.approx(V60)
    assert G.min_gap_m(V60, V60, delay_s=.5) == pytest.approx(2.5 + .5 * V60)
    assert G.min_gap_m(V60, 20.) == pytest.approx(2.5 + .3 * V60 + (V60 ** 2 - 400.) / 9.)
    assert G.safe_speed(0., 2.5) == 0. and G.safe_speed(0., 1.) == 0.


@pytest.mark.parametrize('leader_speed, gap', [(V60, 18.6), (V60, 10.6), (15., 12.), (0., 30.), (20., 60.)])
def test_a_follower_at_the_safe_speed_stops_behind_a_leader_braking_as_hard_as_it_can(leader_speed, gap):
    """Both brake at 4.5 m/s^2; the follower starts 0.3 s later. It must never come closer than the standstill gap."""
    v, u, x, lead = G.safe_speed(leader_speed, gap), leader_speed, 0., gap
    closest, t, dt = gap, 0., .001
    while v > 0. or u > 0.:
        u = max(0., u - 4.5 * dt)
        lead += u * dt
        if t >= .3:
            v = max(0., v - 4.5 * dt)
        x += v * dt
        closest = min(closest, lead - x)
        t += dt
    assert closest >= 2.5 - .02


def test_the_bound_when_on():
    assert G.following_bound(V60, V60, 18.6, G.TALKING, ON) > 0.              # 0.6 s behind one of ours: no braking
    # the bound allows one decision more than the arithmetic's 0.3 s, because it acts one decision late: its edge
    # at 60 mph is 2.5 m + 0.4 s x speed (13.2 m), where the arithmetic's smallest gap is 10.5 m
    edge = 2.5 + .4 * V60
    assert G.following_bound(V60, V60, edge, G.TALKING, ON) == pytest.approx(0., abs=1e-6)
    assert G.following_bound(V60, V60, edge - 1., G.TALKING, ON) < 0. < G.following_bound(V60, V60, edge + 1., G.TALKING, ON)
    assert G.following_bound(V60, V60, edge, G.TALKING, dict(ON, bound_step_s=0.)) > 0.
    assert G.following_bound(V60, V60, 18.6, G.SILENT, ON) > 0.               # still safe on sensors alone (0.5 s)
    assert G.following_bound(V60, V60, 18.6, G.HUMAN, ON) < -4.5              # today's 1.5 s line behind a human
    assert G.following_bound(V60, V60, 14., G.SILENT, ON) < 0. < G.following_bound(V60, V60, 14., G.TALKING, ON)


def brake_hard(t):
    return 0. if t < 5. else -4.5


def wave(t):
    return -2. if 5. <= t < 9. else 0.           # MAPPO v03's braking-wave test


@pytest.mark.parametrize('delay', [1, 2, 3])
def test_b1_a_line_of_eight_holds_0p6_s_at_60_mph(delay):
    line = G.Line(8, V60, .6, delay_steps=delay)
    gaps = line.run(lambda t: 0., 60.)
    assert not line.contact and min(line.hardest) > -1e-6
    assert all(g == pytest.approx(2.5 + .6 * V60, abs=1e-6) for g in gaps)


@pytest.mark.parametrize('delay', [1, 2, 3])
def test_b2_the_first_car_brakes_as_hard_as_it_can(delay):
    line = G.Line(8, V60, .6, delay_steps=delay)
    line.run(brake_hard, 30.)
    assert not line.contact and line.min_gap >= 2.5 and max(line.v) == 0.
    assert all(a >= -4.5 for a in line.hardest)


@pytest.mark.parametrize('delay', [1, 2, 3])
def test_b3_a_braking_wave_shrinks_down_the_line(delay):
    line = G.Line(8, V60, .6, delay_steps=delay)
    line.run(wave, 60.)
    assert not line.contact
    assert all(later >= earlier - 1e-3 for earlier, later in zip(line.hardest, line.hardest[1:]))
    assert line.hardest[0] == -2. and line.hardest[-1] > -2.


def test_c3_when_messages_stop_the_line_reopens_gently():
    line = G.Line(8, V60, .6, silent_from=5.)
    gaps = line.run(lambda t: 0., 60.)
    assert not line.contact and min(line.hardest) >= -1.0 - 1e-9              # never harder than 1.0 m/s^2
    assert all((g - 2.5) / v == pytest.approx(1.5, abs=.02) for g, v in zip(gaps, line.v[1:]))


def test_c3_messages_stop_and_then_the_first_car_brakes_hard():
    line = G.Line(8, V60, .6, silent_from=5.)
    line.run(lambda t: 0. if t < 5.5 else -4.5, 40.)
    assert not line.contact and line.min_gap >= 2.5 - 1e-6


def test_shorter_gaps_also_hold_in_this_arithmetic():
    """0.4 s and 0.3 s pass the same line checks here. That is this arithmetic, where a car responds within one
    0.1 s step; the plan tries them in SUMO only after 0.6 s has passed there."""
    for gap_s in (.4, .3):
        for lead in (brake_hard, wave):
            line = G.Line(8, V60, gap_s, delay_steps=3)
            line.run(lead, 60.)
            assert not line.contact and line.min_gap >= 2.5


def test_cacc_is_clipped_to_the_cars_limits():
    assert G.cacc(0., 20., 0., 20., -9., 14.5, .6) >= -4.5
    assert G.cacc(2., 10., 0., 30., 2., 200., .6) == 2.0
    assert G.cacc(0., 20., 0., 20., 0., 2.5 + .6 * 20., .6) == 0.              # at the gap, same speed: nothing to do
