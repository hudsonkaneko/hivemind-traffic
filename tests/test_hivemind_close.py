"""Hive-mind MAPPO plan v01, Phase 2: close following in the loop (the gap table switched on) and decision H-3's
following gate. No SUMO: a stand-in road for the driver's `_close`, and made-up records for the gate.

Decisions H-1 to H-3 are taken as recommended under the user's instruction of November 30, 2026 ("continue working
through the phases without needing my approval")."""
import pytest

from environments.hivemind_env import HivemindEnv
from traffic import hivemind_driver as D
from traffic import hivemind_follow_gate as F
from traffic import hivemind_gaps as GAPS
from traffic import v16_rule_expert_v11 as v11

ON = dict(enabled=True, short_gap_s=.6)
S = dict(GAPS.SETTINGS, **ON)


# --------------------------------------------------------------------------- the pure pieces

def test_a_car_eases_off_in_proportion_to_the_distance_the_car_behind_still_has_to_close():
    at = 2.5 + .6 * 26.                                             # the short gap at 26 m/s: 18.1 m
    assert GAPS.easing(60., 26., GAPS.TALKING, S) == 1.0            # far back: the most, `join_slow_m_s`
    assert GAPS.easing(at + 1., 26., GAPS.TALKING, S) == pytest.approx(.5)     # 1 m to close: 0.5 m/s
    assert GAPS.easing(at + .1, 26., GAPS.TALKING, S) == pytest.approx(.05)    # and it fades out: no switching
    assert GAPS.easing(at, 26., GAPS.TALKING, S) < 1e-9 and GAPS.easing(at - 2., 26., GAPS.TALKING, S) == 0.
    assert GAPS.easing(2.5 + 4.5 * 26., 26., GAPS.TALKING, S) == 0.            # 4.5 s back: too far to wait for
    assert GAPS.easing(60., 26., GAPS.SILENT, S) == 0. and GAPS.easing(60., 26., GAPS.HUMAN, S) == 0.
    assert GAPS.easing(None, None, None, S) == 0. and GAPS.easing(60., 26., GAPS.TALKING) == 0.   # nobody; off
    assert GAPS.easing(60., 26., GAPS.TALKING, dict(S, join_slow_m_s=2.)) == 2.0


def test_the_hard_braking_test_starts_once_a_line_has_formed_and_runs_its_seconds():
    test = dict(S, brake_test=(45., 3.))
    assert GAPS.brake_started(44.9, True, None, test) is None                 # before its time
    assert GAPS.brake_started(50., False, None, test) is None                 # nobody has closed up behind it yet
    assert GAPS.brake_started(52.3, True, None, test) == 52.3                 # the first decision it leads a line
    assert GAPS.brake_started(60., False, 52.3, test) == 52.3                 # once: the start is kept
    assert GAPS.brake_started(52.3, True, None, S) is None                    # no test set
    assert GAPS.testing_brake(52.3, 52.3, test) and GAPS.testing_brake(55.2, 52.3, test)
    assert not GAPS.testing_brake(55.3, 52.3, test) and not GAPS.testing_brake(52.2, 52.3, test)
    assert not GAPS.testing_brake(53., None, test) and not GAPS.testing_brake(53., 52.3, S)


# --------------------------------------------------------------------------- the driver's `_close`

class Road:
    """Cars in one lane, by position. Each car's context is its own-lane leader and follower."""

    def __init__(self, cars, time=10.):
        self.states = {name: dict(id=name, speed=speed, acceleration=0., length=4.8, pos=pos, x=0., y=pos)
                       for name, (pos, speed) in cars.items()}
        self.agents = sorted(a for a in cars if a.startswith('agent'))
        self.time, self.directory, self.maneuvers, self.task = time, 'episode-close', {}, 'cruise'
        self.merge_trackers, self.merging_ahead = {}, set()
        self.inbox = {a: {b: dict(time=time - .1, request=0., speed=self.states[b]['speed'])
                          for b in self.agents if b != a} for a in self.agents}

    def merge_distance(self, state):
        return 120. if state['id'] in self.merging_ahead else None

    def _context(self, agent):
        me = self.states[agent]

        def nearest(sign):
            others = [(sign * (o['pos'] - me['pos']), name) for name, o in self.states.items()
                      if name != agent and sign * (o['pos'] - me['pos']) > 0.]
            if not others:
                return None
            gap, name = min(others)
            return dict(id=name, bumper_gap_m=gap - 4.8, relative_speed_m_s=self.states[name]['speed'] - me['speed'])
        return dict(neighbors=dict(own=dict(front=nearest(1), rear=nearest(-1))))


def driver_on(road, **gaps):
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=dict(ON, **gaps)))
    driver._new_episode(road)
    return driver


def test_behind_a_talking_car_of_ours_it_follows_by_the_gap_table_and_v12s_own_terms_are_dropped():
    road = Road(dict(agent_0=(100., 26.), agent_1=(100. - 4.8 - 60., 26.)))       # 60 m behind: far over 0.6 s
    driver = driver_on(road)
    out = driver._close(road, 'agent_1', road.states['agent_1'])
    assert out['kind'] == GAPS.TALKING and out['gap_s'] == .6 and out['place'] == 1
    assert out['drop'] == pytest.approx(60.) and out['extra']['cacc'] > 0.         # it closes up
    assert 'ease' not in out
    # the environment's own target would hold today's gap, so the car aims at its free-road speed meanwhile
    road.states['agent_1']['allowed_speed'] = 26.8                               # the road's speed, no margin:
    assert driver._close(road, 'agent_1', road.states['agent_1'])['lift'] == 26.8   # what a free car aims at
    road.merging_ahead.add('agent_1')                                             # but not with its own merge ahead
    assert 'lift' not in driver._close(road, 'agent_1', road.states['agent_1'])
    road.merging_ahead.clear()
    driver._cacc['agent_1'] = out['extra']['cacc']                                # as after the first decision
    driver._close_log['short'] = 1
    lead = driver._close(road, 'agent_0', road.states['agent_0'])                 # the car ahead lets it:
    assert lead == dict(ease=1.0)                                                 # 1 m/s under its target
    road.states['agent_1']['pos'] = 100. - 4.8 - 19.1                             # 1 m still to close: it eases
    assert driver._close(road, 'agent_0', road.states['agent_0']) == dict(ease=pytest.approx(.5))   # less
    road.states['agent_1']['pos'] = 100. - 4.8 - 18.1                             # closed up: 2.5 m + 0.6 s x 26
    assert driver._close(road, 'agent_0', road.states['agent_0']) is None         # and the car ahead drives on
    before = out['extra']['cacc']
    held = driver._close(road, 'agent_1', road.states['agent_1'])
    # at the gap and the leader's speed the command's target is 0; the command moves there over one time gap
    assert held['extra']['cacc'] == pytest.approx(before * (1. - .1 / .6)) and driver._close_log['short'] == 2
    for _ in range(40):
        held = driver._close(road, 'agent_1', road.states['agent_1'])
    assert abs(held['extra']['cacc']) < .01
    assert driver.hive_report()['close_following']['easing'] == 2


def test_stale_messages_reopen_the_gap_and_a_human_driver_changes_nothing():
    road = Road(dict(agent_0=(100., 26.), agent_1=(100. - 4.8 - 18.1, 26.)))
    driver = driver_on(road)
    road.inbox['agent_1']['agent_0']['time'] = road.time - 1.                      # its leader went quiet 1 s ago
    out = driver._close(road, 'agent_1', road.states['agent_1'])
    assert out['kind'] == GAPS.SILENT and out['gap_s'] == 1.5 and -1.0 <= out['extra']['cacc'] < 0.
    road = Road(dict(main_3=(100., 20.), agent_1=(60., 26.), main_9=(40., 26.)))   # a human driver ahead and behind
    driver = driver_on(road)
    assert driver._close(road, 'agent_1', road.states['agent_1']) is None
    road = Road(dict(agent_0=(100., 26.), agent_1=(100. - 4.8 - 60., 26.), main_9=(100. - 4.8 - 60. - 4.8 - 20., 26.)))
    driver = driver_on(road)                                                      # a human driver 0.8 s behind:
    assert driver._close(road, 'agent_1', road.states['agent_1']) is None         # the normal gap ahead, by v12
    assert driver._close(road, 'agent_0', road.states['agent_0']) == dict(ease=1.0)
    road = Road(dict(agent_0=(100., 26.), agent_1=(100. - 4.8 - 60., 26.)))
    driver = driver_on(road)
    road.maneuvers['agent_0'] = dict()                                            # the leader is changing lanes
    assert driver._close(road, 'agent_1', road.states['agent_1']) is None


def test_the_line_is_limited_and_its_first_car_brakes_in_the_test():
    cars = {f'agent_{i}': (300. - i * (4.8 + 18.1), 26.) for i in range(10)}
    road = Road(cars, time=50.5)
    driver = driver_on(road, brake_test=(45., 3.))
    places = [driver._close(road, f'agent_{i}', road.states[f'agent_{i}']) for i in range(10)]
    assert places[0]['brake_test'] is True and places[0]['extra']['brake_test'] == -4.5    # the head of the line
    assert [p.get('place') for p in places[1:8]] == [1, 2, 3, 4, 5, 6, 7]
    assert all('brake_test' not in p for p in places[1:8])                        # the cars inside it do not
    assert places[8] is None or places[8].get('gap_s') is None                    # the ninth keeps the normal gap
    assert driver._brake_t == dict(agent_0=50.5, agent_8=50.5)                   # the ninth car heads the next line
    road.states['agent_1']['pos'] -= 40.                                          # the car behind falls back:
    road.time = 53.4
    assert driver._close(road, 'agent_0', road.states['agent_0'])['brake_test'] is True    # the test runs on
    road.time = 53.5
    assert 'brake_test' not in (driver._close(road, 'agent_0', road.states['agent_0']) or {})   # 3 s: over
    road.states['agent_1']['pos'] += 40.
    road.time = 60.
    assert 'brake_test' not in (driver._close(road, 'agent_0', road.states['agent_0']) or {})   # and only once
    road = Road(cars, time=44.)
    driver = driver_on(road, brake_test=(45., 3.))
    assert 'brake_test' not in (driver._close(road, 'agent_0', road.states['agent_0']) or {})   # before its time


def test_a_close_follower_aims_at_its_free_road_speed_and_nobody_else_does(monkeypatch):
    road = Road(dict(agent_0=(100., 26.), agent_1=(40., 26.)))
    driver = driver_on(road)
    monkeypatch.setattr(D.v12.RuleExpert, '_target', lambda self, env, agent, state: (25.8, 'v14'))
    assert driver._target(road, 'agent_1', road.states['agent_1']) == (25.8, 'v14')
    D._NOW['lift'] = 26.3
    try:
        assert driver._target(road, 'agent_1', road.states['agent_1']) == (26.3, 'close')
        D._NOW['lift'] = 24.
        assert driver._target(road, 'agent_1', road.states['agent_1']) == (25.8, 'v14')      # never a lower target
    finally:
        D._NOW.pop('lift', None)


def test_compose_drops_the_leader_the_gap_table_follows_and_lowers_an_easing_target(monkeypatch):
    seen = {}

    def fake(speed, measured, target, ceiling, *, leaders=(), extra=None, pull_away=False, merge=False):
        seen.update(target=target, leaders=list(leaders), extra=dict(extra or {}))
        return 0., {}
    monkeypatch.setattr(v11, 'compose', fake)
    leaders = [(26., 18.1, 0.), (20., 80., 0.)]
    D._NOW.update(extra=dict(cacc=.3), drop=18.1, ease=1.0)
    try:
        D.compose(26., 0., 26.5, 2., leaders=leaders, extra=dict(stop_line=1.))
    finally:
        for key in ('extra', 'drop', 'ease'):
            D._NOW.pop(key, None)
    assert seen['leaders'] == [(20., 80., 0.)] and seen['target'] == 25.5
    assert seen['extra'] == dict(stop_line=1., cacc=.3)
    D.compose(26., 0., 26.5, 2., leaders=leaders)                                 # nothing set: v11's own
    assert seen['leaders'] == leaders and seen['target'] == 26.5 and seen['extra'] == {}


def test_the_environment_takes_the_gap_table_from_the_driver_that_attaches():
    class Env:
        hive_driver, hive_gaps, _hive_row_loss, packet_loss = None, None, None, 0.

    class Driver:
        hive = dict(gaps=dict(ON))
    env = Env()
    HivemindEnv.hivemind_attach(env, Driver())
    assert env.hive_gaps == ON and env.hive_driver is not None
    Driver.hive = dict(gaps=None)
    HivemindEnv.hivemind_attach(env, Driver())
    assert env.hive_gaps is None
    Driver.hive = dict(gaps=dict(enabled=False))
    HivemindEnv.hivemind_attach(env, Driver())
    assert env.hive_gaps is None and env.packet_loss == 0. and env._hive_row_loss is None
    Driver.hive = dict(gaps=dict(ON, status_loss=.3))                             # lost status messages: V14's own
    HivemindEnv.hivemind_attach(env, Driver())                                    # packet loss, for this episode
    assert env.packet_loss == .3 and env._hive_row_loss == (0.,)
    Driver.hive = dict(gaps=dict(ON, status_loss=1.5))
    with pytest.raises(ValueError):
        HivemindEnv.hivemind_attach(env, Driver())


# --------------------------------------------------------------------------- decision H-3's gate

def step(t, car, speed, leader, gap, leader_speed):
    return (t, car, speed, leader, gap, leader_speed)


def test_behind_one_of_ours_the_limit_is_the_arithmetic_and_behind_a_human_driver_it_is_todays():
    ours = {'agent_0', 'agent_1', 'agent_2'}
    low = GAPS.min_gap_m(26., 26., S)                                            # 2.5 m + 0.3 s x 26 = 10.3 m
    steps = [step(1., 'agent_1', 26., 'agent_0', 18.1, 26.),                     # 0.6 s behind one of ours: fine
             step(2., 'agent_1', 26., 'agent_0', low + .5, 26.),
             step(1., 'agent_2', 26., 'main_3', 45., 26.),                       # 1.7 s behind a human driver: fine
             step(2., 'agent_2', 26., 'main_3', 60., 20.)]                       # closing at 6 m/s, 10 s away: fine
    cars = F.grade(steps, ours, ON)
    assert cars['agent_1']['passed'] and cars['agent_1']['margin_ours_m'] == pytest.approx(.5)
    assert cars['agent_1']['headway_ours_s'] == pytest.approx((low + .5) / 26., abs=1e-3)
    assert cars['agent_1']['behind_ours'] == 2 and cars['agent_1']['behind_human'] == 0
    assert cars['agent_2']['passed'] and cars['agent_2']['headway_human_s'] == pytest.approx(45. / 26., abs=1e-3)
    assert cars['agent_2']['ttc_human_s'] == pytest.approx(10.)
    bad = F.grade([step(1., 'agent_1', 26., 'agent_0', low - 1., 26.),           # under the arithmetic's gap
                   step(1., 'agent_2', 26., 'main_3', 30., 26.)], ours, ON)      # 1.15 s behind a human driver
    assert not bad['agent_1']['passed'] and bad['agent_1']['margin_ours_m'] == pytest.approx(-1.)
    assert not bad['agent_2']['passed'] and bad['agent_2']['worst_t'] is None
    quiet = F.grade([step(1., 'agent_1', 26., 'agent_0', 18.1, 26.)], ours, ON, talking=False)
    assert not quiet['agent_1']['passed']                                        # graded as today: 0.7 s is too close
    # with messages lost, a leader of ours is graded with the longer delay of a car that has only its sensors:
    # 2.5 m + 0.5 s x 26 = 15.5 m
    lossy = F.grade(steps[:2], ours, ON, lossy=True)
    assert not lossy['agent_1']['passed'] and lossy['agent_1']['margin_ours_m'] == pytest.approx(low + .5 - 15.5)
    assert F.grade(steps[:1], ours, ON, lossy=True)['agent_1']['passed']         # 18.1 m is over it
    assert cars['agent_1']['margin_silent_m'] == pytest.approx(low + .5 - 15.5)  # reported on every row
    assert cars['agent_1']['short_samples'] == 2                                  # both samples are under 1 s
    assert F.summary(cars) == dict(cars=2, passed=2, behind_ours=2, behind_human=2,
                                   headway_human_s=pytest.approx(1.731), ttc_human_s=pytest.approx(10.),
                                   margin_ours_m=pytest.approx(.5), margin_silent_m=pytest.approx(-4.7),
                                   headway_ours_s=pytest.approx(.415), gap_ours_m=pytest.approx(10.8),
                                   short_seconds=.2, short_mean_headway_s=pytest.approx((18.1 + 10.8) / 26. / 2., abs=1e-3))


def test_the_verdict_replaces_only_the_headway_and_time_to_collision_checks():
    checks = dict(measured=True, completed_route=True, peak_jerk=True, interventions=True, headway_ttc_coverage=True,
                  headway=False, ttc=True)
    gate = dict(passed=False, failures=['per_car_route_comfort_or_control'],
                per_car=dict(agent_1=dict(checks=checks, passed=False),
                             agent_2=dict(checks=dict(checks, headway=True), passed=True)))
    following = dict(agent_1=dict(passed=True), agent_2=dict(passed=True))
    assert F.verdict(gate, following) == dict(passed=True, failures=[], changed=['agent_1'])
    jerky = dict(gate, per_car=dict(agent_1=dict(checks=dict(checks, peak_jerk=False), passed=False)))
    assert F.verdict(jerky, following)['failures'] == ['per_car_route_comfort_or_control']   # another check stands
    merged = dict(gate, failures=['rolling_merge_quality', 'per_car_route_comfort_or_control'])
    assert F.verdict(merged, following) == dict(passed=False, failures=['rolling_merge_quality'], changed=['agent_1'])
    under = dict(agent_1=dict(passed=False), agent_2=dict(passed=True))
    assert F.verdict(gate, under)['failures'] == ['per_car_route_comfort_or_control']


def test_a_journal_is_read_into_following_samples():
    def entry(speed, front):
        return dict(flow_context=dict(corridors=dict(own=dict(front=front))),
                    v04_reward_audit=dict(pre_action=dict(ego_state=dict(speed=speed))))
    lines = [dict(time=1.1, agents=dict(agent_0=entry(26., None),
                                        agent_1=entry(25., dict(id='agent_0', bumper_gap_m=18., relative_speed_m_s=1.)))),
             dict(time=1.2, agents=dict(agent_1=entry(25.1, dict(id='main_3', bumper_gap_m=40., relative_speed_m_s=-5.)),
                                        main_9=entry(20., dict(id='agent_1', bumper_gap_m=9., relative_speed_m_s=0.))))]
    steps = F.read_steps(lines, {'agent_0', 'agent_1'})
    assert steps == [(1., 'agent_1', 25., 'agent_0', 18., 26.), (1.1, 'agent_1', 25.1, 'main_3', 40., pytest.approx(20.1))]
