"""Hive-mind showcase, the close line (the user, December 2, 2026: "Yes, build it"): staged traffic, the gap table's
0.1 s allowance and its eased rule for a radio that stops, status messages that arrive late or not at all, and the
runner that measures each SUMO check from its recording. No SUMO here: stand-in roads, a made-up recording and the
gap module's line arithmetic."""
import json
import math
import xml.etree.ElementTree as ET

import pytest

from environments.hivemind_env import HivemindEnv, _Held, pair_constraints
from experiments import hivemind_line as L
from experiments import hivemind_pool as HP
from traffic import hivemind_driver as D
from traffic import hivemind_gaps as GAPS
from traffic import hivemind_la_site as SITE
from traffic import hivemind_scenarios as SC
from traffic import hivemind_stage as ST
from traffic.highway_v05_demand import MAIN_ROUTE, PROFILES

CLOSE = dict(GAPS.SETTINGS, **HP.DRIVERS[HP.CLOSE]['gaps'])
V = 26.82


# --------------------------------------------------------------------------- the allowance and the eased rule

def test_the_close_line_allows_a_tenth_of_a_second_and_sits_under_8_m_at_60_mph():
    assert CLOSE['delay_s'] == .1 and CLOSE['short_gap_s'] == .2 and CLOSE['stale_ease_m_s2'] == 1.5
    gap = CLOSE['standstill_m'] + CLOSE['short_gap_s'] * V
    assert gap == pytest.approx(7.864)                                            # 1.6 car lengths
    assert GAPS.following_bound(V, V, gap, GAPS.TALKING, CLOSE) == pytest.approx(0., abs=1e-6)   # the bound's own gap
    earlier = dict(GAPS.SETTINGS, enabled=True)                                   # 0.3 s allowed: not at this gap
    assert GAPS.following_bound(V, V, gap, GAPS.TALKING, earlier) < -4.5
    assert GAPS.SETTINGS['stale_ease_m_s2'] is None and GAPS.SETTINGS['members'] is None    # off for every earlier id
    assert GAPS.SETTINGS['status_delay_steps'] is None and GAPS.SETTINGS['status_silent'] is None


def test_a_car_that_stops_hearing_its_leader_opens_the_gap_firmly_not_as_hard_as_it_can():
    gap = 2.5 + .2 * V
    hard = dict(CLOSE, stale_ease_m_s2=None)
    assert GAPS.following_bound(V, V, gap, GAPS.SILENT, hard) < -4.5              # the earlier rule: at once
    assert GAPS.following_bound(V, V, gap, GAPS.SILENT, CLOSE) == -1.5            # for the radio's sake: 1.5 m/s^2
    # a leader that really brakes is still answered in full: the talking bound reads the measured speeds
    braking = GAPS.following_bound(V, V - 2., gap, GAPS.SILENT, CLOSE)
    assert braking == GAPS.following_bound(V, V - 2., gap, GAPS.TALKING, CLOSE) < -4.5
    # once the gap is what sensors alone allow, the silent bound is the bound again
    far = 2.5 + .5 * V + 3.
    assert GAPS.following_bound(V, V, far, GAPS.SILENT, CLOSE) == GAPS.following_bound(V, V, far, GAPS.SILENT, hard) > 0.
    # and a little inside it, the bound asks only for what closes the difference
    near = 2.5 + .5 * V - .02
    assert -1.5 < GAPS.following_bound(V, V, near, GAPS.SILENT, CLOSE) < 0.
    assert GAPS.reopen(0., V, 0., V, gap, CLOSE) == -1.5                          # the driver's own command follows


def test_a_quiet_radio_is_answered_gradually_so_a_lost_message_or_two_costs_almost_nothing():
    gap = 2.5 + .2 * V
    assert CLOSE['stale_ramp_s'] == .5 and CLOSE['fresh_s'] == .2
    assert GAPS.stale_share(.2, CLOSE) == 0. and GAPS.stale_share(.45, CLOSE) == pytest.approx(.5)
    assert GAPS.stale_share(.7, CLOSE) == pytest.approx(1.) and GAPS.stale_share(3., CLOSE) == 1.
    assert GAPS.stale_share(None, CLOSE) == 1. and GAPS.stale_share(.3, dict(CLOSE, stale_ramp_s=None)) == 1.
    assert GAPS.following_bound(V, V, gap, GAPS.SILENT, CLOSE, .3) == pytest.approx(-.3)     # two lost in a row
    assert GAPS.following_bound(V, V, gap, GAPS.SILENT, CLOSE, .8) == -1.5                   # it has really stopped
    assert GAPS.following_bound(V, V - 2., gap, GAPS.SILENT, CLOSE, .3) < -4.5               # a braking leader: in full
    assert GAPS.reopen(0., V, 0., V, gap, CLOSE, .3) == pytest.approx(-.3)
    assert GAPS.reopen(0., V, 0., V, gap, CLOSE, .8) == -1.5
    earlier = dict(GAPS.SETTINGS, enabled=True)                                   # the earlier ids: nothing changes
    assert GAPS.following_bound(26., 26., 18.1, GAPS.SILENT, earlier, .3) == \
        GAPS.following_bound(26., 26., 18.1, GAPS.SILENT, earlier)
    assert GAPS.reopen(0., 26., 0., 26., 12., earlier, .3) == GAPS.reopen(0., 26., 0., 26., 12., earlier)
    assert GAPS.SETTINGS['stale_ramp_s'] is None and GAPS.SETTINGS['line_easing'] == 'each'


def test_the_line_arithmetic_holds_eight_cars_at_the_close_gap_through_the_hardest_braking():
    line = GAPS.Line(8, V, .2, dict(delay_s=.1))
    line.run(lambda t: 0., 20.)
    assert min(line.x[i] - line.x[i + 1] for i in range(7)) == pytest.approx(7.864, abs=.01)
    line.run(lambda t: -4.5 if t < 23. - 1e-9 else 0., 25.)
    assert not line.contact and line.min_gap > 5.
    assert line.hardest[0] == -4.5 and all(a > b - 1e-9 for a, b in zip(line.hardest[1:], line.hardest))   # it eases
    assert L.expected('brake')['steady_gap_m'] == 7.86 and L.expected('brake')['smallest_gap_m'] > 5.


def test_one_silent_car_splits_the_line_gently_and_the_earlier_rule_brakes_at_once():
    eased = GAPS.Line(8, V, .2, dict(delay_s=.1, stale_ease_m_s2=1.5), silent_from=20., silent={3})
    gaps = eased.run(lambda t: 0., 80.)
    assert min(eased.hardest) == pytest.approx(-1.5) and not eased.contact
    assert eased.hardest[:4] == pytest.approx([0., 0., 0., 0.], abs=1e-9)         # the cars ahead never notice
    assert gaps[3] == pytest.approx(2.5 + 1.5 * V, abs=.5)                        # behind the silent car: 1.5 s again
    assert all(g == pytest.approx(7.864, abs=.05) for i, g in enumerate(gaps) if i != 3)      # the rest stay close
    hard = GAPS.Line(8, V, .2, dict(delay_s=.1), silent_from=20., silent={3})
    hard.run(lambda t: 0., 30.)
    assert min(hard.hardest) == -4.5
    found = L.expected('silent')
    assert found['opened_after_s'] <= L.LIMITS['open_s'] and min(found['hardest_m_s2']) >= -L.LIMITS['ease_m_s2']
    assert min(found['lowest_m_s']) >= L.LIMITS['lowest_m_s'] and L.expected('silent-hard')['hardest_m_s2'][4] == -4.5


# --------------------------------------------------------------------------- staged traffic

class Graph:
    """A stand-in road: five through lanes and an auxiliary lane on the right, on every edge of the main route."""
    through_lanes = 5

    def __init__(self, length=407.8, limit=26.82):
        self.edges, self.lanes, self.speed_limits = {}, {}, {}
        for edge in MAIN_ROUTE:
            self.edges[edge] = [f'{edge}_{i}' for i in range(6)]
            for i, lane in enumerate(self.edges[edge]):
                self.lanes[lane] = dict(length=length, index=i, edge=edge)
                self.speed_limits[lane] = limit

    def identity(self, lane):
        index = self.lanes[lane]['index'] - 1
        return dict(kind='through', index_from_right=index) if index >= 0 else dict(kind='auxiliary')

    def distances(self, lane, position, route):
        return {other: 0. for other in self.lanes}


def scene(index=1):
    name, groups, _, _ = SC.STAGES[index]
    return dict(schema=ST.SCHEMA, name=name, speed_m_s=SC.STAGE_SPEED_M_S, groups=[dict(g) for g in groups])


def test_a_scene_names_its_cars_and_only_its_line_follows_closely():
    stage = scene()
    assert ST.counts(stage) == (16, 16) and ST.counts(scene(0)) == (8, 8)
    names = ST.ids(stage)
    assert names['line'] == tuple(f'agent_{i}' for i in range(8))
    assert names['left'] == tuple(f'agent_{i}' for i in range(8, 12))
    assert names['right'] == tuple(f'agent_{i}' for i in range(12, 16))
    assert ST.members(stage) == names['line']
    human = dict(stage, groups=stage['groups'][:1] + [dict(name='human', lane=1, cars=2, front_m=300., gap_s=2.,
                                                            profile='native_cautious')])
    assert ST.ids(human)['human'] == ('stage_human_0', 'stage_human_1') and ST.counts(human) == (8, 10)


def test_the_line_starts_at_the_rules_gap_and_the_cars_beside_it_at_the_ordinary_one():
    rows = ST.layout(Graph(), scene())
    line = [r for r in rows if r['group'] == 'line']
    assert [r['vehicle_id'] for r in line] == [f'agent_{i}' for i in range(8)]
    assert line[0]['position'] == 390. and line[0]['lane_id'] == 'sb1_3' and line[0]['lane'] == 3    # the middle lane
    pitch = 4.8 + 2.5 + .2 * 26.                                                  # a car and a 7.7 m gap
    assert all(a['position'] - b['position'] == pytest.approx(pitch) for a, b in zip(line, line[1:]))
    assert all(r['speed'] == 26. and r['controlled'] and r['close'] and r['depart'] == 0. for r in line)
    left = [r for r in rows if r['group'] == 'left']
    assert left[0]['lane_id'] == 'sb1_4' and not left[0]['close']
    assert left[0]['position'] - left[1]['position'] == pytest.approx(4.8 + 2.5 + 1.8 * 26.)   # 49.3 m apart
    right = [r for r in rows if r['group'] == 'right']
    assert right[0]['lane_id'] == 'sb1_2' and right[0]['position'] == 363.                     # half a place back
    assert min(r['position'] for r in rows) >= 10. and len(rows) == 16


def test_the_scene_is_written_in_the_benchmarks_format_with_insertion_checks_off_for_the_line_only(tmp_path):
    path = tmp_path / 'routes.rou.xml'
    manifest = ST.write(path, Graph(), scene(), controlled_count=16, total_vehicles=16, speed_limit_m_s=26.8224,
                        horizon_seconds=45., seed=7406002)
    root = ET.parse(path).getroot()
    assert {child.tag for child in root} == {'vType', 'route', 'vehicle'}         # what the trip ledger accepts
    types = {v.get('id'): v for v in root.findall('vType')}
    assert set(types) == {'controlled', *PROFILES}
    assert types['controlled'].get('carFollowModel') == 'Krauss' and types['controlled'].get('minGap') == '2.5'
    assert types['native_cautious'].get('tau') == '2.0' and types['native_cautious'].get('carFollowModel') == 'IDM'
    assert root.find('route').get('edges') == ' '.join(MAIN_ROUTE)
    cars = root.findall('vehicle')
    assert len(cars) == 16 and all(c.get('depart') == '0.0' and c.get('departEdge') == '0' for c in cars)
    positions = [float(c.get('departPos')) for c in cars]
    assert positions == sorted(positions, reverse=True)                           # front to back
    off = {c.get('id') for c in cars if c.get('insertionChecks') == 'none'}
    assert off == {f'agent_{i}' for i in range(8)}
    assert all(c.get('insertionChecks') is None for c in cars if c.get('id') not in off)
    assert all(c.get('type') == 'controlled' and c.get('departSpeed') == '26.0' for c in cars)
    first = next(c for c in cars if c.get('id') == 'agent_0')
    params = {p.get('key'): p.get('value') for p in first.findall('param')}
    assert params == {'research.origin': 'main', 'research.population_slot': 'line_0',
                      'research.initial_cohort': 'true'}
    assert manifest.scenario['staged'] is True and manifest.scenario['close_members'] == [f'agent_{i}' for i in range(8)]
    assert 'Not a benchmark row' in manifest.scenario['description']
    assert sum(r['controlled'] for r in manifest) == 16 and all(r['initial_cohort'] for r in manifest)


def test_a_scene_that_cannot_be_staged_is_refused(tmp_path):
    stage = scene()
    with pytest.raises(ValueError, match='declares'):                             # the row's counts must be its own
        ST.write(tmp_path / 'a.xml', Graph(), stage, controlled_count=8, total_vehicles=16)
    with pytest.raises(ValueError, match='would start'):                          # the line runs off the edge's start
        ST.layout(Graph(length=90.), dict(stage, groups=[dict(stage['groups'][0], front_m=70.)]))
    with pytest.raises(ValueError, match='1.5 s or more'):                        # SUMO's checks are on for these
        ST.check(dict(stage, groups=[dict(name='near', lane=1, cars=2, front_m=200., gap_s=.6)]))
    with pytest.raises(ValueError, match='through lanes'):
        ST.layout(Graph(), dict(stage, groups=[dict(stage['groups'][0], lane=5)]))
    with pytest.raises(ValueError, match='limit'):
        ST.layout(Graph(limit=20.), stage)
    with pytest.raises(ValueError, match='only cars of ours'):
        ST.check(dict(stage, groups=[dict(stage['groups'][0], profile='native_cautious')]))
    with pytest.raises(ValueError, match='lanes'):                                # two groups in one lane
        ST.check(dict(stage, groups=[stage['groups'][0], dict(stage['groups'][1], lane=2)]))
    with pytest.raises(ValueError, match='schema'):
        ST.check(dict(stage, schema='other'))
    with pytest.raises(ValueError, match='Unknown group keys'):
        ST.check(dict(stage, groups=[dict(stage['groups'][0], speed=3.)]))


def test_the_staged_rows_are_the_cruise_case_with_the_scene_and_no_lost_messages():
    base = dict(case=dict(id=SC.CRUISE, task='cruise', through_lanes=5), controlled_count=8, total_vehicles=8,
                seed=6952001, packet_loss=.1, horizon_steps=2000, speed_limit_m_s=26.8224, communication='local',
                difficulty=2, traffic_mode='initial')
    i110 = dict(case=dict(id=SC.I110, task='merge', through_lanes=4), controlled_count=8, total_vehicles=16,
                seed=6900019, packet_loss=0., horizon_steps=800, speed_limit_m_s=18., communication='local',
                difficulty=2, traffic_mode='initial')
    rows = SC.build(dict(validation_rows=[dict(case=dict(id='other')), base, i110]), SC.STAGE_SET)
    assert [r['scenario'] for r in rows] == ['L1-close-line', 'L1-close-line-beside', 'M1-line-merge',
                                             'M2-la-line-merge']
    assert [(r['controlled_count'], r['total_vehicles']) for r in rows] == [(8, 8), (16, 16), (8, 8), (8, 8)]
    assert all(7400001 <= r['seed'] <= 7499999 and r['packet_loss'] == 0. for r in rows)
    # 45 s of checks; 25 s for the picture; the merge; the merge on the LA model
    assert [r['horizon_steps'] for r in rows] == [450, 250, 320, 330]
    line = rows[:2]
    assert all(r['case']['id'].startswith(SC.CRUISE + '-staged-') and r['case']['task'] == 'cruise' for r in line)
    assert base['packet_loss'] == .1 and 'stage' not in base                      # the case's own row is untouched
    assert SC.STAGE_SET in SC.ROW_SETS and SC.STAGE_SET in HP.P.ROW_SETS
    assert len({r['seed'] for r in rows}) == 4
    assert ST.members(rows[0]['stage']) == ST.members(rows[1]['stage'])           # the same line in both
    merge = rows[2]                                                               # piece 3: the I-110 lane end
    assert merge['case']['id'] == SC.I110 + '-staged-M1-line-merge' and merge['case']['task'] == 'merge'
    assert merge['speed_limit_m_s'] == 18. and merge['stage']['speed_m_s'] == 17.5 and 'stage' not in i110
    la = rows[3]                                                                  # the same on the LA model
    case = la['case']
    assert case['id'] == SC.LA_SITE + '-staged-M2-la-line-merge' and case['task'] == 'merge'
    assert (case['network'], case['network_sha256'], case['through_lanes']) == (SITE.NETWORK, SITE.NETWORK_SHA256, 1)
    assert case['road_model'] == 'highway_usd/la_10_110' and case['geometry_version'] == SITE.GEOMETRY_VERSION
    assert case['corridor'] == SITE.SITE_ID == SC.LA_SITE and case['geometry_note'] == SITE.GEOMETRY_NOTE
    assert la['speed_limit_m_s'] == 20. and la['stage']['speed_m_s'] == 19.5 and la['communication'] == 'local'


# --------------------------------------------------------------------------- the driver ids and the pool

def test_the_close_line_ids_are_driver_v05_with_the_close_gap_and_one_check_each():
    base = HP.DRIVERS[HP.CLOSE]
    assert {k: v for k, v in base.items() if k != 'gaps'} == HP.DRIVERS[HP.V05]
    assert base['gaps'] == dict(enabled=True, join_slow_m_s=2., short_gap_s=.2, delay_s=.1, stale_ease_m_s2=1.5,
                                stale_ramp_s=.5, line_easing='head', line_ahead=True, k_gap=.5, k_speed=3.)
    assert HP.DRIVERS[HP.CLOSE + '-brake']['gaps']['brake_test'] == (20., 3.)
    assert HP.DRIVERS[HP.CLOSE + '-brake-late']['gaps']['status_delay_steps'] == 1
    lossy = HP.DRIVERS[HP.CLOSE + '-brakefirst-loss10']['gaps']
    assert lossy['status_loss'] == .1 and lossy['brake_car'] == 'agent_0' and HP.CLOSE + '-brake-loss10' not in HP.DRIVERS
    assert GAPS.SETTINGS['brake_car'] is None and 'brake_car' not in HP.DRIVERS[HP.CLOSE + '-brake']['gaps']
    assert HP.DRIVERS[HP.CLOSE + '-silent']['gaps']['status_silent'] == (('agent_3',), 20.)
    assert HP.DRIVERS[HP.CLOSE + '-silent-hard']['gaps']['stale_ease_m_s2'] is None
    assert len(HP.DRIVERS[HP.CLOSE + '-silent-all']['gaps']['status_silent'][0]) == 8
    assert all(check['driver'] in HP.DRIVERS for check in L.CHECKS.values())
    assert HP.DRIVERS[HP.V04 + '-gap06']['gaps'] == dict(enabled=True, join_slow_m_s=2., short_gap_s=.6)   # untouched
    D.RuleExpert(lambda: None, record=False, hive=HP.hive_settings(HP.CLOSE + '-silent', {}))   # settings are known


def test_on_a_staged_row_only_the_scenes_line_follows_closely(monkeypatch):
    row = dict(seed=7406002, stage=scene())
    settings = HP.hive_settings(HP.CLOSE, row)
    assert settings['gaps']['members'] == tuple(f'agent_{i}' for i in range(8)) and settings['seed'] == 7406002
    assert 'members' not in HP.DRIVERS[HP.CLOSE]['gaps']                          # the id's own settings are not edited
    assert 'members' not in HP.hive_settings(HP.CLOSE, dict(seed=1))['gaps']      # a row with no scene: every car
    assert 'gaps' not in HP.hive_settings(HP.V05, row)                            # a driver with no gap table

    class Env:
        hive_stage = None
    monkeypatch.setitem(HP._ORIGINAL, 'env_for', lambda cfg, row, directory, env_class=None, **extra: Env())
    assert HP._env_for({}, row, 'somewhere').hive_stage == row['stage']
    assert HP._env_for({}, dict(seed=1), 'somewhere').hive_stage is None


class Road:
    """Cars in one lane, by position. Each car's context is its own-lane leader and follower."""

    def __init__(self, cars, time=10.):
        self.states = {name: dict(id=name, speed=speed, acceleration=0., length=4.8, pos=pos, x=0., y=pos)
                       for name, (pos, speed) in cars.items()}
        self.agents = sorted(a for a in cars if a.startswith('agent'))
        self.time, self.directory, self.maneuvers, self.task = time, 'episode-line', {}, 'cruise'
        self.merge_trackers = {}
        self.inbox = {a: {b: dict(time=time - .1, request=0., speed=self.states[b]['speed'])
                          for b in self.agents if b != a} for a in self.agents}

    def merge_distance(self, state):
        return None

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


def test_a_car_of_ours_outside_the_line_drives_by_the_ordinary_rule_and_is_not_followed_closely():
    pitch = 4.8 + 2.5 + .2 * 26.
    road = Road(dict(agent_9=(300. + pitch, 26.), agent_0=(300., 26.), agent_1=(300. - pitch, 26.),
                     agent_8=(300. - pitch - 4.8 - 60., 26.)))
    gaps = dict(HP.DRIVERS[HP.CLOSE]['gaps'], members=('agent_0', 'agent_1'))
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=gaps))
    driver._new_episode(road)
    assert driver._close(road, 'agent_8', road.states['agent_8']) is None         # not in the line: v12's own rule
    assert driver._close(road, 'agent_0', road.states['agent_0']) is None         # behind a car outside the line
    inside = driver._close(road, 'agent_1', road.states['agent_1'])               # behind the line's own car
    assert inside['kind'] == GAPS.TALKING and inside['gap_s'] == .2 and inside['place'] == 1
    road.states['agent_8']['pos'] = 300. - 2 * pitch                              # any other car close behind it, as
    assert driver._close(road, 'agent_1', road.states['agent_1']) is None         # a human driver: the normal gap ahead
    road.states['agent_8']['pos'] = 300. - pitch - 4.8 - 60.
    everyone = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.CLOSE]['gaps']))
    everyone._new_episode(road)
    assert everyone._close(road, 'agent_8', road.states['agent_8'])['gap_s'] == .2      # with no members: every car


def test_with_a_car_named_the_braking_test_is_that_cars_only():
    pitch = 4.8 + 2.5 + .2 * 26.
    road = Road(dict(agent_0=(300., 26.), agent_1=(300. - pitch, 26.), agent_2=(300. - 2 * pitch, 26.)), time=20.5)
    road.inbox['agent_1']['agent_0']['time'] = road.time - 1.                     # the second car lost its leader's
    gaps = dict(HP.DRIVERS[HP.CLOSE]['gaps'], brake_test=(20., 3.))               # messages: for a moment it leads
    every = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=gaps))
    every._new_episode(road)
    assert every._close(road, 'agent_1', road.states['agent_1'])['brake_test'] is True      # ...and ran its own test
    named = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=dict(gaps, brake_car='agent_0')))
    named._new_episode(road)
    assert 'brake_test' not in named._close(road, 'agent_1', road.states['agent_1'])
    road.inbox['agent_1']['agent_0']['time'] = road.time - .1                     # heard again: the first car leads
    assert named._close(road, 'agent_0', road.states['agent_0'])['brake_test'] is True       # the test is its only
    assert 'brake_test' not in named._close(road, 'agent_1', road.states['agent_1'])


def test_only_the_first_car_of_a_line_eases_off_for_a_car_that_has_fallen_behind():
    pitch = 4.8 + 2.5 + .2 * 26.
    cars = dict(agent_0=(300., 26.), agent_1=(300. - pitch, 26.), agent_2=(300. - 2 * pitch, 26.),
                agent_3=(300. - 3 * pitch - 3., 26.))                             # the last car is 3 m behind its place
    road = Road(cars)
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.CLOSE]['gaps']))
    driver._new_episode(road)
    head = driver._close(road, 'agent_0', road.states['agent_0'])
    assert head == dict(ease=pytest.approx(1.5))                                  # 0.5 per second x 3 m, at the head
    middle = driver._close(road, 'agent_2', road.states['agent_2'])
    assert 'ease' not in middle and middle['line'] == ('agent_1', 'agent_0')      # it stays with its leader
    assert driver._close(road, 'agent_3', road.states['agent_3'])['line'] == ('agent_2', 'agent_1', 'agent_0')
    each = D.RuleExpert(lambda: road, record=False, hive=dict(
        calls=True, gaps=dict(HP.DRIVERS[HP.CLOSE]['gaps'], line_easing='each')))
    each._new_episode(road)
    assert each._close(road, 'agent_0', road.states['agent_0']) is None           # as the pairs of Phase 2: the car
    assert each._close(road, 'agent_2', road.states['agent_2'])['ease'] == pytest.approx(1.5)     # directly ahead
    road.inbox['agent_3']['agent_2']['time'] = road.time - 2.                     # the last car lost its leader: it
    assert driver._close(road, 'agent_0', road.states['agent_0']) is None         # opens its gap; nobody waits for it


def test_behind_a_silent_leader_the_tables_own_reopening_governs_not_the_ordinary_rules_target():
    pitch = 4.8 + 2.5 + .2 * 26.
    road = Road(dict(agent_0=(300., 26.), agent_1=(300. - pitch, 26.), agent_2=(300. - 2 * pitch, 26.)))
    road.states['agent_2']['allowed_speed'] = 26.82
    road.inbox['agent_2']['agent_1']['time'] = road.time - 2.                     # its leader went quiet 2 s ago
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.CLOSE]['gaps']))
    driver._new_episode(road)
    out = driver._close(road, 'agent_2', road.states['agent_2'])
    assert out['kind'] == GAPS.SILENT and out['extra']['cacc'] == pytest.approx(-1.5)     # the eased opening, in full
    assert out['lift'] == 26.82                                                   # it aims at the road's speed
    assert out['line'] == ('agent_1', 'agent_0')                                  # and v12's terms for them are out
    earlier = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.V04 + '-gap06']['gaps']))
    earlier._new_episode(road)
    before = earlier._close(road, 'agent_2', road.states['agent_2'])
    assert before['kind'] == GAPS.SILENT and 'lift' not in before and 'line' not in before      # an earlier id: as it was


def test_a_car_of_its_own_line_further_ahead_is_not_a_stranger_crossing_its_path(monkeypatch):
    road = Road(dict(agent_0=(300., 26.), agent_1=(287.5, 26.), agent_2=(275., 26.)))
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.CLOSE]['gaps']))
    driver._new_episode(road)
    found = [(20.6, 26., 0., 'agent_0', 'sb3_3', 5.), (30., 20., 0., 'main_7', 'sb3_3', 9.)]
    monkeypatch.setattr(D.v12.RuleExpert, 'projections', lambda self, env, agent: (list(found), []))
    assert driver.projections(road, 'agent_2')[0] == found                        # nothing set: v3's own
    monkeypatch.setitem(D._NOW, 'agent', 'agent_2')
    monkeypatch.setitem(D._NOW, 'line', ('agent_1', 'agent_0'))
    assert driver.projections(road, 'agent_2')[0] == found[1:]                    # the car two ahead is left out
    assert driver.projections(road, 'agent_1')[0] == found                        # another car's decision: untouched
    earlier = D.RuleExpert(lambda: road, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.V04 + '-gap06']['gaps']))
    earlier._new_episode(road)
    assert earlier.projections(road, 'agent_2')[0] == found                       # an earlier id: v3's own, as before
    assert 'line' not in earlier._close(road, 'agent_2', road.states['agent_2'])
    assert GAPS.SETTINGS['line_ahead'] is False


def test_a_staged_scene_starts_with_the_radios_on_and_each_cars_limit_from_the_table(monkeypatch):
    import torch
    from environments import hivemind_env as E

    class Env:
        hive_stage, steps, communication, time = scene(0), 0, 'local', .1
        agents = ['agent_0', 'agent_1', 'agent_9']
        states = dict(agent_0=dict(x=0., y=0., speed=26., acceleration=0.),
                      agent_1=dict(x=0., y=-12.5, speed=26., acceleration=0.),
                      agent_9=dict(x=0., y=-400., speed=26., acceleration=0.))    # out of radio range
        directory = 'episode-staged'

        def __init__(self):
            self.inbox = {a: {} for a in self.agents}
            self.stats = dict(delivered_messages=0, delivered_bytes=0)
            self.entered = 0

        def merge_distance(self, state):
            return None

        def _context(self, agent):
            return dict(neighbors=dict(own=dict(front=None)))

        def _drive_limited(self):
            from contextlib import contextmanager

            @contextmanager
            def inside():
                self.entered += 1
                yield
            return inside()

        def hivemind_attach(self, driver):
            self.attached = driver
    env = Env()
    monkeypatch.setattr(E._flow_module, 'acceleration_constraints', lambda state, front, distance: ({}, 1.5))
    limits = HivemindEnv.hive_start(env)
    assert limits == dict(agent_0=1.5, agent_1=1.5, agent_9=1.5) and env.entered == 1
    assert set(env.inbox['agent_1']) == {'agent_0'} and env.inbox['agent_9'] == {}       # in range only
    first = env.inbox['agent_1']['agent_0']
    assert first['time'] == .1 and first['request'] == 0. and first['speed'] == 26.
    assert env.stats['delivered_messages'] == 2 and env.stats['delivered_bytes'] > 0
    env.steps = 3
    with pytest.raises(RuntimeError, match='before its first step'):
        HivemindEnv.hive_start(env)
    # the driver reads those limits at its first decision of a staged scene, and never again
    env = Env()
    env.hive_start = lambda: dict(agent_0=1.5, agent_1=-.9)
    seen = []
    monkeypatch.setattr(D.v12.RuleExpert, 'act', lambda self, local, deterministic=True: seen.append(local) or local)
    driver = D.RuleExpert(lambda: env, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.CLOSE]['gaps']))
    local = torch.full((24, 121), -1.)
    driver.act(local)
    at = D.SETTINGS['ceiling_input']
    assert seen[0][0, at] == pytest.approx(1.5 / 4.5) and seen[0][1, at] == pytest.approx(-.2)
    assert seen[0][2, at] == -1. and local[0, at] == -1. and env.attached is driver       # its own copy
    driver.act(local)
    assert seen[1] is local                                                       # the same episode: as observed
    plain = Env()
    plain.hive_stage, plain.directory = None, 'episode-row'                       # a row with no scene: as observed
    other = D.RuleExpert(lambda: plain, record=False, hive=dict(calls=True, gaps=HP.DRIVERS[HP.CLOSE]['gaps']))
    other.act(local)
    assert seen[2] is local


# --------------------------------------------------------------------------- the environment's side

def test_the_environment_writes_the_scene_and_keeps_the_table_to_its_members(tmp_path):
    class Env:
        graph, hive_stage, controlled_count, total_vehicles = Graph(), scene(0), 8, 8
        speed_limit_m_s, horizon, controlled_car_follow_model, agents = 26.8224, 450, 'Krauss', []
        hive_gaps = hive_background = None
    env = Env()
    HivemindEnv._write_demand(env, tmp_path / 'routes.rou.xml', 7406001)
    assert len(env.population_manifest) == 8 and env.merge_agents == ()
    assert env.population_manifest.scenario['horizon_seconds'] == pytest.approx(45.)
    env.agents = ['agent_0', 'agent_1', 'agent_8']
    assert HivemindEnv._hive_ours(env) == {'agent_0', 'agent_1', 'agent_8'}
    env.hive_gaps = dict(members=('agent_0', 'agent_1', 'agent_2'))
    assert HivemindEnv._hive_ours(env) == {'agent_0', 'agent_1'}
    # the bound between two members is the table's; between a member and any other car it is the environment's own
    gap = 2.5 + .2 * V
    front = dict(id='agent_0', bumper_gap_m=gap, relative_speed_m_s=0.)
    limited = pair_constraints(lambda state, front, merge: (dict(following=-9.), -4.5),
                               lambda: HivemindEnv._hive_ours(env), lambda follower, leader: .1, CLOSE)
    assert limited(dict(id='agent_1', speed=V), front, None)[0]['following'] == pytest.approx(0., abs=1e-6)
    assert limited(dict(id='agent_8', speed=V), front, None) == (dict(following=-9.), -4.5)


def message(time, sender='x'):
    return dict(time=time, request=0., speed=26., x=0., y=0., sender=sender)


def stand_in(gaps):
    class Env:
        hive_driver = hive_gaps = _hive_row_loss = _hive_faults = _hive_fault_log = None
        packet_loss = 0.

    class Driver:
        hive = dict(gaps=dict(CLOSE, **gaps))
    env = Env()
    env.inbox = {'agent_4': {'agent_3': message(19.9)}, 'agent_3': {}}
    env.stats = dict(delivered_messages=10, delivered_bytes=1000, dropped_messages=0)
    env._hive_pending, env._hive_advances = [], 0
    env._hive_deliver = lambda box, sender, m: HivemindEnv._hive_deliver(env, box, sender, m)
    HivemindEnv.hivemind_attach(env, Driver())
    return env


def deliver(env, receiver, sender, m):
    """As V14 delivers: the write, then its own counts."""
    env.inbox[receiver][sender] = m
    env.stats['delivered_messages'] += 1
    env.stats['delivered_bytes'] += len(json.dumps(m, sort_keys=True, separators=(',', ':')).encode())


def test_a_silent_cars_messages_reach_no_one_from_its_time_on_and_the_counts_stay_right():
    env = stand_in(dict(status_silent=(('agent_3',), 20.)))
    assert isinstance(env.inbox['agent_4'], _Held) and env.inbox['agent_4']['agent_3']['time'] == 19.9
    deliver(env, 'agent_4', 'agent_3', message(19.95))                            # before its time: delivered
    assert env.inbox['agent_4']['agent_3']['time'] == 19.95 and env.stats['delivered_messages'] == 11
    before = dict(env.stats)
    deliver(env, 'agent_4', 'agent_3', message(20.))                              # from its time on: withheld
    assert env.inbox['agent_4']['agent_3']['time'] == 19.95
    assert env.stats['delivered_messages'] == before['delivered_messages']
    assert env.stats['delivered_bytes'] == before['delivered_bytes'] and env.stats['dropped_messages'] == 1
    deliver(env, 'agent_3', 'agent_4', message(20.))                              # the silent car still hears others
    assert env.inbox['agent_3']['agent_4']['time'] == 20. and env._hive_fault_log == dict(withheld=1, late=0)


def test_late_messages_are_read_one_decision_later_than_usual():
    env = stand_in(dict(status_delay_steps=1))
    HivemindEnv._hive_release(env)                                                # step n runs
    deliver(env, 'agent_4', 'agent_3', message(20.))                              # ...and its message is held
    assert env.inbox['agent_4']['agent_3']['time'] == 19.9                        # the decision at 20.1 s reads the old
    HivemindEnv._hive_release(env)                                                # step n + 1 runs: now it is there
    assert env.inbox['agent_4']['agent_3']['time'] == 20.                         # the decision at 20.2 s: 0.2 s old
    assert GAPS.kind('agent_3', {'agent_3'}, 20.2 - 20., CLOSE) == GAPS.TALKING   # still fresh
    deliver(env, 'agent_4', 'agent_3', message(20.1))
    assert env.inbox['agent_4']['agent_3']['time'] == 20. and env._hive_fault_log == dict(withheld=0, late=2)
    with pytest.raises(ValueError, match='whole number'):
        stand_in(dict(status_delay_steps=9))
    plain = stand_in({})                                                          # no fault asked for: V14's inbox
    assert plain._hive_faults is None and not isinstance(plain.inbox['agent_4'], _Held)


# --------------------------------------------------------------------------- the runner

def test_no_run_starts_once_the_allowance_could_be_passed():
    assert L.ALLOWANCE_S == 200.
    assert L.used([]) == 0. and L.may_start([])
    spent = [dict(clock_seconds=60.), dict(clock_seconds=95.)]
    assert L.used(spent) == 155. and L.may_start(spent)                           # exactly the reserve is left
    assert not L.may_start(spent + [dict(clock_seconds=.5)])
    assert L.record_name('brake') == 'L1-brake' and L.record_name('brake', 2) == 'L1-brake-2'
    assert {c['row'] for c in L.CHECKS.values()} == {0, 1} and L.CHECKS['beside']['row'] == 1


def recording(tmp_path, cars, frames):
    """A made-up recording: `frames` is [(time, {car: (position along -y, speed, acceleration)})]."""
    folder = tmp_path / 'isaac-input' / 'made-up'
    folder.mkdir(parents=True)
    data = dict(frames=[dict(time=t, vehicles=[
        dict(id=car, x=14.2, y=-pos, speed=speed, acceleration=accel, length=4.8, maneuver_in_progress=False,
             lane_identity=dict(kind='through', index_from_right=2)) for car, (pos, speed, accel) in at.items()])
        for t, at in frames])
    (folder / 'recording.json').write_text(json.dumps(data), encoding='utf-8')
    return folder


def steady_frames(cars, gap, speed=26.8, seconds=45.):
    pitch = 4.8 + gap
    return [(round(.1 * k, 1), {car: (400. + speed * .1 * k - i * pitch, speed, 0.) for i, car in enumerate(cars)})
            for k in range(1, int(seconds * 10) + 1)]


def test_a_recording_is_measured_in_metres_and_car_lengths_and_the_lines_are_about_what_the_cars_do(tmp_path):
    cars = tuple(f'agent_{i}' for i in range(8))
    found = L.measure(recording(tmp_path, cars, steady_frames(cars, 7.9)), cars, CLOSE)
    assert found['steady']['gap_m'] == [7.9, 7.9] and found['steady']['car_lengths'] == pytest.approx(1.65, abs=.01)
    assert found['steady']['line_m'] == pytest.approx(8 * 4.8 + 7 * 7.9) and found['stayed_in_lane']
    assert found['smallest']['gap_m'] == 7.9 and found['hardest_m_s2'] == [0.] * 8
    assert found['margin']['margin_m'] == pytest.approx(7.9 - 2.5 - .1 * 26.8, abs=.01)
    assert L.after_braking(found['series']) == 0.                                 # steady from the braking's end on
    held = L.lines('brake', found, {})
    assert all(line['passed'] for line in held) and len(held) == 6
    assert '7 to 9 m apart' in held[2]['line'] and '2 m apart' in held[4]['line']
    crash = L.lines('brake', found, dict(collisions=1))
    assert not crash[0]['passed'] and all(line['passed'] for line in crash[1:])
    assert L.lines('contrast', found, {}) == []


def test_a_line_that_sits_too_far_back_or_comes_too_close_fails_its_lines(tmp_path):
    cars = tuple(f'agent_{i}' for i in range(8))
    far = L.measure(recording(tmp_path / 'far', cars, steady_frames(cars, 13.2)), cars, CLOSE)
    assert not L.lines('brake', far, {})[2]['passed']                             # 13.2 m is not the close line
    frames = steady_frames(cars, 7.9)
    t, at = frames[250]
    at['agent_5'] = (at['agent_5'][0] + 4., at['agent_5'][1], -4.5)               # one car 4 m too near, for a moment
    near = L.measure(recording(tmp_path / 'near', cars, frames), cars, CLOSE)
    assert near['smallest'] == dict(gap_m=3.9, t=t, pair=['agent_4', 'agent_5'], speed_m_s=26.8)
    assert near['margin']['margin_m'] < L.LIMITS['margin_m'] and near['hardest_m_s2'][5] == -4.5
    lines = L.lines('brake', near, {})
    assert not lines[4]['passed'] and lines[4]['value']['stop_apart_m'] < 2.
    slow = L.measure(recording(tmp_path / 'slow', cars, steady_frames(cars, 7.9, speed=24.)), cars, CLOSE)
    assert not L.lines('brake', slow, {})[3]['passed']                            # 24 m/s is under 58 mph
    with pytest.raises(ValueError, match='steady'):
        L.measure(recording(tmp_path / 'short', cars, steady_frames(cars, 7.9, seconds=5.)), cars, CLOSE)


def test_the_gap_behind_a_silent_car_and_the_cars_beside_the_line_are_measured_too(tmp_path):
    cars = tuple(f'agent_{i}' for i in range(8))
    frames = steady_frames(cars, 7.9)
    for k, (t, at) in enumerate(frames):
        back = min(34.7, max(0., 2. * (t - 20.)))                                 # the block behind car 3 drops back
        for car in cars[4:]:
            at[car] = (at[car][0] - back, at[car][1], -1.5 if 20. <= t < 22. else 0.)
        for i, car in enumerate(('agent_8', 'agent_9')):                          # two cars in the next lane, 2 s apart
            at[car] = (at['agent_0'][0] - i * (4.8 + 2.5 + 2. * 26.8), 26.8, 0.)
    found = L.measure(recording(tmp_path, cars, frames), cars, CLOSE, beside=dict(left=('agent_8', 'agent_9')),
                      silent='agent_3')
    need = 2.5 + .5 * 26.8 - 7.9                                                  # 8 m more than the close gap
    assert found['silent']['opened_after_s'] == pytest.approx(need / 2., abs=.11)
    assert found['silent']['gap_end_m'] == pytest.approx(42.6) and found['silent']['other_gaps_m'] == [7.9, 7.9]
    assert found['beside']['left']['gap_s'][0] == pytest.approx((2.5 + 2. * 26.8) / 26.8, abs=.01)
    lines = L.lines('silent', found, {})
    assert all(line['passed'] for line in lines) and len(lines) == 10            # with the line for the lane beside
    assert L.lines('silent-all', found, {})[-1]['line'].startswith('with a radio stopped')
    beside = L.lines('steady', found, {})                                         # the picture's episode: no event
    assert len(beside) == 6 and 'beside it (left)' in beside[-1]['line'] and beside[-1]['passed']
    assert L.CHECKS['beside']['kind'] == 'steady' and L.CHECKS['beside']['driver'] == L.CLOSE
    assert not math.isinf(min(found['lowest_m_s']))


# --------------------------------------------------------------------------- the loop offline, and the sheet

def test_the_loop_run_offline_agrees_with_sumo_where_both_exist():
    from experiments import hivemind_line_offline as O
    if not (L.EVIDENCE / 'L1-brake-2.json').is_file():
        pytest.skip("the close line's SUMO evidence is not in this checkout")
    brake = O.against_sumo('brake', 'L1-brake-2')
    assert brake['smallest_gap_m'][0] == pytest.approx(brake['smallest_gap_m'][1], abs=.05)
    assert brake['lowest_m_s'][0] == pytest.approx(brake['lowest_m_s'][1], abs=.05)
    assert brake['after_braking_s'][0] == pytest.approx(brake['after_braking_s'][1], abs=.3)
    silent = O.against_sumo('silent', 'L1-silent-3')
    assert silent['hardest_m_s2'][0] == pytest.approx(silent['hardest_m_s2'][1], abs=.05)
    assert silent['lowest_m_s'][0] == pytest.approx(silent['lowest_m_s'][1], abs=.05)
    assert silent['opened_after_s'][0] == pytest.approx(silent['opened_after_s'][1], abs=.3)
    assert O.against_sumo('silent-hard') is None                                  # that check was not run in SUMO
    late = O.against_sumo('brake-late')                                           # run later, on the merge's allowance
    if late is not None:
        assert late['smallest_gap_m'][0] == pytest.approx(late['smallest_gap_m'][1], abs=.05)
        assert late['after_braking_s'][0] == pytest.approx(late['after_braking_s'][1], abs=.3)
    offline = O.check('brake-late')                                               # offline it holds its lines
    assert 7. <= offline['steady_gap_m'][0] and offline['steady_gap_m'][1] <= 9. and offline['after_braking_s'] <= 15.
    assert offline['margin_m'] >= L.LIMITS['margin_m']


def test_the_loop_offline_shows_the_first_runs_fault_and_what_a_quiet_radio_costs():
    from experiments import hivemind_line_offline as O
    bad = O.run(CLOSE, seconds=3., first_limit=-4.5)                              # run 1: told to brake at the start
    assert bad['hardest'][1:] == pytest.approx([-4.5] * 7) and max(bad['lowest'][1:]) < 23.
    good = O.run(CLOSE, seconds=3.)
    assert min(good['hardest']) > -.1 and good['min_gap'] > 7.6
    everyone = O.check('silent-all')                                              # every radio stops: no hard braking,
    assert min(everyone['hardest_m_s2']) > -2. and everyone['lowest_m_s'][-1] < 13.   # but the last car slows a lot
    assert O.check('silent-hard')['hardest_m_s2'][4] == -4.5                      # the earlier rule: at once
    lossy = O.check('brake-loss10', seed=4)                                       # 10% lost: the line holds, and is
    assert lossy['steady_gap_m'][1] < 9. and lossy['after_braking_s'] > 15.       # slower to form again after braking


def test_the_sheet_places_cars_along_the_road_from_the_recorded_positions():
    from experiments import hivemind_line_sheet as S
    south = dict(x=10., y=-500., heading=180., speed=26.8, length=4.8,
                 lane_identity=dict(kind='through', index_from_right=2))
    frame = {f'agent_{i}': dict(south, y=-500. + i * 12.7) for i in range(8)}
    frame['agent_8'] = dict(south, y=-500. + 30., lane_identity=dict(kind='through', index_from_right=3))
    assert S.along(south, 180.) == pytest.approx(500.) and S.along(dict(x=7., y=3.), 90.) == pytest.approx(7.)
    cars, gaps = S.moment(frame)
    assert gaps == pytest.approx([7.9] * 7) and cars['agent_0']['s'] == 0. and cars['agent_7']['s'] == pytest.approx(-88.9)
    assert cars['agent_8'] == dict(s=pytest.approx(-30.), lane=3, speed=26.8, ours=False)
    assert S._gaps([7.88, 7.91]) == '7.9 m' and S._gaps([6.0, 6.4]) == '6.0 to 6.4 m'
    assert S._mph([26.8, 26.82]) == '60 mph' and S._mph([13.3, 15.6]) == '30 to 35 mph'


# --------------------------------------------------------------------------- the film

def film_cars(gap=7.9, speed=26.8, lead_y=-789., heading=180., beside=False):
    """A recorded moment as the film reads it: the line heading south, its first car at `lead_y`."""
    cars = {f'agent_{i}': dict(id=f'agent_{i}', x=8.5, y=lead_y + i * (4.8 + gap), z=0., heading=heading, speed=speed,
                               acceleration=0., length=4.8, lane_identity=dict(kind='through', index_from_right=2))
            for i in range(8)}
    if beside:
        for k, name in enumerate(('agent_8', 'agent_9')):
            cars[name] = dict(cars['agent_0'], id=name, x=11.8, y=lead_y + k * (4.8 + 51.9),
                              lane_identity=dict(kind='through', index_from_right=3))
    return cars


def test_the_film_shows_three_saved_runs_and_asks_for_no_new_one():
    from experiments import hivemind_line_film as F
    assert [c['record'] for c in F.CLIPS] == ['L1-beside', 'L1-brake-2', 'L1-silent-3']      # the runs whose lines hold
    assert [len(F.times(c)) for c in F.CLIPS] == [151, 201, 271] and F.times(F.CLIPS[1])[:2] == [18., 18.1]
    assert all(len(F.times(c)) <= 300 for c in F.CLIPS)                           # the renderer's limit for one clip
    assert 'Kinematic replay' in F.LABEL and 'Not a physics drive' in F.LABEL and 'not a benchmark result' in F.LABEL
    command = F.render_command(F.CLIPS[2], 'wide', 'outputs/hivemind-mappo/close-line-01', 'ffmpeg.exe')
    assert command[:5] == [F.ISAAC_PYTHON, 'experiments/hivemind_render.py', '--updates', '4', '--']
    assert command[command.index('--recording') + 1].endswith('isaac-input/L1-silent-3')
    assert command[command.index('--start-time') + 1:command.index('--start-time') + 4] == ['18', '--end-time', '45']
    assert command[command.index('--camera-offset') + 1:] == ['-76', '0', '91']
    assert command[command.index('--highlight-agents') + 1:command.index('--camera-mode')] == list(F.LINE)
    assert F.views_of(F.CLIPS[0]) == ('side', 'behind') and F.views_of(F.CLIPS[2]) == ('wide', 'behind')
    lay, side, behind = F.LAYOUT, F.VIEWS['side']['rows'], F.VIEWS['behind']['rows']
    assert lay['side'] + side[1] - side[0] <= lay['readout'] and lay['readout'] + 68 <= lay['behind_caption']
    assert lay['behind'] + behind[1] - behind[0] <= lay['label'] and lay['label'] + 24 <= F.SIZE[1]
    assert F.SIZE[0] % 2 == 0 and F.SIZE[1] % 2 == 0


def test_a_recorded_position_is_put_where_the_renderers_camera_shows_it():
    from experiments import hivemind_line_film as F
    eye, target = (-41.85, -746.26, 60.), (8.15, -746.26, 0.)                      # the still's side view
    assert F.project(target, eye, target) == pytest.approx((640., 360.))
    lead = dict(x=8.95, y=-789., z=0., heading=179.1)                              # the line's first car in that still
    hood = F.project(F.on_car(lead, .6, 1.1), eye, target)
    assert hood == pytest.approx((1102., 346.), abs=1.5)                           # where the frame is the car's colour
    assert F.project((-200., -746.26, 60.), eye, target) is None                   # behind the camera
    assert F.on_car(dict(x=0., y=0., heading=180.), 2., 1.) == pytest.approx((0., 2., 1.))    # heading south: back is north
    assert F.is_line_colour((244, 219, 90)) and not F.is_line_colour((70, 236, 241))
    assert not F.is_line_colour((166, 181, 189)) and not F.is_line_colour((150, 155, 160))


def test_the_follow_camera_trails_its_car_and_the_whole_line_must_stay_in_the_picture():
    from experiments import hivemind_line_film as F
    path = [(8.5, -700. - 2.68 * k, 0.) for k in range(120)]                       # 60 mph, a frame a tenth of a second
    poses = F.follow_poses(path, (-50., 0., 60.))
    assert poses[0]['target'] == [8.5, -708., 0.] and poses[0]['eye'] == [-41.5, -708., 60.]
    lag = poses[-1]['target'][1] + 8. - path[-1][1]
    assert lag == pytest.approx(2.68 * .65 / .35, abs=.01)                        # 5 m behind the car, once settled
    clip = F.CLIPS[0]
    found = {t: film_cars(lead_y=-789. - 26.8 * (t - 5.)) for t in F.times(clip)[:40]}
    assert F.framing(found, clip, 'side')['inside'] and F.framing(found, clip, 'behind')['inside']
    long = {t: film_cars(gap=25., lead_y=-789. - 26.8 * (t - 5.)) for t in F.times(clip)[:40]}
    assert not F.framing(long, clip, 'side')['inside']                            # a 213 m line does not fit


def test_the_words_on_a_frame_are_measured_from_that_frames_moment():
    from experiments import hivemind_line_film as F
    steady, brake, silent = F.CLIPS
    said = F.readout(steady, film_cars(beside=True), 15.)
    assert said == ['The line (yellow): 7.9 m apart, 1.6 car lengths, at 60 mph.',
                    'The cars beside it (cyan), by the ordinary rule: 51.9 m apart.']
    cars = film_cars(gap=6.2, speed=14.)
    cars['agent_0'].update(acceleration=-4.5, speed=13.4)
    assert F.readout(brake, cars, 23.) == ['The first car: 30 mph, braking at 4.5 m/s².',
                                           'The gaps in the line: 6.2 m. The last car: 31 mph.']
    assert F.marks(brake, cars, 23.) == [('agent_0', 'braking')]
    cars['agent_0'].update(acceleration=1.7)
    assert 'speeding up at 1.7' in F.readout(brake, cars, 26.)[0] and F.marks(brake, cars, 26.) == []
    assert F.readout(silent, film_cars(), 19.)[0] == 'Every radio is on. The line: 7.9 m apart at 60 mph.'
    assert F.marks(silent, film_cars(), 19.9) == [] and F.marks(silent, film_cars(), 20.) == [('agent_3', 'radio off')]
    split = film_cars()
    for name in ('agent_4', 'agent_5', 'agent_6', 'agent_7'):
        split[name].update(y=split[name]['y'] + 10., speed=23.3)                  # the block behind has dropped 10 m back
    after = F.readout(silent, split, 24.)
    assert after[0] == "The fourth car's radio has been off for 4.0 s. The gap behind it: 17.9 m."
    assert after[1] == 'The other gaps: 7.9 m. The four cars behind it: 52 mph; the four ahead: 60 mph.'
    assert F.marks(steady, film_cars(), 15.) == []


def test_a_film_frame_holds_both_views_and_every_line_fits():
    from PIL import Image
    from experiments import hivemind_line_film as F
    fonts = F._fonts()
    side = Image.new('RGB', F.FRAME, (160, 170, 160))
    behind = Image.new('RGB', F.FRAME, (120, 130, 140))
    for clip, t, cars in ((F.CLIPS[0], 15., film_cars(beside=True)), (F.CLIPS[2], 30., film_cars())):
        at = (cars[clip['focal']]['x'], cars[clip['focal']]['y'], 0.)
        pose_side = F.follow_poses([at], F.VIEWS[clip['side']]['offset'])[0]
        pose_behind = F.follow_poses([at], F.VIEWS['behind']['offset'])[0]
        frame = F.film_frame(clip, t, cars, side, behind, pose_side, pose_behind, fonts)
        assert frame.size == F.SIZE
        assert frame.getpixel((640, F.LAYOUT['side'] + 100)) == (160, 170, 160)    # the side view's band
        assert frame.getpixel((100, F.LAYOUT['behind'] + 500)) == (120, 130, 140)  # the view from behind
        assert frame.getpixel((1270, 6)) == (252, 252, 251)                        # the page


def test_the_braking_clip_draws_the_first_cars_speed_and_the_film_shows_part_of_what_is_drawn():
    from PIL import Image
    from experiments import hivemind_line_film as F
    steady, brake, silent = F.CLIPS
    cars = film_cars(speed=20.)
    assert F.speed_meter(steady, cars) is None and F.speed_meter(silent, cars) is None
    assert F.speed_meter(brake, cars)['mph'] == pytest.approx(44.7, abs=.1)
    blank = Image.new('RGB', F.FRAME, (160, 170, 160))
    pose = F.follow_poses([(8.5, cars['agent_4']['y'], 0.)], F.VIEWS['side']['offset'])[0]
    frame = F.film_frame(brake, 22., cars, blank, blank, pose, pose, F._fonts())
    y = F.LAYOUT['readout'] + 34 + 7
    assert frame.getpixel((F.METER['x'] + 100, y)) == (82, 81, 78)                 # 45 of 60 mph: the bar is filled here
    assert frame.getpixel((F.METER['x'] + 300, y)) == (227, 226, 220)              # and empty near its end
    for clip in F.CLIPS:                                                          # what is shown lies inside what is drawn
        assert clip['window'][0] <= clip['show'][0] < clip['show'][1] <= clip['window'][1]
    shown = [round((c['show'][1] - c['show'][0]) * F.FPS) + 1 for c in F.CLIPS]
    assert shown == [101, 191, 231] and sum(shown) / F.FPS == pytest.approx(52.3)
    assert all(c['show'][0] - c['window'][0] >= 1. for c in F.CLIPS)             # the camera has settled by then
