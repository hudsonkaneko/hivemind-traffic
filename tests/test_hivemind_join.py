"""Hive-mind showcase, piece 3: a car of ours merging into the close line (the user, December 3, 2026: "Yes, start
it"). The staged scene's ramp car, the merge driver's id, and the runner that measures a run from its recording and
holds it to lines fixed before any run. No SUMO here: stand-in roads and a made-up recording."""
import json
import xml.etree.ElementTree as ET

import pytest

from experiments import hivemind_join as J
from experiments import hivemind_line as L
from experiments import hivemind_pool as HP
from traffic import hivemind_gaps as GAPS
from traffic import hivemind_scenarios as SC
from traffic import hivemind_stage as ST
from traffic.highway_v05_demand import MAIN_ROUTE, RAMP_ROUTE


class Road:
    """A stand-in for the I-110 lane end: four through lanes and the auxiliary lane on every edge of the main
    route, and the on-ramp."""
    through_lanes = 4

    def __init__(self, ramp=296.89, ramp_limit=13.41, length=223.21):
        self.edges, self.lanes, self.speed_limits = {}, {}, {}
        for edge in MAIN_ROUTE:
            self.edges[edge] = [f'{edge}_{i}' for i in range(5)]
            for i, lane in enumerate(self.edges[edge]):
                self.lanes[lane] = dict(length=length, index=i, edge=edge)
                self.speed_limits[lane] = 26.82
        if ramp is not None:
            self.lanes[ST.RAMP_LANE] = dict(length=ramp, index=0, edge='mlk_on')
            self.speed_limits[ST.RAMP_LANE] = ramp_limit

    def identity(self, lane):
        index = self.lanes[lane]['index'] - 1
        return dict(kind='through', index_from_right=index) if index >= 0 else dict(kind='auxiliary')

    def distances(self, lane, position, route):
        return {other: 0. for other in self.lanes}


def merge_scene():
    name, groups, _, _ = SC.MERGE_STAGES[0]
    return dict(schema=ST.SCHEMA, name=name, speed_m_s=SC.MERGE_SPEED_M_S, groups=[dict(g) for g in groups])


# --------------------------------------------------------------------------- the scene

def test_the_ramp_car_is_the_first_car_of_ours_and_a_member_of_the_line_it_joins():
    stage = merge_scene()
    assert ST.counts(stage) == (8, 8)
    names = ST.ids(stage)
    assert names == dict(ramp=('agent_0',), line=tuple(f'agent_{i}' for i in range(1, 8)))
    assert ST.members(stage) == tuple(f'agent_{i}' for i in range(8))             # the ramp car follows by the table
    assert ST.check(stage)['groups'][0]['ramp'] and not ST.check(stage)['groups'][1]['ramp']


def test_the_ramp_car_starts_on_the_ramp_at_its_own_speed_and_the_line_beside_the_auxiliary_lane():
    rows = ST.layout(Road(), merge_scene(), ceiling=18.)
    ramp = [r for r in rows if r['group'] == 'ramp']
    assert [(r['vehicle_id'], r['route'], r['lane_id'], r['position'], r['speed']) for r in ramp] == [
        ('agent_0', 'ramp', ST.RAMP_LANE, 221., 13.)]
    line = [r for r in rows if r['group'] == 'line']
    assert [r['vehicle_id'] for r in line] == [f'agent_{i}' for i in range(1, 8)]
    assert all(r['route'] == 'main' and r['lane_id'] == 'sb1_1' and r['speed'] == 17.5 for r in line)
    assert line[0]['position'] == 155. and line[-1]['position'] == pytest.approx(155. - 6 * 10.8)   # 6 m gaps
    # at constant speeds the line's first car is 36 m before the ramp's end when the ramp car is 52 m (4 s) from it
    t = (296.89 - 52. - 221.) / 13.
    assert 223.21 - (155. + 17.5 * t) == pytest.approx(36., abs=.1)


def test_the_scene_is_written_with_the_ramp_route_for_the_ramp_car_only(tmp_path):
    path = tmp_path / 'routes.rou.xml'
    manifest = ST.write(path, Road(), merge_scene(), controlled_count=8, total_vehicles=8, speed_limit_m_s=18.,
                        horizon_seconds=32., seed=7406003)
    root = ET.parse(path).getroot()
    routes = {r.get('id'): r.get('edges') for r in root.findall('route')}
    assert routes == dict(main=' '.join(MAIN_ROUTE), ramp=' '.join(RAMP_ROUTE))
    cars = {c.get('id'): c for c in root.findall('vehicle')}
    ramp = cars['agent_0']
    assert (ramp.get('route'), ramp.get('departLane'), ramp.get('departPos'), ramp.get('departSpeed')) == (
        'ramp', '0', '221.0', '13.0')
    assert {p.get('key'): p.get('value') for p in ramp.findall('param')}['research.origin'] == 'ramp'
    assert all(cars[f'agent_{i}'].get('route') == 'main' for i in range(1, 8))
    assert [c.get('id') for c in root.findall('vehicle')][-1] == 'agent_0'      # by route, then front to back
    assert [r['vehicle_id'] for r in manifest if r['route'] == 'ramp'] == ['agent_0']


def test_a_scene_without_a_ramp_car_is_written_as_before(tmp_path):
    name, groups, _, _ = SC.STAGES[0]
    stage = dict(schema=ST.SCHEMA, name=name, speed_m_s=SC.STAGE_SPEED_M_S, groups=[dict(g) for g in groups])
    path = tmp_path / 'routes.rou.xml'
    ST.write(path, Road(ramp=None, length=407.8), stage, controlled_count=8, total_vehicles=8)
    root = ET.parse(path).getroot()
    assert [r.get('id') for r in root.findall('route')] == ['main']
    assert all(c.get('route') == 'main' for c in root.findall('vehicle'))
    params = [{p.get('key'): p.get('value') for p in c.findall('param')} for c in root.findall('vehicle')]
    assert {p['research.origin'] for p in params} == {'main'}


def test_a_ramp_group_that_cannot_be_staged_is_refused():
    stage = merge_scene()
    ramp, line = stage['groups']
    with pytest.raises(ValueError, match='has no lane'):
        ST.check(dict(stage, groups=[dict(ramp, lane=0), line]))
    with pytest.raises(ValueError, match='at most one ramp group'):
        ST.check(dict(stage, groups=[ramp, dict(ramp, name='ramp2'), line]))
    with pytest.raises(ValueError, match='limit'):                                # the ramp's limit, not the road's
        ST.layout(Road(ramp_limit=12.), stage, ceiling=18.)
    with pytest.raises(ValueError, match='no on-ramp'):
        ST.layout(Road(ramp=None), stage, ceiling=18.)
    with pytest.raises(ValueError, match='speed_m_s'):
        ST.check(dict(stage, groups=[dict(ramp, speed_m_s=0.), line]))
    with pytest.raises(ValueError, match='would start'):                          # off the ramp's end
        ST.layout(Road(ramp=225.), stage, ceiling=18.)
    with pytest.raises(ValueError, match='ramp is True or False'):
        ST.check(dict(stage, groups=[dict(ramp, ramp=1), line]))


# --------------------------------------------------------------------------- the driver id

def test_the_merge_driver_is_the_close_line_with_the_merge_on_and_an_earlier_ask():
    join = HP.DRIVERS[HP.JOIN]
    assert HP.JOIN == 'rule:hivemind-v05-join02' == J.JOIN
    assert join['ahead_s'] == 4. and join['refused_s'] == .3 and join['rear_follow'] == 'inside'
    assert join['gaps'] == dict(HP.DRIVERS[HP.CLOSE]['gaps'], merge=True)
    assert not GAPS.SETTINGS['merge']                                             # off for every other id
    assert all(not (d.get('gaps') or {}).get('merge') for k, d in HP.DRIVERS.items()
               if k not in (HP.JOIN, HP.JOIN_EARLY))
    assert J.CHECKS['merge']['row'] == 2 and J.CHECKS['merge']['driver'] == HP.JOIN


def test_the_la_merge_driver_is_the_merge_driver_asking_at_once_with_a_30_s_call():
    assert HP.JOIN_EARLY == 'rule:hivemind-v05-join02-early' == J.JOIN_EARLY
    assert HP.DRIVERS[HP.JOIN_EARLY] == dict(HP.DRIVERS[HP.JOIN], ahead_s=15., call_timeout_s=30.)
    check = J.CHECKS['la-merge']
    assert (check['row'], check['driver'], check['prefix'], check['lane_end_edge'], check['through_lanes']) == (
        3, HP.JOIN_EARLY, 'M2', 'sb2', 1)
    assert (J.CHECKS['merge']['prefix'], J.CHECKS['merge']['lane_end_edge'], J.CHECKS['merge']['through_lanes']) == (
        'M1', 'sb3', 4)
    row = dict(seed=7406004, stage=la_scene(), hivemind={})
    settings = HP.hive_settings(HP.JOIN_EARLY, row)
    assert settings['gaps']['members'] == tuple(f'agent_{i}' for i in range(8)) and settings['gaps']['merge']
    assert settings['ahead_s'] == 15. and settings['call_timeout_s'] == 30.


def test_the_la_lines_are_the_first_check_s_with_three_values_changed_for_its_road():
    assert set(J.LA_LIMITS) == set(J.LIMITS)
    assert {k for k in J.LIMITS if J.LA_LIMITS[k] != J.LIMITS[k]} == {'entry_speed_m_s', 'settled_speed_m_s',
                                                                      'before_end_m'}
    assert (J.LA_LIMITS['entry_speed_m_s'], J.LA_LIMITS['settled_speed_m_s'], J.LA_LIMITS['before_end_m']) == (
        18., 19., 60.)
    assert J.CHECKS['merge']['limits'] is J.LIMITS and J.CHECKS['la-merge']['limits'] is J.LA_LIMITS


# --------------------------------------------------------------------------- the LA scene

class LARoad:
    """A stand-in for the LA site (traffic/hivemind_la_site.py): one through lane, the added lane beside it on sb2
    only, and the connector."""
    through_lanes = 1

    def __init__(self):
        self.edges, self.lanes, self.speed_limits = {}, {}, {}
        for edge, length in dict(sb1=468.76, sb2=145.41, sb3=111.51, sb4=119.31, sb5=276.96).items():
            self.edges[edge] = [f'{edge}_{i}' for i in range(2 if edge == 'sb2' else 1)]
            for i, lane in enumerate(self.edges[edge]):
                self.lanes[lane] = dict(length=length, index=i, edge=edge)
                self.speed_limits[lane] = 29.1 if edge in ('sb1', 'sb2', 'sb3') else 20.1
        self.lanes[ST.RAMP_LANE] = dict(length=396.58, index=0, edge='mlk_on')
        self.speed_limits[ST.RAMP_LANE] = 20.1

    def identity(self, lane):
        if len(self.edges[self.lanes[lane]['edge']]) == 2 and self.lanes[lane]['index'] == 0:
            return dict(kind='auxiliary')
        return dict(kind='through', index_from_right=0)

    def distances(self, lane, position, route):
        return {other: 0. for other in self.lanes}


def la_scene():
    name, groups, _, _ = SC.LA_MERGE_STAGES[0]
    return dict(schema=ST.SCHEMA, name=name, speed_m_s=SC.LA_MERGE_SPEED_M_S, groups=[dict(g) for g in groups])


def test_on_the_la_road_the_ramp_car_starts_on_the_connector_and_the_line_in_the_one_through_lane():
    stage = la_scene()
    assert ST.counts(stage) == (8, 8) and ST.members(stage) == tuple(f'agent_{i}' for i in range(8))
    rows = ST.layout(LARoad(), stage, ceiling=SC.LA_MERGE_LIMIT_M_S)
    ramp = [r for r in rows if r['group'] == 'ramp']
    assert [(r['vehicle_id'], r['route'], r['lane_id'], r['position'], r['speed']) for r in ramp] == [
        ('agent_0', 'ramp', ST.RAMP_LANE, 255.5, 19.5)]                  # after the connector's loop
    line = [r for r in rows if r['group'] == 'line']
    assert [r['vehicle_id'] for r in line] == [f'agent_{i}' for i in range(1, 8)]
    assert all(r['route'] == 'main' and r['lane_id'] == 'sb1_0' and r['speed'] == 19.5 for r in line)
    assert line[0]['position'] == 367.7 and line[-1]['position'] == pytest.approx(367.7 - 6 * 11.2)  # 6.4 m gaps
    with pytest.raises(ValueError, match='limit'):                       # the row's 20.0 m/s binds, not the lanes'
        ST.layout(LARoad(), dict(stage, speed_m_s=20.05), ceiling=SC.LA_MERGE_LIMIT_M_S)


def test_on_the_la_road_the_lane_end_is_the_end_of_sb2_for_both_of_its_lanes():
    road = LARoad()
    assert J.to_lane_end(road, dict(lane_id='sb2_0', lane_position_m=20.), 'sb2') == pytest.approx(125.41)
    assert J.to_lane_end(road, dict(lane_id='sb2_1', lane_position_m=85.41), 'sb2') == pytest.approx(60.)


def test_on_the_merge_row_the_ramp_car_and_the_line_follow_closely():
    row = dict(seed=7406003, stage=merge_scene(), hivemind={})
    settings = HP.hive_settings(HP.JOIN, row)
    assert settings['gaps']['members'] == tuple(f'agent_{i}' for i in range(8))
    assert settings['gaps']['merge'] and settings['ahead_s'] == 4.


# --------------------------------------------------------------------------- the runner

class LaneEnd:
    """A stand-in for the lane end's measurements: the auxiliary lane runs on to the end of sb3."""
    lanes = {'sb2_0': dict(length=173.15, edge='sb2'), 'sb3_0': dict(length=193., edge='sb3'),
             'sb3_1': dict(length=193., edge='sb3')}

    def distances(self, lane, position, route):
        assert lane == 'sb2_0' and route == J.MAIN_ROUTE
        return {'sb2_0': -position, 'sb3_0': 173.15 - position + 2.}


LINE = [f'agent_{i}' for i in range(1, 8)]


def made_up(tmp_path, seconds=25., start=12., end=15.):
    """A line of seven at 17.5 m/s, 6 m apart, heading south. From 5 s to 10 s the four cars behind agent_3 fall
    back 12.3 m, a hole of 18.3 m; the ramp car, lined up beside it since 8 s, moves over from `start` to `end`."""
    def x(car, t):
        i = LINE.index(car)
        drop = 0. if i < 3 or t < 5. else 12.3 * min(1., (t - 5.) / 5.)
        return 200. + 17.5 * t - i * 10.8 - drop

    frames = []
    for k in range(int(seconds * 10) + 1):
        t = round(.1 * k, 1)
        cars = []
        for car in LINE:
            falling = LINE.index(car) >= 3 and 5. <= t < 10.
            cars.append(dict(id=car, x=0., y=-x(car, t), heading=180., speed=17.5 - (2.46 if falling else 0.),
                             acceleration=-.5 if falling else 0., length=4.8, lane_id='sb2_1', lane_position_m=50.,
                             maneuver_in_progress=False))
        lined_up = x('agent_3', t) - 4.8 - 6.75
        behind = max(0., 8. - t) * 4.5
        lane, position = ('sb2_0', 120.) if t < start + 1.5 else ('sb3_1', 43.)
        cars.append(dict(id='agent_0', x=-3.5 if t < start else 0., y=-(lined_up - behind), heading=180.,
                         speed=13. if t < 8. else 17.5, acceleration=0., length=4.8, lane_id=lane,
                         lane_position_m=position, maneuver_in_progress=start <= t < end))
        frames.append(dict(time=t, vehicles=cars))
    folder = tmp_path / 'isaac-input' / 'made-up'
    folder.mkdir(parents=True)
    (folder / 'recording.json').write_text(json.dumps(dict(frames=frames)), encoding='utf-8')
    return folder


def report(acked=True, on_place=True):
    events = [dict(t=10., car='agent_0', event='ask', call='agent_0#1'),
              dict(t=10.3, car='agent_0', event='confirm', call='agent_0#1', rear='agent_4', front=None)]
    if acked:
        events.append(dict(t=10.5, car='agent_0', event='acked', call='agent_0#1', rear='agent_4'))
    changes = [dict(time_s=12., car='agent_0', rear='agent_4', front='agent_3', speed_m_s=17.5, checks={})]
    return dict(hivemind=dict(events=events, place_changes=changes if on_place else []))


SETTINGS = dict(GAPS.SETTINGS, **HP.DRIVERS[HP.JOIN]['gaps'])


def test_a_recorded_merge_is_measured_where_a_viewer_sees_it(tmp_path):
    found, series = J.measure(made_up(tmp_path), report(), 'agent_0', LINE, SETTINGS, LaneEnd())
    assert (found['change_start_t'], found['change_end_t']) == (12., 15.)
    assert found['call'] == dict(call='agent_0#1', ask_t=10., confirm_t=10.3, ack_t=10.5, rear='agent_4', front=None,
                                 calls_asked=1)
    entry = found['entry']
    assert (entry['rear'], entry['front'], entry['speed_m_s'], entry['front_speed_m_s']) == (
        'agent_4', 'agent_3', 17.5, 17.5)
    assert entry['hole_m'] == pytest.approx(18.3, abs=.01) and entry['gap_ahead_m'] == pytest.approx(6.75, abs=.01)
    assert entry['to_lane_end_m'] == pytest.approx(173.15 - 120. + 2. + 193., abs=.1)
    joined = found['joined']
    assert joined['order'] == LINE[:3] + ['agent_0'] + LINE[3:] and joined['between'] == ['agent_3', 'agent_4']
    assert joined['gap_ahead_m'] == pytest.approx(6.75, abs=.01) and joined['gap_behind_m'] == pytest.approx(6.75, abs=.01)
    assert joined['to_lane_end_m'] == 150.
    assert found['after']['steady_after_s'] == 0. and found['after']['run_after_s'] == 10.
    assert min(found['hardest_m_s2'].values()) == -.5 and found['margin']['margin_m'] >= -.5
    assert series[0][1] == LINE and series[-1][1] == joined['order']              # the ramp car counts once it moves
    held = J.lines(found, dict(collisions=0, emergencies=0, controlled_emergencies=0, stops=0, cut_ins=1))
    assert [line['passed'] for line in held] == [True] * 10, [line for line in held if not line['passed']]
    assert held[0]['value']['cut_ins'] == 1                                       # reported beside the line, not judged


def test_a_merge_without_its_radio_agreement_or_with_a_stop_fails_the_lines_that_say_so(tmp_path):
    folder = made_up(tmp_path)
    found, _ = J.measure(folder, report(acked=False), 'agent_0', LINE, SETTINGS, LaneEnd())
    held = J.lines(found, {})
    assert [line['passed'] for line in held].count(False) == 1 and not held[2]['passed']
    found, _ = J.measure(folder, report(on_place=False), 'agent_0', LINE, SETTINGS, LaneEnd())
    held = J.lines(found, dict(stops=1))
    assert not held[0]['passed'] and not held[2]['passed']
    assert held[3]['passed'] and held[4]['passed']                                # the call's own place is used then


def test_a_late_merge_leaves_too_little_run_to_judge_the_line_and_says_so(tmp_path):
    found, _ = J.measure(made_up(tmp_path, seconds=20.), report(), 'agent_0', LINE, SETTINGS, LaneEnd())
    held = J.lines(found, {})
    assert found['after']['run_after_s'] == 5. and not held[6]['passed']
    assert all(line['passed'] for i, line in enumerate(held) if i != 6)


def test_a_ramp_car_that_never_moves_over_fails_every_line_about_the_merge(tmp_path):
    found, _ = J.measure(made_up(tmp_path, start=99., end=99.), report(), 'agent_0', LINE, SETTINGS, LaneEnd())
    assert found['change_start_t'] is None and 'entry' not in found
    held = J.lines(found, {})
    assert [line['passed'] for line in held] == [True, False, False, False, False, False, False, True, False, True]


def test_the_merge_runs_are_counted_on_the_merge_allowance_and_stop_after_two_without_a_clean_merge(tmp_path,
                                                                                                    monkeypatch):
    assert J.LEDGER == 'merge' and L.LEDGERS['merge']['seconds'] == 600. and J.ROUNDS == 2
    assert J.record_name('merge') == 'M1-merge' and J.record_name('merge', 2) == 'M1-merge-2'
    monkeypatch.setattr(J, 'EVIDENCE', tmp_path)
    assert J.may_try()
    keep = lambda name, passed: (tmp_path / f'{name}.json').write_text(json.dumps(dict(
        schema=J.SCHEMA, record=name, passed=passed)), encoding='utf-8')
    keep('M1-merge', False)
    assert J.may_try()
    keep('M1-merge-2', False)
    assert not J.may_try()                                                        # two rounds, no clean merge: stop
    keep('M1-merge-3', True)
    assert J.may_try()
    assert all(value is not None for value in J.LIMITS.values())


def test_each_check_has_its_own_records_and_its_own_stop_rule(tmp_path, monkeypatch):
    assert J.record_name('la-merge') == 'M2-la-merge' and J.record_name('la-merge', 2) == 'M2-la-merge-2'
    monkeypatch.setattr(J, 'EVIDENCE', tmp_path)
    keep = lambda name, passed: (tmp_path / f'{name}.json').write_text(json.dumps(dict(
        schema=J.SCHEMA, record=name, passed=passed)), encoding='utf-8')
    keep('M1-merge', False)
    keep('M1-merge-2', False)
    assert not J.may_try('merge') and J.may_try('la-merge')                       # the I-110's runs do not count
    keep('M2-la-merge', False)
    assert J.may_try('la-merge') and J.judged('la-merge') == [('M2-la-merge', False)]
    keep('M2-la-merge-2', False)
    assert not J.may_try('la-merge')
