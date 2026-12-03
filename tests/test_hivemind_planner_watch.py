"""Cooperative planner, phase 1: the watch driver (experiments/hivemind_planner_watch.py). No SUMO and no ledger.

The road is a stand-in environment on the I-110 network kept in the repository: its lane map is the real one
(`traffic.i110_policy_interface.LaneGraph`), its cars are placed by hand and moved at their own speeds. Expert v12's
decision is replaced by a small script, as in tests/test_hivemind_v02.py, so every other line that runs is the
hive-mind driver's own. What is tested: that the watch driver hands back the parent's decision untouched and leaves
the parent's state as a plain rule:hivemind-v05 has it, that it draws no random number, and that the record it
writes is the build spec's and is read by the planner screen (experiments/hivemind_planner_view.py)."""
import copy
import json
import math
import random
from pathlib import Path

import pytest

from experiments import hivemind_planner_view as V
from experiments import hivemind_planner_watch as W
from experiments import hivemind_pool as HP
from experiments import hivemind_room as R
from traffic import hivemind_call as C
from traffic import hivemind_channel
from traffic import hivemind_driver as H
from traffic import hivemind_planner as PL
from traffic import hivemind_predict as P
from traffic import v16_rule_expert_v12 as v12
from traffic.i110_policy_interface import LaneGraph

pytest.importorskip('sumolib')
ROOT = Path(__file__).resolve().parents[1]
NET = ROOT / 'documentation/evidence/i110-merge-blocking-v01/network-v02.net.xml'
RAMP, MAIN = ['mlk_on', 'sb2', 'sb3', 'sb4', 'sb5'], ['sb0', 'sb1', 'sb2', 'sb3', 'sb4', 'sb5']
LANES = V.load_lanes(NET)
RAMP_M = LANES['mlk_on_0']['length']                       # 296.89 m: the stop line is the ramp lane's end
V05 = dict(HP.DRIVERS[HP.V05], seed=7)
ROUTES = """<routes>
    <vType id="controlled" carFollowModel="ACC" tau="1.5" accel="2" decel="4.5" speedFactor="1" minGap="2.5"/>
    <vType id="native_cautious" carFollowModel="IDM" tau="2.0" accel="1.6" decel="4.5" speedFactor="0.94" minGap="2.5"/>
    <vehicle id="agent_0" type="controlled" route="ramp"/><vehicle id="agent_1" type="controlled" route="main"/>
    <vehicle id="stream" type="native_cautious" route="main"/><vehicle id="lost" type="unknown" route="main"/>
</routes>"""


def car(name, lane, pos, speed):
    x, y, hx, hy = V.lane_point(LANES, lane, pos)
    return dict(id=name, x=x, y=y, speed=speed, acceleration=0., length=4.8, angle=V.heading_angle(hx, hy),
                allowed_speed=min(26.8224, P.paths_from_net(NET).limit[lane]), lane_id=lane, lane_position=pos,
                route=RAMP if lane.startswith('mlk') else MAIN)


class Road:
    """The environment as the watch driver and the hive-mind driver read it, and nothing more."""

    def __init__(self, directory, cars, mandatory=()):
        self.states = {c['id']: c for c in cars}
        self.time, self.directory, self.task, self.near = 0., directory, 'merge', {}
        self.agents = sorted(a for a in self.states if a.startswith('agent'))
        self.graph, self.mandatory = LaneGraph(NET), set(mandatory)
        self.flows()

    def flows(self):
        """The environment's flow context of each car of ours, as far as the drivers read it."""
        self.flow_contexts = {}
        for agent in self.agents:
            s = self.states[agent]
            entry = dict(known=True, entry_active=False, target_lane=None)
            if s['lane_id'] == 'mlk_on_0':
                entry = dict(known=True, entry_active=True, target_lane='sb2_0',
                             distance_to_start_m=RAMP_M - s['lane_position'])
            beside = self.graph.adjacent(s['lane_id'], 1)[0] if agent in self.mandatory else None
            self.flow_contexts[agent] = dict(entry=entry, corridors=dict(left=dict(lane_id=beside)))

    def _context(self, agent):
        mine = self.near.get(agent, {})
        return dict(neighbors=dict(own=dict(front=mine.get('front'), rear=mine.get('rear'))))

    def merge_distance(self, state):
        return 400.

    def step(self):
        for s in self.states.values():
            s['lane_position'] += s['speed'] * .1
            s['x'], s['y'] = V.lane_point(LANES, s['lane_id'], s['lane_position'])[:2]
        self.time = round(self.time + .1, 1)
        self.flows()


@pytest.fixture
def scripted(monkeypatch):
    """Expert v12's decision replaced by a script: a ramp car waits at its yield line as v05 records it, and a car
    listed in `road.mandatory` must change to the left and is refused."""
    def decide(self, env, agent, ceiling):
        state = env.states[agent]
        junction = mandatory = None
        if env.flow_contexts[agent]['entry']['entry_active']:
            stop = RAMP_M - state['lane_position']
            junction = dict(committed=False, dilemma=False, arrive_s=round(stop / 12. + 3., 2), go_s=round(stop / 12., 2),
                            entry_m_s=6.5, hold_m_s=.5, stop_need=1., rear=None, gap_at_entry=None, response=None,
                            waited_for=['stream'], kept=False, stop_line=round(stop, 2))
        elif agent in env.mandatory:
            mandatory = 1
        record = dict(t=round(env.time, 3), agent=agent, v=state['speed'], a=0., target=13., curve=None,
                      ceiling=ceiling, lane=0, reason=None, mandatory=mandatory, maneuver=False, leaders=[],
                      mask=[0, 1, 0], safety=dict(delta=1, safe=False, mask=False) if mandatory else None,
                      junction=junction)
        return .4, 0, record
    monkeypatch.setattr(v12.RuleExpert, 'decide', decide)


def yield_road(directory, extra=()):
    """agent_0 on the ramp 67 m before its stop line, agent_1 on the through lane it will want later, a human car
    in the lane the ramp meets, one beside the road and one far up the road that none of ours can see."""
    return Road(directory, [car('agent_0', 'mlk_on_0', 230., 12.), car('agent_1', 'sb1_1', 150., 20.),
                            car('stream', 'sb1_0', 60., 20.), car('near', 'sb1_3', 120., 22.),
                            car('far', 'sb4_1', 60., 22.), *extra])


def drive(driver, road, ticks):
    out = []
    for _ in range(ticks):
        driver._new_episode(road)
        out.append({agent: driver.decide(road, agent, 1.6) for agent in road.agents})
        road.step()
    return out


def read(directory):
    with open(Path(directory) / W.LOG, encoding='utf-8') as handle:
        return [json.loads(line) for line in handle]


# --------------------------------------------------------------------------- it is v05 and changes nothing

def test_the_watch_driver_is_v05_with_three_methods_that_call_the_parent_first():
    assert issubclass(W.Watch, H.RuleExpert) and W.PARENT == HP.V05 and W.DRIVER == HP.V05.replace('v05', 'v07-watch')
    assert W.EVERY == R.EVERY and W.SCHEMA == V.SCHEMA == PL.SCHEMA and W.LOG == V.RECORD and W.SEEN_M == 120.
    own = {name for name in vars(W.Watch) if not name.startswith('__')}
    assert {name for name in own if not name.startswith('_watch_')} == {'_start', '_begin_tick', 'decide', 'planner_errors'}
    parent = {name for name in dir(H.RuleExpert)}
    assert not {name for name in own if name.startswith('_watch_')} & parent      # nothing of the parent's is replaced
    driver = W.Watch(lambda: None, hive=V05, name=W.DRIVER)
    assert driver.name == W.DRIVER and driver.hive == dict(H.HIVE, **V05)
    assert not {name for name in vars(driver) if name.startswith('_watch_')} & set(vars(H.RuleExpert(lambda: None, hive=V05)))


def test_once_it_is_registered_the_pool_builds_it_with_v05s_settings():
    """The id is added to experiments/hivemind_pool.py by the main session (the build spec's "Lines in existing
    files"). Until then this is skipped; after, it holds the registration to the probe's pattern."""
    if not hasattr(HP, 'WATCH'):
        pytest.skip('rule:hivemind-v07-watch is not registered in experiments/hivemind_pool.py yet')
    assert HP.WATCH == W.DRIVER and HP.DRIVERS[HP.WATCH] == HP.DRIVERS[HP.V05]
    driver = HP._driver(HP.WATCH)
    assert type(driver) is W.Watch and driver.name == W.DRIVER
    assert driver.hive == dict(H.HIVE, **HP.DRIVERS[HP.V05], seed=0) and type(HP._driver(HP.V05)) is H.RuleExpert


def test_the_decision_handed_back_is_the_parents_own_object_untouched(tmp_path, monkeypatch):
    road = yield_road(tmp_path)
    record = dict(t=0., agent='agent_0', curve=None, ceiling=1.6, mandatory=None, maneuver=False, lane=0, mask=[0, 1, 0],
                  junction=dict(committed=False, go_s=5.6, arrive_s=8.6, entry_m_s=6.5, waited_for=['stream'],
                                rear=None, hold_m_s=.5, stop_line=66.89), safety=None)
    answer = (.37, 0, record)
    monkeypatch.setattr(H.RuleExpert, 'decide', lambda self, env, agent, ceiling: answer)
    driver = W.Watch(lambda: road, record=False, hive=V05, name=W.DRIVER)
    driver._new_episode(road)
    driver._begin_tick(road)                              # the parent's decide calls this; the stand-in does not
    before, states = copy.deepcopy(record), copy.deepcopy(road.states)
    flows = copy.deepcopy(road.flow_contexts)
    out = driver.decide(road, 'agent_0', 1.6)
    assert out[0] is answer[0] and out[1] is answer[1] and out[2] is record and record == before
    assert road.states == states and road.flow_contexts == flows and driver.planner_errors == 0
    kinds = [line['kind'] for line in read(tmp_path)]
    assert kinds == ['head', 'frame', 'predict', 'plan']   # and the plan was made from that record


def test_it_drives_and_leaves_the_parents_state_exactly_as_plain_v05_does(tmp_path, scripted):
    """The same road and script under rule:hivemind-v05 and under the watch driver: every decision, every call and
    every message counted by the channel is the same, and the random number generators are where they were."""
    random.seed(11)
    plain_road, watch_road = yield_road(None), yield_road(tmp_path)
    plain = H.RuleExpert(lambda: plain_road, record=False, hive=V05, name=HP.V05)
    watch = W.Watch(lambda: watch_road, record=False, hive=V05, name=W.DRIVER)
    numpy = pytest.importorskip('numpy')
    state, numpy_state = random.getstate(), numpy.random.get_state()[1].copy()
    first, second = drive(plain, plain_road, 40), drive(watch, watch_road, 40)
    assert first == second and json.dumps(first, sort_keys=True) == json.dumps(second, sort_keys=True)
    assert plain.channel.counts == watch.channel.counts and plain.channel.counts['sent'] > 0
    assert plain.channel.queue == watch.channel.queue and plain.channel.serial == watch.channel.serial
    assert C.tally(plain.managers.values()) == C.tally(watch.managers.values())
    for name in ('_tick', '_tick_time', '_refused', '_side', '_inbox', '_floor', '_wanted', '_candidate', '_commit',
                 '_behind', '_dist', '_dist_time', '_stopped'):
        assert getattr(plain, name) == getattr(watch, name), name
    report = lambda d: {k: v for k, v in d.hive_report().items() if k != 'driver'}             # noqa: E731
    assert report(plain) == report(watch)
    assert random.getstate() == state and (numpy.random.get_state()[1] == numpy_state).all()
    assert watch.planner_errors == 0 and not any(line['kind'] == 'error' for line in read(tmp_path))
    assert plain_road.states == watch_road.states


# --------------------------------------------------------------------------- the record

def test_the_record_is_the_build_specs_and_the_planner_screen_reads_it(tmp_path, scripted):
    (tmp_path / 'routes.rou.xml').write_text(ROUTES, encoding='utf-8')
    road = yield_road(tmp_path)
    driver = W.Watch(lambda: road, record=False, hive=V05, name=W.DRIVER)
    drive(driver, road, 26)
    lines = read(tmp_path)
    by = {}
    for line in lines:
        by.setdefault(line['kind'], []).append(line)
    assert set(by) == {'head', 'frame', 'predict', 'plan', 'msg'} and lines[0]['kind'] == 'head'
    head, = by['head']
    assert (head['schema'], head['driver'], head['every'], head['horizon_s'], head['step_s'], head['seen_m']) == (
        'hivemind_planner_v01', W.DRIVER, 5, 10., .5, 120.)
    assert head['settings'] == json.loads(json.dumps(P.BAND)) and head['planner'] == json.loads(json.dumps(PL.SETTINGS))
    assert head['car_width_m'] == 1.8 and 'default' in head['car_width_from'] and head['mode'] == 'watch'
    assert head['sumo_types'] == 3 and head['network'] == NET.name and head['lane_limits_differ'] is None
    assert set(head['checks']) == set(PL.CHECKS) and 'every' in head['when'] and 'straight line' in head['seen']
    # a frame every decision, with every car; a prediction and a plan every fifth
    assert [f['t'] for f in by['frame']] == [round(.1 * k, 1) for k in range(26)]
    assert all(set(f['cars']) == set(road.states) and all(len(row) == 8 for row in f['cars'].values()) for f in by['frame'])
    first = by['frame'][0]['cars']
    assert first['agent_0'][:5] == [1, 'mlk_on_0', 230., 12., 4.8] and first['far'][0] == 0
    assert first['agent_0'][5:7] == [round(v, 2) for v in V.lane_point(LANES, 'mlk_on_0', 230.)[:2]]
    assert [p['t'] for p in by['predict']] == [p['t'] for p in by['plan']] == [0., .5, 1., 1.5, 2., 2.5]
    predict = by['predict'][0]
    spot = lambda name: (road.states[name]['x'], road.states[name]['y'])                       # noqa: E731
    assert predict['ours'] == ['agent_0', 'agent_1'] and predict['left_out'] == []
    assert 'far' not in predict['seen'] and 'far' not in predict['paths'] and 'far' not in predict['band']
    assert all(min(math.dist(spot(h), spot(a)) for a in road.agents) > 120. for h in ('far',))
    assert set(predict['seen']) == {'stream', 'near'} and set(predict['band']) == set(predict['paths']) == {
        'agent_0', 'agent_1', 'stream', 'near'}
    for rows in predict['band'].values():
        assert len(rows['lo']) == len(rows['mid']) == len(rows['hi']) == 21 and rows['mid'][0] == 0.
        assert all(a <= b <= c for a, b, c in zip(rows['lo'], rows['mid'], rows['hi']))
    assert predict['paths']['agent_0'][:3] == [['mlk_on_0', -230., 296.89], [':n2_5_0', 66.89, 2.], ['sb2_0', 68.89, 173.15]]
    assert predict['band']['agent_0']['lo'][-1] < 66.89               # a car of ours waits at its yield line in every run
    assert predict['band']['agent_0']['hi'][-1] < 66.89
    plan = by['plan'][0]
    assert (plan['agent'], plan['task'], plan['target_lane'], plan['to_point_m'], plan['stop_line_m']) == (
        'agent_0', 'yield', 'sb2_0', 68.89, 66.89)
    assert plan['path'] == predict['paths']['agent_0'] and plan['candidates'] > 0
    assert plan['candidates'] == plan['feasible'] + sum(plan['refused'].values()) and plan['costed'] <= 5
    assert plan['v05'] == dict(committed=False, go_s=5.57, arrive_s=8.57, entry_m_s=6.5, waited_for=['stream'], rear=None,
                               hold_m_s=.5)
    assert plan['limits'] == dict(accel_m_s2=1.55, cap_m_s=13.11, ceiling_m_s2=1.6, graded=False)
    chosen = plan['chosen']
    assert chosen is not None and set(chosen) == {'front', 'rear', 'cross_s', 'cross_m_s', 'shape', 'profile',
                                                  'lane_change_s', 'cost', 'checks', 'line_s', 'line_m_s'}
    assert 0. < chosen['line_s'] < chosen['cross_s'] and chosen['line_m_s'] > 0.        # the stop line comes first
    assert chosen['shape'] in PL.SHAPES and chosen['lane_change_s'] is None and 0. < chosen['cross_s'] <= 10.
    assert len(chosen['profile']) == 21 and chosen['profile'][0] == [0., 0., 12.]
    assert set(chosen['cost']) == {'own_s', 'lost_s', 'others_s', 'comfort', 'total'} and chosen['checks']['speed_match'] is None
    assert max(p[2] for p in chosen['profile'] if p[1] <= 68.89) <= 13.11 + 1e-6
    # the planner screen reads it: the record, the planned path, a predicted path, the gap and the panel's words
    record = V.Record.read(tmp_path / W.LOG)
    assert record.head == head and len(record.frames) == 26 and len(record.plans['agent_0']) == 6 and not record.fixture
    assert record.car_width_m == 1.8 and record.plan('agent_0', .3)['t'] == 0. and record.predict(1.2)['t'] == 1.
    places = V.planned(plan, 0., LANES)
    assert len(places) > 50 and places[0][:2] == pytest.approx(V.lane_point(LANES, 'mlk_on_0', 230.)[:2], abs=.01)
    crossing = V.plan_point(plan, plan['to_point_m'], chosen['cross_s'], LANES)
    assert crossing[:2] == pytest.approx(V.lane_point(LANES, 'sb2_0', 0.)[:2], abs=.02)
    points, low, high = V.predicted(predict, 'stream', 0., record, LANES)
    assert len(points) == 21 and low is not None and high is not None
    gap = V.gap_now(record.frame(0.)['cars'], chosen['front'], chosen['rear'], plan, predict, LANES)
    assert gap is None or gap['path'] is not None or (chosen['front'] is None and chosen['rear'] is None)
    words = V.plan_words(plan)
    assert words[0].startswith('gap chosen') and any('yield' in w for w in words) and any('candidates pass' in w for w in words)
    assert V.v05_words(plan) == ['not committed: waiting', 'go in 5.6 s, arrive at the line in 8.6 s',
                                 f'entry at {6.5 * V.MPH:.1f} mph (6.5 m/s)', 'waiting for: stream']
    picture, facts = V.render_frame(record, LANES, 1., car='agent_0')
    assert picture.size == V.SIZE and V.NOT_DRIVEN in facts['said'] and V.WATCH_LABEL in facts['said']
    assert facts['plan_t'] == 1. and V.FIXTURE_LABEL not in facts['said']
    # messages: every copy the channel was handed, at the decision's time, with the call it belongs to
    assert all(set(m) == {'kind', 't', 'from', 'to', 'what', 'call', 'first'} for m in by['msg'])
    assert {m['what'] for m in by['msg']} >= {'ask', 'offer'} and by['msg'][0]['first'] is True
    assert len(by['msg']) == driver.channel.counts['sent'] and len(record.msgs) == len(by['msg'])
    asks = [m for m in by['msg'] if m['what'] == 'ask']
    assert asks[0]['from'] == 'agent_0' and asks[0]['to'] == 'agent_1' and sum(m['first'] for m in asks) == 1
    assert record.pulses(asks[0]["t"] + .2)


def test_the_cars_own_sumo_numbers_come_from_the_episodes_route_file(tmp_path):
    (tmp_path / 'routes.rou.xml').write_text(ROUTES, encoding='utf-8')
    kinds, width = W.sumo_types(tmp_path / 'routes.rou.xml')
    assert kinds == dict(agent_0=(2., 4.5, 1.5, 2.5), agent_1=(2., 4.5, 1.5, 2.5), stream=(1.6, 4.5, 2., 2.5)) and width is None
    (tmp_path / 'wide.xml').write_text(ROUTES.replace('minGap="2.5"/>', 'minGap="2.5" width="2.1"/>', 1), encoding='utf-8')
    assert W.sumo_types(tmp_path / 'wide.xml')[1] == 2.1 and W.sumo_types(tmp_path / 'nothing.xml') == ({}, None)
    assert W.clean(dict(a=[1., math.inf, dict(b=math.nan)], c=(2, None))) == dict(a=[1., None, dict(b=None)], c=[2, None])
    assert W.lanes_of(NET) is W.lanes_of(NET) and W.lanes_of(NET).length['mlk_on_0'] == 296.89


def test_nothing_is_planned_while_no_car_of_ours_has_to_merge(tmp_path, scripted):
    road = Road(tmp_path, [car('agent_0', 'sb1_2', 20., 20.), car('h', 'sb1_2', 80., 20.)])
    driver = W.Watch(lambda: road, record=False, hive=V05, name=W.DRIVER)
    drive(driver, road, 11)
    kinds = [line['kind'] for line in read(tmp_path)]
    assert kinds == ['head'] + ['frame'] * 11                          # no prediction is made that nobody plans with
    road.directory = None                                              # and with no folder nothing is written
    drive(driver, road, 3)
    assert len(read(tmp_path)) == 12


def test_a_car_that_must_leave_its_lane_gets_a_lane_end_plan_in_the_screens_layout(tmp_path, scripted):
    road = Road(tmp_path, [car('agent_0', 'sb2_0', 30., 15.), car('ahead', 'sb2_1', 90., 21.),
                           car('behind', 'sb1_1', 150., 21.)], mandatory=['agent_0'])
    driver = W.Watch(lambda: road, record=False, hive=V05, name=W.DRIVER)
    drive(driver, road, 6)
    lines = read(tmp_path)
    plans = [line for line in lines if line['kind'] == 'plan']
    assert [p['t'] for p in plans] == [0., .5] and not any(line['kind'] == 'error' for line in lines)
    plan = plans[0]
    assert (plan['task'], plan['target_lane'], plan['stop_line_m']) == ('lane_end', 'sb2_1', None)
    # its own lanes first, to where they end; then the lanes it changes into, from the lane beside it on
    names = [entry[0] for entry in plan['path']]
    assert names[:3] == ['sb2_0', ':n3_1_0', 'sb3_0'] and names[3:6] == ['sb2_1', ':n3_1_1', 'sb3_1']
    assert plan['path'][0][1] == -30. and plan['path'][3][1] == -30. and names.index('sb2_1') == 3
    assert plan['to_point_m'] == pytest.approx(173.15 - 30. + 2. + 193., abs=.01)
    assert plan['v05'] == dict(committed=False, go_s=None, arrive_s=None, entry_m_s=None, waited_for=None,
                               lane_request=0, mask_allows=False, safe=False)
    assert plan['candidates'] == plan['feasible'] + sum(plan['refused'].values())
    assert set(plan['refused']) <= set(PL.CHECKS) and plan['limits']['graded'] is None
    record = V.Record.read(tmp_path / W.LOG)
    own, into = V.plan_chains(dict(plan, chosen=dict(lane_change_s=1.)))
    assert [e[0] for e in own] == names[:3] and [e[0] for e in into][:3] == names[3:6]
    chosen = plan['chosen']
    if chosen is not None:
        assert chosen['lane_change_s'] == chosen['cross_s'] and chosen['cost']['own_s'] == pytest.approx(chosen['cross_s'] + 3.1)
        assert chosen['checks']['speed_match'] is None and V.planned(plan, 0., LANES)
        gap = V.gap_now(record.frame(0.)['cars'], chosen['front'], chosen['rear'], plan, record.predict(0.), LANES)
        assert gap is None or gap['path'] is not None
        assert V.plan_words(plan)[1].startswith('lane change starts')
    else:
        assert V.plan_words(plan)[0] == 'no plan passes'
    assert V.v05_words(plan)[0] == 'not asking for the change yet'    # v05 does not ask for the change at this decision
    # the car behind is on the road before the lane beside us: it is in the prediction, placed along that lane
    predict = next(line for line in lines if line['kind'] == 'predict')
    assert set(predict['seen']) == {'ahead', 'behind'} and predict['paths']['behind'][0][0] == 'sb1_1'


# --------------------------------------------------------------------------- messages

def test_the_message_log_calls_the_channel_with_the_same_arguments_and_hands_back_its_result(monkeypatch):
    calls, answer = [], object()

    def send(self, step, sender, message, to):
        calls.append((self, step, sender, message, to))
        return answer
    monkeypatch.setattr(hivemind_channel.Channel, 'send', send)
    driver = W.Watch(lambda: None, record=False, hive=V05, name=W.DRIVER)
    assert type(driver.channel) is hivemind_channel.Channel
    driver._tick_time = 3.2
    message, to = dict(kind='ask', call='agent_0#1', need=dict(lane='sb2_1')), ['agent_3', 'agent_1']
    kept = (copy.deepcopy(message), list(to))
    assert driver.channel.send(32, 'agent_0', message, to) is answer
    assert len(calls) == 1 and calls[0][0] is driver.channel and calls[0][1:3] == (32, 'agent_0')
    assert calls[0][3] is message and calls[0][4] is to and (message, to) == kept          # the same objects, unchanged
    assert driver._watch_notes == [dict(kind='msg', t=3.2, **{'from': 'agent_0'}, to=['agent_1', 'agent_3'], what='ask',
                                        call='agent_0#1', first=True)]
    assert driver.channel.send(33, 'agent_0', message, ['agent_1']) is answer
    assert driver._watch_notes[1]['to'] == 'agent_1' and driver._watch_notes[1]['first'] is True
    driver.channel.send(34, 'agent_0', message, ['agent_1'])
    assert driver._watch_notes[2]['first'] is False                    # the same message to the same car again
    # a list of receivers that can be read only once is handed on unread, and a copy to itself is no message
    once = iter(['agent_1'])
    driver.channel.send(35, 'agent_0', message, once)
    assert calls[-1][4] is once and next(once) == 'agent_1' and len(driver._watch_notes) == 3
    driver.channel.send(36, 'agent_0', message, ['agent_0'])
    assert len(driver._watch_notes) == 3 and len(calls) == 5 and driver.planner_errors == 0
    # a new episode has a new channel, wrapped again
    old = driver.channel
    driver._start()
    assert driver.channel is not old and driver._watch_notes == [] and driver.channel.send(1, 'a', message, ['b']) is answer


def test_the_real_channel_delivers_exactly_as_without_the_log():
    plain, watch = hivemind_channel.Channel(250., 1, .3, 5), W.Watch(lambda: None, record=False, hive=dict(V05, loss=.3,
                                                                                                         seed=5)).channel
    where = dict(a=(0., 0.), b=(10., 0.), c=(400., 0.))
    for step in range(40):
        for channel in (plain, watch):
            channel.send(step, 'a', dict(kind='ask', call=step), ['b', 'c', 'a'])
            channel.send(step, 'b', dict(kind='ack', call=step), ['a'])
        assert plain.deliver(step, where) == watch.deliver(step, where)
    assert plain.counts == watch.counts and plain.counts['lost'] > 0 and plain.serial == watch.serial


# --------------------------------------------------------------------------- a planner that fails

def test_a_failing_planner_is_written_down_and_the_car_drives_on_as_v05(tmp_path, scripted, monkeypatch):
    plain_road, watch_road = yield_road(None), yield_road(tmp_path)
    plain = H.RuleExpert(lambda: plain_road, record=False, hive=V05, name=HP.V05)
    watch = W.Watch(lambda: watch_road, record=False, hive=V05, name=W.DRIVER)

    def broken(task, scene, lim, s=None):
        raise ZeroDivisionError('made up')
    monkeypatch.setattr(PL, 'plan', broken)
    assert drive(plain, plain_road, 12) == drive(watch, watch_road, 12)
    lines = read(tmp_path)
    errors = [line for line in lines if line['kind'] == 'error']
    assert watch.planner_errors == 3 == len(errors) and errors[0] == dict(
        kind='error', t=0., where='plan agent_0', count=1, error='ZeroDivisionError: made up')
    assert sum(line['kind'] == 'frame' for line in lines) == 12 and sum(line['kind'] == 'predict' for line in lines) == 3
    assert not any(line['kind'] == 'plan' for line in lines)
    assert V.Record.read(tmp_path / W.LOG).plans == {}                 # the screen passes over the error lines
    # a network that cannot be read: one error at the head, frames all the same, and no plan is tried
    monkeypatch.setattr(W, 'lanes_of', lambda path: (_ for _ in ()).throw(OSError('no such network')))
    other = tmp_path / 'other'
    other.mkdir()
    road = yield_road(other)
    blind = W.Watch(lambda: road, record=False, hive=V05, name=W.DRIVER)
    drive(blind, road, 6)
    kinds = [line['kind'] for line in read(other)]
    assert kinds.count('error') == 1 == blind.planner_errors and kinds.count('frame') == 6 and 'head' not in kinds
    assert read(other)[0]['where'] == 'head'


def test_an_episode_speed_limit_is_the_one_the_cars_are_predicted_under(tmp_path, scripted):
    """Code check 1 (December 3, 2026): on the I-110 row the environment's map held a lower limit than the network
    file on 51 lanes. The watch driver then reads the lanes' limits from the map, on a copy of the shared table."""
    import types
    from experiments import hivemind_planner_watch as W
    shared = W.lanes_of(NET)
    lane = next(iter(shared.limit))
    lower = shared.limit[lane] - 5.
    env = types.SimpleNamespace(graph=types.SimpleNamespace(path=NET, speed_limits={**shared.limit, lane: lower}),
                                directory=None, time=0.)
    driver = object.__new__(W.Watch)
    driver.name = W.DRIVER
    head = W.Watch._watch_first(driver, env)
    assert head['lane_limits_differ'] == 1 and head['lane_limits'] == "the environment's"
    assert driver._watch_net.limit[lane] == lower and driver._watch_net is not shared
    assert W.lanes_of(NET).limit[lane] == lower + 5.          # the shared table is untouched
    same = types.SimpleNamespace(graph=types.SimpleNamespace(path=NET, speed_limits=dict(shared.limit)),
                                 directory=None, time=0.)
    other = object.__new__(W.Watch)
    other.name = W.DRIVER
    head = W.Watch._watch_first(other, same)
    capped = sum(limit > W.P.COMMON['max_speed'] + 1e-6 for limit in shared.limit.values())
    assert head['lane_limits_differ'] == capped          # only lanes above the cars' own top speed count
    assert (other._watch_net is shared) == (capped == 0)


def test_the_charged_step_has_its_own_phase_allowance_and_the_users_words():
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_planner_watch as W
    assert B.PHASES['pw'] == 'hivemind-10' and B.phase_of('pw-01') == 'hivemind-10'
    assert list(B.PHASES.values()).count('hivemind-10') == 1
    assert B.ALLOWANCE['hivemind-10'] == dict(decisions=218_000, seconds=120.)
    words = B.AUTHORIZATIONS['hivemind-10']
    assert '"start 0 and 1 but also i want the projected path to be visualized as well."' in words
    assert 'about a 120 s raise' in words and W.DRIVER in words and 'No fresh validation row and no held-out row' in words
    for source in ('traffic/hivemind_predict.py', 'traffic/hivemind_planner.py', 'experiments/hivemind_planner_watch.py'):
        assert source in B.SOURCES
    with __import__('pytest').raises(ValueError):          # development rows only: the set's own guards still hold
        B.tasks_of([dict(driver=W.DRIVER, row_set=B.VAL2, rows='0')], {B.VAL2: [None]}, phase='hivemind-10')

