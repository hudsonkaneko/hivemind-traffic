"""Hive-mind MAPPO plan v01, Phase 1: a whole call through the cooperative driver, on a stand-in road.

No SUMO. Expert v12's own decision is replaced by a stub that returns a scripted record, so what is tested is the
cooperative layer around it (traffic/hivemind_driver.RuleExpert): a waiting car asks, the car behind the gap offers,
is confirmed, follows the asker's ghost, and is released when the asker is in. The real loop is checked in SUMO by
experiments/hivemind_check.py."""
import pytest

from traffic import hivemind_call as C
from traffic import hivemind_driver as D
from traffic import v16_rule_expert_v12 as v12

DT = .1
QUIET = dict(junction=None, mandatory=None, lane=0, maneuver=False, safety=None, curve=None)


class Road:
    """The parts of the environment the cooperative layer reads: states, who is ours, the time, own-lane
    neighbours, the lane the asker is entering, and the distance to the end of a lane."""

    def __init__(self, states, entry=None, lane_end=None):
        self.states, self.time, self.directory, self.task = states, 0., 'episode-test', 'merge'
        self.agents = sorted(a for a in states if a.startswith('agent'))
        self.flow_contexts = {a: dict(entry=dict(target_lane=lane)) for a, lane in (entry or {}).items()}
        self.lane_end = lane_end or {}
        self.near = {}

    def _context(self, agent):
        mine = self.near.get(agent, {})
        return dict(neighbors=dict(own=dict(front=mine.get('front'), rear=mine.get('rear'))))

    def merge_distance(self, state):
        return self.lane_end.get(state['id'])


def car(name, x, y, speed):
    return dict(id=name, x=x, y=y, speed=speed, acceleration=0., length=4.8, angle=0., allowed_speed=26.8)


@pytest.fixture
def scripted(monkeypatch):
    """Replace v12's decision with a script, and note the extra terms each car's Level 1 was handed."""
    script, seen = {}, []

    def decide(self, env, agent, ceiling):
        seen.append((round(env.time, 1), agent, dict(D._NOW.get('extra') or {})))
        return 0., 0, dict(QUIET, t=env.time, agent=agent, **script.get(agent, {}))
    monkeypatch.setattr(v12.RuleExpert, 'decide', decide)
    return script, seen


def run(driver, road, ticks, each=None):
    records = []
    for _ in range(ticks):
        driver._new_episode(road)
        now = {a: driver.decide(road, a, 2.) for a in road.agents}
        records.append(now)
        if each:
            each(now)
        road.time = round(road.time + DT, 1)
    return records


def test_a_yield_line_call_from_ask_to_done(scripted):
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 30., 0., 10.), agent_1=car('agent_1', 0., -150., 20.),
                     main_2=car('main_2', 0., -190., 20.)), entry=dict(agent_0='sb2_0'))
    road.near['agent_1'] = dict(rear=dict(id='main_2', bumper_gap_m=35.2, relative_speed_m_s=0.))
    to_point = dict(agent_0=80., agent_1=150.)
    driver = D.RuleExpert(lambda: road, record=False)
    driver._distances = lambda env, vehicle: {'sb2_0': to_point[vehicle]} if to_point.get(vehicle, 0.) > 0. else {}
    script['agent_0'] = dict(junction=dict(committed=False, waited_for=['agent_1'], stop_line=60.))

    def move(now):
        term = (now['agent_1'][2].get('hivemind') or {}).get('ghost_term') or 0.
        road.states['agent_1']['acceleration'] = term
        road.states['agent_1']['speed'] += term * DT
        for name in ('agent_0', 'agent_1'):
            to_point[name] -= road.states[name]['speed'] * DT
        road.states['agent_1']['y'] += road.states['agent_1']['speed'] * DT
    records = run(driver, road, 30, move)

    asker, helper = driver.managers['agent_0'], driver.managers['agent_1']
    events = [(e['t'], e['event']) for e in asker.events]
    assert events[:3] == [(0., 'ask'), (.2, 'confirm'), (.4, 'acked')]         # about 0.4 s, as the plan says
    assert asker.call['rear'] == 'agent_1' and helper.role == C.REAR
    terms = [extra['ghost'] for _, agent, extra in seen if agent == 'agent_1' and 'ghost' in extra]
    assert terms and all(-1.0 <= term <= 2. for term in terms) and min(terms) < 0.     # it eases off, gently
    assert all('ghost' not in extra for _, agent, extra in seen if agent == 'agent_0')  # the asker drives as v12 does
    last = records[-1]['agent_1'][2]['hivemind']
    assert last['role'] == C.REAR and last['call'] == 'agent_0#1' and last['ghost_gap'] is not None
    assert records[-1]['agent_0'][2]['hivemind'] == dict(role='asker', call='agent_0#1', state='confirmed',
                                                         ghost_gap=None, ghost_term=None)

    script['agent_0'] = {}                                                      # the asker is in: no junction left
    run(driver, road, 5, move)
    assert asker.call is None and asker.outcomes[0]['outcome'] == 'done' and helper.role is None
    report = driver.hive_report()
    assert report['tally']['calls'] == 1 and report['tally']['done'] == 1 and report['tally']['acked'] == 1
    call = report['calls'][0]
    assert call['outcome'] == 'done' and call['helper']['car'] == 'agent_1' and call['helper']['lost_s'] > 0.
    assert call['helper']['hardest_m_s2'] >= -1.0 and call['behind'] == dict(
        car='main_2', driver='background', speed_then_m_s=20., fell_back_m=0., lost_s=0., hardest_m_s2=0.,
        decisions=call['behind']['decisions'])
    assert report['groups'] == dict(asks=1, same=1, missed_by_nearest=0)       # both rules named the same car
    assert report['channel']['counts']['delivered'] > 0 and report['driver'] == D.DRIVER


def test_a_lane_change_call_starts_after_one_second_of_refusals(scripted):
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 0., 0., 14.), agent_1=car('agent_1', -3.66, -40., 18.),
                     agent_2=car('agent_2', 3.66, -40., 18.)), lane_end=dict(agent_0=140.))
    driver = D.RuleExpert(lambda: road, record=False)
    script['agent_0'] = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))

    def move(now):
        term = (now['agent_1'][2].get('hivemind') or {}).get('ghost_term') or 0.
        road.states['agent_1']['speed'] += term * DT
        for name in road.agents:
            road.states[name]['y'] += road.states[name]['speed'] * DT
    run(driver, road, 9, move)
    assert driver.managers['agent_0'].call is None                               # refused for 0.9 s: not yet
    run(driver, road, 16, move)
    asker, helper, other = (driver.managers[a] for a in ('agent_0', 'agent_1', 'agent_2'))
    assert asker.call and asker.call['need']['mode'] == 'beside' and asker.call['need']['side'] == 1
    assert asker.call['rear'] == 'agent_1' and helper.role == C.REAR
    assert asker.call['group'] == ['agent_1']                                    # the car on the wrong side is not asked
    assert other.role is None and other.events == []
    terms = [extra['ghost'] for _, agent, extra in seen if agent == 'agent_1' and 'ghost' in extra]
    assert terms and min(terms) == -1.0                                          # it falls back at the call's limit

    script['agent_0'] = dict(maneuver=True)                                      # the change is under way
    run(driver, road, 3, move)
    assert asker.call is not None and asker.call['need']['mode'] == 'beside'     # the call holds while it changes
    script['agent_0'] = {}                                                      # and ends when it is in
    run(driver, road, 4, move)
    assert asker.call is None and asker.outcomes[0]['outcome'] == 'done' and helper.role is None


def test_a_helper_that_ends_up_beside_or_past_the_asker_withdraws(scripted):
    """Code check 1's flaw: the asker slowed to a crawl, the helper passed it and went on braking for the call.
    Now it stops slowing at its floor, and withdraws once the asker is no longer ahead of it."""
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 0., 0., 12.), agent_1=car('agent_1', -3.66, -45., 12.)),
                lane_end=dict(agent_0=140.))
    driver = D.RuleExpert(lambda: road, record=False)
    script['agent_0'] = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))
    slowest = []

    def move(now):
        term = (now['agent_1'][2].get('hivemind') or {}).get('ghost_term') or 0.
        road.states['agent_1']['speed'] += term * DT
        slowest.append(road.states['agent_1']['speed'])
        if road.time >= 2.:                                                      # the asker brakes to a crawl
            road.states['agent_0']['speed'] = max(3., road.states['agent_0']['speed'] - .2)
        for name in road.agents:
            road.states[name]['y'] += road.states[name]['speed'] * DT
    run(driver, road, 30, move)
    helper = driver.managers['agent_1']
    assert helper.role == C.REAR
    run(driver, road, 120, move)
    assert min(slowest) >= 10. - .1 - 1e-6                    # 2 m/s under the 12 it agreed at (one step's overshoot)
    assert helper.role is None and 'withdraw' in [e['event'] for e in helper.events]
    assert [e.get('reason') for e in helper.events if e['event'] == 'withdraw'] == ['no longer behind the asker']
    assert [e['event'] for e in helper.events].count('helping') == 1            # a late confirm does not bring it back
    assert driver.managers['agent_0'].outcomes[0]['outcome'] == 'helper_cannot'
    after = [extra for t, agent, extra in seen if agent == 'agent_1'][-10:]
    assert all('ghost' not in extra for extra in after)                          # and it drives on as v12 does


def test_a_car_whose_own_merge_is_still_being_graded_declines(scripted):
    """Code check 2: a car that helped in the 8 s after its own merge dropped its own speed match from 0.75 to
    0.47. So it declines until its merge is settled."""
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 0., 0., 14.), agent_1=car('agent_1', -3.66, -40., 18.)),
                lane_end=dict(agent_0=140.))

    class Tracker:
        status = 'pending'
    road.merge_trackers = dict(agent_1=Tracker())
    driver = D.RuleExpert(lambda: road, record=False)
    script['agent_0'] = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))

    def move(now):
        for name in road.agents:
            road.states[name]['y'] += road.states[name]['speed'] * DT
    run(driver, road, 16, move)
    asker = driver.managers['agent_0']
    assert asker.outcomes[0]['outcome'] == 'declined' and asker.outcomes[0]['offers'] == dict(agent_1=C.DECLINE)
    assert {e.get('reason') for e in driver.managers['agent_1'].events if e['event'] == 'offer'} == {'own merge'}
    assert all('ghost' not in extra for _, _, extra in seen)
    Tracker.status = 'stable'                                                    # once it is settled, it helps
    run(driver, road, 40, move)
    assert asker.call is not None and asker.call['rear'] == 'agent_1'


def test_a_helper_keeps_its_place_while_the_asker_moves_into_its_lane(scripted):
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 0., 0., 14.), agent_1=car('agent_1', -3.66, -40., 14.)),
                lane_end=dict(agent_0=140.))
    driver = D.RuleExpert(lambda: road, record=False)
    script['agent_0'] = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))

    def move(now):
        for name in road.agents:
            road.states[name]['y'] += road.states[name]['speed'] * DT
    run(driver, road, 20, move)
    helper = driver.managers['agent_1']
    assert helper.role == C.REAR
    script['agent_0'] = dict(maneuver=True)                                      # the asker starts across
    for step in range(30):
        road.states['agent_0']['x'] = -3.66 * (step + 1) / 30.                   # and ends in the helper's lane
        run(driver, road, 1, move)
    assert helper.role == C.REAR and 'withdraw' not in [e['event'] for e in helper.events]
    script['agent_0'] = {}
    run(driver, road, 4, move)
    assert driver.managers['agent_0'].outcomes[0]['outcome'] == 'done' and helper.role is None


def test_a_car_that_will_pass_first_is_not_asked_to_fall_back(scripted):
    """The same lane change with the car in the wanted lane only 15 m behind and 4 m/s faster: it will be past the
    asker before the gap is needed, so it offers to be the car ahead, nobody can be the car behind, and the call
    ends. The asker then changes lanes behind it by v12's own test, with no help needed."""
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 0., 0., 14.), agent_1=car('agent_1', -3.66, -15., 18.)),
                lane_end=dict(agent_0=140.))
    driver = D.RuleExpert(lambda: road, record=False)
    script['agent_0'] = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))

    def move(now):
        for name in road.agents:
            road.states[name]['y'] += road.states[name]['speed'] * DT
    run(driver, road, 16, move)
    asker = driver.managers['agent_0']
    assert asker.call is None and asker.outcomes[0]['outcome'] == 'declined'
    assert asker.outcomes[0]['offers'] == dict(agent_1=C.FRONT)
    assert all('ghost' not in extra for _, _, extra in seen)
    assert not asker.can_ask(road.time)                                          # and it waits before asking again


def test_with_calls_off_nothing_is_added(scripted):
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 30., 0., 10.), agent_1=car('agent_1', 0., -150., 20.)),
                entry=dict(agent_0='sb2_0'))
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(calls=False))
    script['agent_0'] = dict(junction=dict(committed=False, waited_for=['agent_1'], stop_line=60.))
    records = run(driver, road, 20)
    assert driver.managers == {} and driver.channel.counts == {}
    assert all(extra == {} for _, _, extra in seen)
    assert all('hivemind' not in record for now in records for _, _, record in now.values())


def test_a_helper_that_passes_the_point_withdraws(scripted):
    script, seen = scripted
    road = Road(dict(agent_0=car('agent_0', 30., 0., 2.), agent_1=car('agent_1', 0., -60., 20.)),
                entry=dict(agent_0='sb2_0'))
    to_point = dict(agent_0=80., agent_1=60.)
    driver = D.RuleExpert(lambda: road, record=False)
    driver._distances = lambda env, vehicle: {'sb2_0': to_point[vehicle]} if to_point.get(vehicle, 0.) > 0. else {}
    script['agent_0'] = dict(junction=dict(committed=False, waited_for=['agent_1'], stop_line=60.))
    driver._new_episode(road)                                                    # a new episode clears every call
    driver.managers['agent_1'] = helper = C.CallManager('agent_1')
    helper.helping = dict(call='agent_0#1', asker='agent_0', role=C.REAR, since_t=0., heard_t=0., urgency_s=9.,
                          need=dict(mode='stream', lane='sb2_0', to_point_m=80., speed=2., length=4.8))
    to_point['agent_1'] = 0.                                                     # it has reached the point
    _, _, record = driver.decide(road, 'agent_1', 2.)
    assert helper.role is None and [e['event'] for e in helper.events] == ['withdraw']
    assert 'ghost' not in seen[-1][2]
