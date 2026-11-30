"""Hive-mind MAPPO plan v01, Phase 1: whole calls through the cooperative driver, on a stand-in road.

No SUMO. Expert v12's own decision is replaced by a stub that returns a scripted record, so what is tested is the
cooperative layer around it (traffic/hivemind_driver.RuleExpert): a waiting car asks, the car behind the gap offers,
is confirmed, follows the asker's ghost, and is released when the asker is in. Several of these tests pin down flaws
that the SUMO code checks found (experiments/hivemind_check.py); each says which."""
import pytest

from traffic import hivemind_call as C
from traffic import hivemind_driver as D
from traffic import v16_rule_expert_v12 as v12

DT = .1
QUIET = dict(junction=None, mandatory=None, lane=0, maneuver=False, safety=None, curve=None)
BLOCKED = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))      # a lane change it must make, refused
RAMP, WANTED, OTHER = 'sb3_0', 'sb3_1', 'sb3_2'                                 # its lane, the one it wants, another


class Road:
    """The parts of the environment the cooperative layer reads: states, who is ours, the time, own-lane
    neighbours, the lanes beside each car, and the distance to the end of a lane. Every car runs north along its
    lane, so its position along the lane is its y."""

    def __init__(self, states, entry=None, lane_end=None):
        self.states, self.time, self.directory, self.task = states, 0., 'episode-test', 'merge'
        self.agents = sorted(a for a in states if a.startswith('agent'))
        self.flow_contexts = {a: dict(entry=dict(target_lane=lane)) for a, lane in (entry or {}).items()}
        for a, s in states.items():
            if s['lane_id'] == RAMP:
                self.flow_contexts.setdefault(a, {})['corridors'] = dict(left=dict(lane_id=WANTED),
                                                                         right=dict(lane_id=None))
        self.lane_end = lane_end or {}
        self.near = {}

    def _context(self, agent):
        mine = self.near.get(agent, {})
        return dict(neighbors=dict(own=dict(front=mine.get('front'), rear=mine.get('rear'))))

    def merge_distance(self, state):
        return self.lane_end.get(state['id'])

    def move(self):
        for s in self.states.values():
            s['y'] += s['speed'] * DT
            s['lane_position'] = s['y']


def car(name, lane, y, speed):
    return dict(id=name, x=0., y=y, speed=speed, acceleration=0., length=4.8, angle=0., allowed_speed=26.8,
                lane_id=lane, lane_position=y)


def beside(states, **hive):
    """A road with one car on the ending lane and the others where the test puts them, and its driver. Each car's
    route ahead is its own lane, measured from where it is."""
    road = Road(states, lane_end={a: 400. for a in states})
    driver = D.RuleExpert(lambda: road, record=False, hive=hive or None)
    driver._distances = lambda env, vehicle: {env.states[vehicle]['lane_id']: -env.states[vehicle]['lane_position']}
    return road, driver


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


def follow(road, helper='agent_1'):
    """Each decision: the helper obeys its ghost term, and every car moves on."""
    def each(now):
        term = (now[helper][2].get('hivemind') or {}).get('ghost_term') or 0.
        road.states[helper]['acceleration'] = term
        road.states[helper]['speed'] += term * DT
        road.move()
    return each


def ghost_terms(seen, agent='agent_1'):
    return [extra['ghost'] for _, who, extra in seen if who == agent and 'ghost' in extra]


# --------------------------------------------------------------------------- a lane change the car must make

def test_a_lane_change_call_starts_after_one_second_of_refusals(scripted):
    script, seen = scripted
    road, driver = beside(dict(agent_0=car('agent_0', RAMP, 0., 14.), agent_1=car('agent_1', WANTED, -40., 18.),
                               agent_2=car('agent_2', OTHER, -40., 18.)))
    script['agent_0'] = dict(BLOCKED)
    run(driver, road, 9, follow(road))
    assert driver.managers['agent_0'].call is None                               # refused for 0.9 s: not yet
    run(driver, road, 16, follow(road))
    asker, helper, other = (driver.managers[a] for a in ('agent_0', 'agent_1', 'agent_2'))
    assert asker.call and asker.call['need']['mode'] == 'beside' and asker.call['need']['lane'] == WANTED
    assert asker.call['rear'] == 'agent_1' and helper.role == C.REAR
    assert asker.call['group'] == ['agent_1']                                    # the car in another lane is not asked
    assert other.role is None and other.events == []
    terms = ghost_terms(seen)
    assert terms and min(terms) == -1.0                                          # faster than the asker: it eases off

    script['agent_0'] = dict(maneuver=True)                                      # the change is under way
    run(driver, road, 3, follow(road))
    assert asker.call is not None and asker.call['need']['lane'] == WANTED       # the call holds while it changes
    script['agent_0'] = {}                                                      # and ends when it is in
    run(driver, road, 4, follow(road))
    assert asker.call is None and asker.outcomes[0]['outcome'] == 'done' and helper.role is None
    assert driver.hive_report()['tally']['done'] == 1


def test_a_helper_keeps_its_place_while_the_asker_moves_into_its_lane(scripted):
    """Code check 3: the helper used to be placed by headings and withdrew as the asker began to move over."""
    script, seen = scripted
    road, driver = beside(dict(agent_0=car('agent_0', RAMP, 0., 14.), agent_1=car('agent_1', WANTED, -40., 14.)))
    script['agent_0'] = dict(BLOCKED)
    run(driver, road, 20, follow(road))
    helper = driver.managers['agent_1']
    assert helper.role == C.REAR
    script['agent_0'] = dict(maneuver=True)                                      # the asker starts across,
    run(driver, road, 10, follow(road))
    road.states['agent_0']['lane_id'] = WANTED                                   # is counted in the helper's lane,
    run(driver, road, 20, follow(road))
    assert helper.role == C.REAR and 'withdraw' not in [e['event'] for e in helper.events]
    script['agent_0'] = {}                                                      # and finishes
    run(driver, road, 4, follow(road))
    assert driver.managers['agent_0'].outcomes[0]['outcome'] == 'done' and helper.role is None


def test_a_helper_that_ends_up_beside_or_past_the_asker_withdraws(scripted):
    """Code check 1: the asker slowed to a crawl, and the helper passed it and went on braking for the call. Now it
    stops slowing at its floor, and withdraws once the asker is no longer ahead of it."""
    script, seen = scripted
    road, driver = beside(dict(agent_0=car('agent_0', RAMP, 0., 12.), agent_1=car('agent_1', WANTED, -45., 12.)))
    script['agent_0'] = dict(BLOCKED)
    slowest, obey = [], follow(road)

    def each(now):
        if road.time >= 2.:                                                      # the asker brakes to a crawl
            road.states['agent_0']['speed'] = max(3., road.states['agent_0']['speed'] - .2)
        obey(now)
        slowest.append(road.states['agent_1']['speed'])
    run(driver, road, 30, each)
    helper = driver.managers['agent_1']
    assert helper.role == C.REAR
    run(driver, road, 120, each)
    assert min(slowest) >= 10. - .1 - 1e-6                    # 2 m/s under the 12 it agreed at (one step's overshoot)
    assert helper.role is None
    assert [e.get('reason') for e in helper.events if e['event'] == 'withdraw'] == ['no longer behind the asker']
    assert [e['event'] for e in helper.events].count('helping') == 1            # a late confirm does not bring it back
    assert driver.managers['agent_0'].outcomes[0]['outcome'] == 'helper_cannot'
    assert all('ghost' not in extra for t, agent, extra in seen[-20:] if agent == 'agent_1')


def test_a_car_whose_own_merge_is_still_being_graded_declines(scripted):
    """Code check 2: a car that helped in the 8 s after its own merge dropped its own speed match from 0.75 to
    0.47. So it declines until its merge is settled."""
    script, seen = scripted
    road, driver = beside(dict(agent_0=car('agent_0', RAMP, 0., 14.), agent_1=car('agent_1', WANTED, -40., 18.)))

    class Tracker:
        status = 'pending'
    road.merge_trackers = dict(agent_1=Tracker())
    script['agent_0'] = dict(BLOCKED)
    run(driver, road, 16, lambda now: road.move())
    asker = driver.managers['agent_0']
    assert asker.outcomes[0]['outcome'] == 'declined' and asker.outcomes[0]['offers'] == dict(agent_1=C.DECLINE)
    assert {e.get('reason') for e in driver.managers['agent_1'].events if e['event'] == 'offer'} == {'own merge'}
    assert ghost_terms(seen) == []
    Tracker.status = 'stable'                                                    # once it is settled, it helps
    road.states['agent_1']['speed'] = 14.
    run(driver, road, 40, follow(road))
    assert asker.call is not None and asker.call['rear'] == 'agent_1'


def test_a_car_that_will_pass_first_is_not_asked_to_fall_back(scripted):
    """The car in the wanted lane is only 15 m behind and 4 m/s faster: it will be past the asker before the gap is
    needed, so it offers to be the car ahead, nobody can be the car behind, and the call ends. The asker then
    changes lanes behind it by v12's own test, with no help needed."""
    script, seen = scripted
    road, driver = beside(dict(agent_0=car('agent_0', RAMP, 0., 14.), agent_1=car('agent_1', WANTED, -15., 18.)))
    script['agent_0'] = dict(BLOCKED)
    run(driver, road, 16, lambda now: road.move())
    asker = driver.managers['agent_0']
    assert asker.call is None and asker.outcomes[0]['outcome'] == 'declined'
    assert asker.outcomes[0]['offers'] == dict(agent_1=C.FRONT)
    assert ghost_terms(seen) == []
    assert not asker.can_ask(road.time)                                          # and it waits before asking again


def test_no_lane_is_known_no_call(scripted):
    script, seen = scripted
    road, driver = beside(dict(agent_0=car('agent_0', RAMP, 0., 14.), agent_1=car('agent_1', WANTED, -40., 14.)))
    road.flow_contexts['agent_0']['corridors']['left']['lane_id'] = None         # on a junction: no lane beside it
    script['agent_0'] = dict(BLOCKED)
    run(driver, road, 20, lambda now: road.move())
    assert driver.managers['agent_0'].call is None and driver.managers['agent_0'].events == []


# --------------------------------------------------------------------------- a yield line (switched off by default)

def yield_road():
    road = Road(dict(agent_0=car('agent_0', 'mlk_on_0', 0., 10.), agent_1=car('agent_1', 'sb1_0', -150., 20.),
                     main_2=car('main_2', 'sb1_0', -190., 20.)), entry=dict(agent_0='sb2_0'))
    road.near['agent_1'] = dict(rear=dict(id='main_2', bumper_gap_m=35.2, relative_speed_m_s=0.))
    return road, dict(agent_0=80., agent_1=150.)


def test_yield_line_calls_are_off_until_the_askers_approach_is_timed(scripted):
    """Code check 3, development row 22: the ramp car, driving as v12 does, never took the gap its helper opened,
    and merged 2.7 s later. So by default no call starts at a yield line."""
    script, seen = scripted
    road, to_point = yield_road()
    driver = D.RuleExpert(lambda: road, record=False)
    driver._distances = lambda env, vehicle: {'sb2_0': to_point[vehicle]} if vehicle in to_point else {}
    script['agent_0'] = dict(junction=dict(committed=False, waited_for=['agent_1'], stop_line=60.))
    records = run(driver, road, 30, lambda now: road.move())
    assert D.HIVE['stream_calls'] is False
    assert driver.managers['agent_0'].call is None and driver.channel.counts == {}
    assert ghost_terms(seen) == [] and all('hivemind' not in r for now in records for _, _, r in now.values())


def test_a_yield_line_call_from_ask_to_done_when_switched_on(scripted):
    script, seen = scripted
    road, to_point = yield_road()
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(stream_calls=True))
    driver._distances = lambda env, vehicle: {'sb2_0': to_point[vehicle]} if to_point.get(vehicle, 0.) > 0. else {}
    script['agent_0'] = dict(junction=dict(committed=False, waited_for=['agent_1'], stop_line=60.))
    obey = follow(road)

    def each(now):
        obey(now)
        for name in ('agent_0', 'agent_1'):
            to_point[name] -= road.states[name]['speed'] * DT
    records = run(driver, road, 30, each)
    asker, helper = driver.managers['agent_0'], driver.managers['agent_1']
    events = [(e['t'], e['event']) for e in asker.events]
    assert events[:3] == [(0., 'ask'), (.2, 'confirm'), (.4, 'acked')]         # about 0.4 s, as the plan says
    assert asker.call['rear'] == 'agent_1' and helper.role == C.REAR
    terms = ghost_terms(seen)
    assert terms and all(-1.0 <= term <= 2. for term in terms) and min(terms) < 0.     # it eases off, gently
    assert ghost_terms(seen, 'agent_0') == []                                    # the asker drives as v12 does
    last = records[-1]['agent_1'][2]['hivemind']
    assert last['role'] == C.REAR and last['call'] == 'agent_0#1' and last['ghost_gap'] is not None
    assert records[-1]['agent_0'][2]['hivemind'] == dict(role='asker', call='agent_0#1', state='confirmed',
                                                         ghost_gap=None, ghost_term=None)
    script['agent_0'] = {}                                                      # the asker is in: no junction left
    run(driver, road, 5, each)
    assert asker.call is None and asker.outcomes[0]['outcome'] == 'done' and helper.role is None
    report = driver.hive_report()
    assert report['tally']['calls'] == 1 and report['tally']['done'] == 1 and report['tally']['acked'] == 1
    call = report['calls'][0]
    assert call['outcome'] == 'done' and call['helper']['car'] == 'agent_1' and call['helper']['lost_s'] > 0.
    assert call['helper']['hardest_m_s2'] >= -1.0
    assert call['behind']['car'] == 'main_2' and call['behind']['driver'] == 'background'
    assert report['groups'] == dict(asks=1, same=1, missed_by_nearest=0)       # both rules named the same car
    assert report['channel']['counts']['delivered'] > 0 and report['driver'] == D.DRIVER
    assert [e['event'] for e in report['events']][:2] == ['ask', 'offer']


def test_a_helper_that_passes_the_point_withdraws(scripted):
    script, seen = scripted
    road, to_point = yield_road()
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(stream_calls=True))
    driver._distances = lambda env, vehicle: {'sb2_0': to_point[vehicle]} if to_point.get(vehicle, 0.) > 0. else {}
    script['agent_0'] = dict(junction=dict(committed=False, waited_for=['agent_1'], stop_line=60.))
    driver._new_episode(road)                                                    # a new episode clears every call
    driver.managers['agent_1'] = helper = C.CallManager('agent_1')
    helper.helping = dict(call='agent_0#1', asker='agent_0', role=C.REAR, since_t=0., heard_t=0., urgency_s=9.,
                          need=dict(mode='stream', lane='sb2_0', to_point_m=80., speed=2., length=4.8))
    to_point['agent_1'] = 0.                                                     # it has reached the point
    driver.decide(road, 'agent_1', 2.)
    assert helper.role is None and [e['event'] for e in helper.events] == ['withdraw']
    assert 'ghost' not in seen[-1][2]


# --------------------------------------------------------------------------- calls off

def test_with_calls_off_nothing_is_added(scripted):
    script, seen = scripted
    road, driver = beside(dict(agent_0=car('agent_0', RAMP, 0., 14.), agent_1=car('agent_1', WANTED, -40., 18.)),
                          calls=False)
    script['agent_0'] = dict(BLOCKED)
    records = run(driver, road, 30, lambda now: road.move())
    assert driver.managers == {} and driver.channel.counts == {}
    assert all(extra == {} for _, _, extra in seen)
    assert all('hivemind' not in record for now in records for _, _, record in now.values())
