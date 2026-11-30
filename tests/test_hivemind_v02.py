"""Hive-mind MAPPO plan v01, Phase 2: the pieces of drivers v02 to v04 (traffic/hivemind_ghost.py,
traffic/hivemind_driver.py).

No SUMO. They are v01 with switches:
- `ahead_s`: a car asks before it reaches the lane it will have to leave;
- `beside_match` off: the helper beside a lane change only holds the gap; `slot`: the asker keeps room ahead;
- `promise`: at a yield line the helper holds a gap for the asker's planned arrival, and the asker approaches
  without crawling. v12's own gap test, on the real stream, is the only thing that commits it (v03). v02 committed
  on the promise, and step p2-01 recorded a collision;
- `rear_holds` (v04): the car a committed merge names as the car behind its gap holds its speed and follows the
  merging car until that car is out of the junction. Step p2-02 recorded a collision without it.
The yield-line tests replace v12's own gap choice with a small stand-in, so what is tested is what the cooperative
layer hands it and does with its answer."""
import pytest

from experiments import hivemind_pool as HP
from traffic import hivemind_call as C
from traffic import hivemind_driver as D
from traffic import hivemind_ghost as G
from traffic import v16_rule_expert_v12 as v12

DT = .1
QUIET = dict(junction=None, mandatory=None, lane=0, maneuver=False, safety=None, curve=None)
JUNCTION_LANE, SHARED = 20., 'sb2_0'
CONTROLLED = (2., 4.5, 1.5, 2.5)        # a controlled car's SUMO type: accel, decel, tau, minimum gap


# --------------------------------------------------------------------------- the pure pieces

def test_a_timed_ghost_is_a_car_that_reaches_the_point_when_the_asker_plans_to():
    need = dict(to_point_m=60., speed=4.5, length=4.8, arrive_s=6., entry_speed=12.)
    shadow = G.ghost(150., need)
    assert shadow == dict(gap_m=pytest.approx(150. - 72. - 4.8), speed=12.)       # 12 m/s for 6 s: 72 m out
    assert G.ghost(150., dict(need, arrive_s=-1.))['gap_m'] == pytest.approx(145.2)   # it has arrived: at the point
    assert G.ghost(150., dict(need, arrive_s=None)) == dict(gap_m=pytest.approx(85.2), speed=4.5)   # v01's ghost
    assert G.ghost(None, need) is None and G.ghost(500., need) is None           # no lane there; too far to bind


def test_the_guard_gap_is_where_the_environments_following_limit_allows_the_speed():
    for speed, leader in ((18., 12.), (12., 12.), (10., 15.)):
        gap = G.guard_gap(speed, leader)
        assert leader + .5 * (gap - 2.5 - 1.5 * speed) >= speed - 1e-9          # the environment's bound holds there
    assert G.guard_gap(18., 12.) == pytest.approx(2.5 + 27. + 12.) and G.guard_gap(10., 15.) == pytest.approx(17.5)


def test_the_braking_a_promise_needs():
    # 200 m out at 20 m/s, the asker arrives in 6 s at 12 m/s: it would be 80 m out, and needs 48.5 + 4.8
    assert G.promise_brake(200., 20., 6., 12., 4.8) == 0.
    need = G.promise_brake(160., 20., 6., 12., 4.8)                              # 40 m out at 20 m/s: not enough
    assert 0. < need < 1.
    v = 20. - need * 6.
    assert 160. - (20. * 6. - need * 18.) - 4.8 == pytest.approx(G.guard_gap(v, 12.), abs=1e-6)   # exactly enough
    assert G.promise_brake(140., 20., 6., 12., 4.8) > need                       # nearer: harder
    assert G.promise_brake(60., 20., 2., 12., 4.8) is None                       # no braking up to 3 m/s^2 does it
    assert G.promise_brake(30., 20., 0., 12., 4.8) is None and G.promise_brake(60., 20., 0., 12., 4.8) == 0.
    assert G.promise_brake(None, 20., 6., 12., 4.8) is None
    assert G.SETTINGS['promise_trust_m_s2'] == 1.5 > G.SETTINGS['help_brake_m_s2']


def test_a_helper_that_only_holds_the_gap_does_not_slow_for_an_asker_far_ahead():
    far, near = dict(gap_m=120., speed=10.), dict(gap_m=30., speed=10.)
    assert G.beside_term(18., far) == pytest.approx(-1.0)                        # v01: it matches the asker's speed
    assert G.beside_term(18., far, match=False) > 0.                             # v02: the gap is wide enough already
    assert G.beside_term(18., near, match=False) == pytest.approx(-1.0)          # too close: it eases off, at the cap
    assert G.beside_term(18., near, match=False, human_behind=True) == pytest.approx(-.5)
    assert G.beside_term(18., None, match=False) is None


def test_a_need_with_a_timed_arrival_gets_nearer_in_time_as_well():
    need = dict(mode='stream', to_point_m=80., speed=5., eta_s=6., arrive_s=6., entry_speed=12.)
    moved = D.advanced(need, .2)
    assert (moved['to_point_m'], moved['arrive_s'], moved['eta_s']) == pytest.approx((79., 5.8, 5.8))
    assert 'arrive_s' not in D.advanced(dict(mode='stream', to_point_m=80., speed=5., eta_s=6.), .2)


def test_an_asker_keeps_room_behind_the_car_ahead_of_its_gap():
    assert G.slot_term(16.9, 17., 80.) > 0.                                      # plenty of room: nothing to hold
    need = G.required_gap(16.9, 17.) + G.SETTINGS['beside_margin_m']
    assert G.slot_term(16.9, 17., need) == pytest.approx(0.)                     # exactly the room the check needs
    assert -1.0 < G.slot_term(16.9, 17., need - 4.) < 0.                         # a little short: it eases off
    assert G.slot_term(16.9, 17., 5.) == pytest.approx(-1.0)                     # never harder than a helper brakes
    assert G.slot_term(18., 14., 40.) < G.slot_term(14., 14., 40.)               # closing on it needs more room


def test_v04_is_registered_as_its_own_driver_ids_and_v02_and_v03_are_gone():
    v04 = dict(stream_calls=True, promise=True, ahead_s=6., rear_holds=True)
    assert HP.DRIVERS[HP.V04] == v04 and HP.DRIVERS[HP.V04 + '-lane'] == dict(v04, stream_calls=False)
    assert not any('v02' in name or 'v03' in name for name in HP.DRIVERS)        # each recorded a collision
    assert HP.DRIVERS[HP.DRIVER] == {}                                           # v01 is what it was
    assert D.HIVE['ahead_s'] is None and D.HIVE['beside_match'] is True and D.HIVE['promise'] is False
    assert D.HIVE['slot'] is False and D.HIVE['promise_hold'] == 'plan' and D.HIVE['rear_holds'] is False
    driver = HP._driver(HP.V04 + '-lane')
    assert driver.name == 'rule:hivemind-v04-lane' and driver.hive['ahead_s'] == 6. and driver.hive['rear_holds']
    assert driver.hive_report()['driver'] == 'rule:hivemind-v04-lane'
    assert HP._driver(HP.DRIVER).hive_report()['driver'] == 'rule:hivemind-v01'


def test_a_yield_line_helper_slows_until_the_askers_own_test_would_pass_then_holds():
    """Plumbing check 9, hivemind-p1 row 12: a helper that opened its gap just in time let the asker reach its stop
    line before v12's test passed. The gap that test needs is the helper's own SUMO following gap at its present
    speed, so the helper slows until it would be that far behind when the asker crosses."""
    assert G.accept_gap(23., 13., CONTROLLED, 2.) == pytest.approx(2.5 + 34.5 + 23. * 10. / 6.)    # 75.3 m
    assert G.accept_gap(15., 13., CONTROLLED, 2.) == pytest.approx(2.5 + 22.5 + 15. * 2. / 6.)     # 30.0 m
    assert G.accept_gap(10., 13., CONTROLLED, 2.) == pytest.approx(12.5)                           # slower: less
    assert G.accept_gap(15., 13., CONTROLLED, 3.) < G.accept_gap(15., 13., CONTROLLED, 2.)         # a looser test
    need = dict(arrive_s=6., entry_speed=13., length=4.8)
    assert G.yield_term(300., 23., need, CONTROLLED, 2.) == 0.                    # far enough back: it holds its speed
    assert G.yield_term(220., 23., need, CONTROLLED, 2.) == -1.0                  # 77 m behind at 23 m/s: not enough
    assert G.yield_term(220., 23., need, CONTROLLED, 2., human_behind=True) == -.5
    assert G.yield_term(200., 23., need, CONTROLLED, 2., firm=True) == -3.0       # the asker has committed: firmly
    assert G.yield_term(160., 15., need, CONTROLLED, 2.) == 0.                    # the same car once it has slowed
    short = G.yield_term(128., 15., need, CONTROLLED, 2.)                         # a metre short: gently
    assert -1.0 < short < 0.
    assert all(G.yield_term(d, 20., need, CONTROLLED, 2.) <= 0. for d in (50., 150., 400.))   # it never speeds up


def test_a_firm_helper_may_brake_harder_than_the_calls_cap():
    close = dict(gap_m=4., speed=10.)
    assert G.ghost_term(18., close) == pytest.approx(-1.0) and G.ghost_term(18., close, human_behind=True) == -.5
    assert G.ghost_term(18., close, firm=True) == pytest.approx(-G.SETTINGS['promise_firm_m_s2']) == -3.0
    assert G.ghost_term(18., dict(gap_m=200., speed=18.), firm=True) > 0.


# --------------------------------------------------------------------------- stand-ins

def car(name, lane, y, speed):
    return dict(id=name, x=0., y=y, speed=speed, acceleration=0., length=4.8, angle=0., allowed_speed=26.8,
                lane_id=lane, lane_position=max(y, 0.), route=['ramp', 'sb2', 'sb3'])


class Graph:
    """A ramp that joins an ending lane (sb2_0) beside a lane that goes on (sb2_1)."""
    lanes = {'ramp_0': dict(edge='ramp', internal=False), ':j_0': dict(edge=':j', internal=True),
             'sb2_0': dict(edge='sb2', internal=False), 'sb2_1': dict(edge='sb2', internal=False),
             'sb3_0': dict(edge='sb3', internal=False)}

    def adjacent(self, lane, delta):
        return {('sb2_0', 1): 'sb2_1', ('sb2_1', -1): 'sb2_0'}.get((lane, delta)), True

    def distances(self, lane, position, route):
        return {'sb2_1': -position, 'sb3_0': 300. - position} if lane == 'sb2_1' else {lane: -position}


class Road:
    def __init__(self, states, entry=None):
        self.states, self.time, self.directory, self.task = states, 0., 'episode-test', 'merge'
        self.agents = sorted(a for a in states if a.startswith('agent'))
        self.flow_contexts = {a: dict(entry=dict(target_lane=lane)) for a, lane in (entry or {}).items()}
        self.graph, self.near = Graph(), {}

    def _context(self, agent):
        mine = self.near.get(agent, {})
        return dict(neighbors=dict(own=dict(front=mine.get('front'), rear=mine.get('rear'))))

    def merge_distance(self, state):
        return 400.

    def move(self):
        for s in self.states.values():
            s['y'] += s['speed'] * DT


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


def obey(road, helper='agent_1'):
    def each(now):
        term = (now[helper][2].get('hivemind') or {}).get('ghost_term') or 0.
        road.states[helper]['acceleration'] = term
        road.states[helper]['speed'] += term * DT
        road.move()
    return each


# --------------------------------------------------------------------------- asking before the lane starts

@pytest.fixture
def scripted(monkeypatch):
    script, seen = {}, []

    def decide(self, env, agent, ceiling):
        seen.append((round(env.time, 1), agent, dict(D._NOW.get('extra') or {})))
        return 0., 0, dict(QUIET, t=env.time, agent=agent, **script.get(agent, {}))
    monkeypatch.setattr(v12.RuleExpert, 'decide', decide)
    return script, seen


def ramp_road(helper_y, **hive):
    """agent_0 on the ramp, 45 m before the lane it will have to leave; agent_1 in the lane it will want."""
    road = Road(dict(agent_0=car('agent_0', 'ramp_0', -45., 10.), agent_1=car('agent_1', 'sb2_1', helper_y, 18.)))
    driver = D.RuleExpert(lambda: road, record=False, hive=hive)

    def distances(env, vehicle):
        s = env.states[vehicle]
        if vehicle == 'agent_0':                             # its route: the ramp, the junction, the ending lane
            return {'ramp_0': -10., ':j_0': -s['y'] - 15., 'sb2_0': -s['y']} if s['y'] < 0. else {'sb2_0': -s['y']}
        return {'sb2_1': -s['y'], 'sb3_0': 300. - s['y']}
    driver._distances = distances
    return road, driver


def test_a_car_asks_before_it_reaches_the_lane_it_must_leave(scripted):
    script, seen = scripted
    road, driver = ramp_road(-120., ahead_s=6., beside_match=False, refused_s=0.)
    need = driver._ahead_need(road, 'agent_0', road.states['agent_0'], C.CallManager('agent_0'))
    assert (need['mode'], need['lane'], need['side'], need['pos'], need['ahead']) == ('beside', 'sb2_1', 1, -45., True)
    assert need['to_point_m'] == 80. and need['eta_s'] == 8.                      # 8 s of its own travel ahead
    assert driver._to_point(road, 'agent_1', need) == pytest.approx(80. + 120. - 45.)   # 75 m behind it, along the road
    run(driver, road, 12, obey(road))
    asker, helper = driver.managers['agent_0'], driver.managers['agent_1']
    assert [e['event'] for e in asker.events][:3] == ['ask', 'confirm', 'acked'] and asker.events[0]['t'] == 0.
    assert asker.call['need']['pos'] < 0. and helper.role == C.REAR               # still on the ramp, and helped
    terms = [extra['ghost'] for _, who, extra in seen if who == 'agent_1' and 'ghost' in extra]
    assert terms and all(term >= -1.0 for term in terms)


def test_too_far_from_the_lane_or_with_the_switch_off_it_does_not_ask_yet(scripted):
    script, seen = scripted
    road, driver = ramp_road(-120., ahead_s=3., beside_match=False)               # 4.5 s away at 10 m/s
    run(driver, road, 5, obey(road))
    assert driver.managers['agent_0'].call is None and driver.managers['agent_0'].events == []
    run(driver, road, 12, obey(road))                                             # by now it is within 3 s
    assert driver.managers['agent_0'].call is not None
    road, driver = ramp_road(-120.)                                               # v01: only once refused
    run(driver, road, 20, obey(road))
    assert driver.managers['agent_0'].events == []
    road, driver = ramp_road(-120., ahead_s=6.)
    road.states['agent_0']['route'] = ['ramp', 'sb2']                             # its own lane leads all the way
    road.graph.lanes = dict(Graph.lanes, sb2_0=dict(edge='sb2', internal=False))
    assert driver._ahead_need(road, 'agent_0', road.states['agent_0'], C.CallManager('agent_0')) is None


def test_the_call_carries_over_when_the_car_reaches_the_lane(scripted):
    script, seen = scripted
    road, driver = ramp_road(-120., ahead_s=6., beside_match=False, refused_s=0.)
    road.states['agent_0']['speed'] = road.states['agent_1']['speed'] = 15.
    run(driver, road, 28, obey(road))                                             # still 3 m short of the lane
    asker = driver.managers['agent_0']
    call = asker.call['id']
    assert asker.call['need']['pos'] < 0.
    road.states['agent_0']['lane_id'] = 'sb2_0'
    road.flow_contexts['agent_0'] = dict(corridors=dict(left=dict(lane_id='sb2_1'), right=dict(lane_id=None)))
    run(driver, road, 4, obey(road))                                              # on it, before v12 says "must change"
    assert asker.call['id'] == call and asker.call['need']['pos'] >= 0.
    script['agent_0'] = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))
    for a in road.states.values():
        a['lane_position'] = max(a['y'], 0.)
    run(driver, road, 5, obey(road))
    assert asker.call['id'] == call and asker.call['need']['lane'] == 'sb2_1' and len(asker.outcomes) == 0


# --------------------------------------------------------------------------- a yield line with a promise

@pytest.fixture
def junction(monkeypatch):
    """v12's own decision replaced by one that calls the driver's `_junction` for the ramp car, and v12's gap choice
    replaced by a stand-in: the car waits for every stream car that passes within 3 s of when it would arrive, and
    arrives 1 s after the last of them. Once it has committed it stays committed."""
    to_shared, handed, seen = dict(agent_0=80., agent_1=190., main_2=260.), [], []

    def gap_choice(self, env, agent, state, entry, rears, in_maneuver):
        handed.append(sorted(r[3] for r in rears))
        stop = entry['distance_to_start_m']
        go = stop / max(state['speed'], 1.)
        stream = sorted((max(0., r[2] - JUNCTION_LANE) / max(r[1], 1.), r[3]) for r in rears if r[4] == SHARED)
        waited = [vid for when, vid in stream if when < go + 3.]
        if (self._commit.get(agent) or {}).get('committed'):
            waited = []                                          # a commit that has started holds, as v12's does
        arrive = max([go] + [when + 1. for when, vid in stream if vid in waited])
        plan = dict(committed=not waited, waited_for=waited, arrive_s=round(arrive, 2), entry_m_s=state['speed'],
                    rear=None, hold_m_s=.5 if waited else None, stop_line=stop)
        self._commit[agent] = plan
        return plan

    def decide(self, env, agent, ceiling):
        seen.append((round(env.time, 1), agent, dict(D._NOW.get('extra') or {})))
        plan = None
        if agent == 'agent_0' and to_shared['agent_0'] > JUNCTION_LANE:
            entry = dict(target_lane=SHARED, distance_to_start_m=to_shared['agent_0'] - JUNCTION_LANE)
            rears = [(0., env.states[v]['speed'], to_shared[v], v, SHARED) for v in ('agent_1', 'main_2')
                     if to_shared[v] > to_shared['agent_0']]
            plan = self._junction(env, agent, env.states[agent], entry, rears, False)
        return 0., 0, dict(QUIET, t=env.time, agent=agent, junction=plan)
    monkeypatch.setattr(v12.RuleExpert, '_junction', gap_choice)
    monkeypatch.setattr(v12.RuleExpert, 'decide', decide)
    return to_shared, handed, seen


def yield_road(to_shared, **hive):
    road = Road(dict(agent_0=car('agent_0', 'mlk_on_0', 0., 10.), agent_1=car('agent_1', 'sb1_0', -110., 20.),
                     main_2=car('main_2', 'sb1_0', -180., 20.)), entry=dict(agent_0=SHARED))
    road.near['agent_1'] = dict(rear=dict(id='main_2', bumper_gap_m=65.2, relative_speed_m_s=0.))
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(dict(stream_calls=True, promise=True), **hive))
    driver._distances = lambda env, vehicle: {SHARED: to_shared[vehicle]} if to_shared.get(vehicle, 0.) > 0. else {}
    driver._idm = lambda env, vehicle: CONTROLLED                 # the car's own SUMO following numbers

    def each(now):
        term = (now['agent_1'][2].get('hivemind') or {}).get('ghost_term') or 0.
        road.states['agent_1']['speed'] += term * DT
        road.move()
        for name in to_shared:
            to_shared[name] -= road.states[name]['speed'] * DT
    return road, driver, each


def test_v12s_own_test_commits_the_asker_and_the_promise_only_spares_it_the_crawl(junction):
    to_shared, handed, seen = junction
    road, driver, each = yield_road(to_shared)
    first = run(driver, road, 1, each)[0]['agent_0'][2]['junction']
    assert first['waited_for'] == ['agent_1'] and not first['committed'] and first['hold_m_s'] == .5   # v12's plan
    assert handed[:2] == [['agent_1', 'main_2'], []]              # the real stream, then the plan if agent_1 held back
    asker, helper = driver.managers['agent_0'], driver.managers['agent_1']
    need = asker.call['need']
    assert (need['helper'], need['arrive_s'], need['entry_speed'], need['offset_m']) == ('agent_1', 6., 10., 20.)
    assert asker.call['group'] == ['agent_1']                                     # only the car the plan is built on
    records = run(driver, road, 6, each)
    assert [e['event'] for e in asker.events][:3] == ['ask', 'confirm', 'acked']
    plan = records[-1]['agent_0'][2]['junction']
    assert plan['promised'] == 'agent_1' and not plan['committed'] and plan['waited_for'] == ['agent_1']
    assert plan['hold_m_s'] == pytest.approx(26.5) and plan['rear'] is None       # no crawl; still v12's to commit
    assert 0. <= plan['promise_brake'] <= G.SETTINGS['promise_trust_m_s2']
    assert asker.call['need']['arrive_s'] == plan['coop_arrive_s'] and helper.role == C.REAR
    assert driver._commit['agent_0']['hold_m_s'] == .5                            # v12's own state is v12's own plan
    gentle = [extra['ghost'] for _, who, extra in seen if who == 'agent_1' and 'ghost' in extra]
    assert gentle and all(-1.0 <= term for term in gentle)
    road.states['agent_1']['speed'] = 9.                          # the helper has fallen far enough back:
    records = run(driver, road, 3, each)                          # v12's own test passes, and the car goes
    plan = records[-1]['agent_0'][2]['junction']
    assert plan['committed'] and 'promised' not in plan and asker.call is not None
    assert asker.call['need']['arrive_s'] == plan['arrive_s']                     # the helper is told the real plan
    to_shared['agent_1'] = to_shared['agent_0'] + 12.             # too close after all: now it holds the gap firmly
    del seen[:]
    run(driver, road, 2, each)
    firm = [extra['ghost'] for _, who, extra in seen if who == 'agent_1' and 'ghost' in extra]
    assert firm and -3.0 <= min(firm) < -1.0 and helper.role == C.REAR            # harder than the call's cap,
    assert 'withdraw' not in [e['event'] for e in helper.events]                  # and it does not withdraw
    to_shared['agent_1'] = to_shared['agent_0'] + 120.
    run(driver, road, 80, each)                                                   # the asker crosses its stop line
    assert asker.outcomes and asker.outcomes[0]['outcome'] == 'done' and helper.role is None


def test_when_the_helper_can_no_longer_hold_the_gap_the_asker_waits_as_v12_does(junction):
    """Step p2-01, hivemind-p1 row 6: v02's asker had committed on the promise, could not stop, and was hit. v03's
    asker has not committed to anything: it is simply back to v12's plan, crawl and all."""
    to_shared, handed, seen = junction
    road, driver, each = yield_road(to_shared)
    run(driver, road, 8, each)
    asker, helper = driver.managers['agent_0'], driver.managers['agent_1']
    assert asker.call['state'] == 'confirmed' and helper.role == C.REAR
    to_shared['agent_1'] = to_shared['agent_0'] + 6.                              # the helper is suddenly almost level
    plan = run(driver, road, 1, each)[0]['agent_0'][2]['junction']
    assert 'promised' not in plan and plan['waited_for'] == ['agent_1'] and not plan['committed']
    assert plan['hold_m_s'] == .5                                                 # v12's own waiting speed again
    run(driver, road, 3, each)
    assert asker.call is None and helper.role is None
    assert asker.outcomes[0]['outcome'] in ('cancelled', 'helper_cannot')
    assert [e.get('reason') for e in helper.events if e['event'] == 'withdraw'] in ([], ['cannot hold the gap'])


def test_the_asker_can_approach_on_the_environments_own_target_instead(junction):
    to_shared, handed, seen = junction
    to_shared['main_2'] = 150.                                    # a background car passes first, then agent_1
    road, driver, each = yield_road(to_shared)
    record = run(driver, road, 8, each)[-1]['agent_0'][2]['junction']
    assert record['promised'] == 'agent_1' and record['waited_for'] == ['main_2', 'agent_1']
    assert record['hold_m_s'] == .5                               # the plan's own wait for the background car
    to_shared.update(agent_0=80., agent_1=190., main_2=150.)
    road, driver, each = yield_road(to_shared, promise_hold='target')
    record = run(driver, road, 8, each)[-1]['agent_0'][2]['junction']
    assert record['promised'] == 'agent_1' and record['hold_m_s'] == pytest.approx(26.5)


def test_only_the_first_car_at_the_line_asks(junction):
    """Plumbing check 10, hivemind-p1 row 12: the asker was behind a human driver on the ramp. Its helper slowed
    for nothing, and then braked hard for that human driver."""
    to_shared, handed, seen = junction
    road, driver, each = yield_road(to_shared)
    road.near['agent_0'] = dict(front=dict(id='ramp_1', bumper_gap_m=25., relative_speed_m_s=-2.))   # 60 m to the line
    run(driver, road, 6, each)
    assert driver.managers['agent_0'].call is None and driver.managers['agent_0'].events == []
    road.near['agent_0'] = dict(front=dict(id='main_9', bumper_gap_m=90., relative_speed_m_s=5.))    # past the line
    run(driver, road, 3, each)
    assert driver.managers['agent_0'].call is not None
    road.near['agent_0'] = dict(front=dict(id='ramp_1', bumper_gap_m=10., relative_speed_m_s=0.))    # one cuts in
    run(driver, road, 2, each)
    assert driver.managers['agent_0'].call is None
    assert driver.managers['agent_0'].outcomes[0]['outcome'] == 'cancelled'


def test_a_background_car_is_never_asked_and_v01s_switches_leave_the_gap_choice_alone(junction):
    to_shared, handed, seen = junction
    to_shared.update(agent_1=400., main_2=150.)                                   # only a background car is in the way
    road, driver, each = yield_road(to_shared)
    record = run(driver, road, 3, each)[-1]['agent_0'][2]
    assert record['junction']['waited_for'] == ['main_2'] and driver.managers['agent_0'].call is None
    assert 'agent_0' not in driver._candidate
    to_shared.update(agent_0=80., agent_1=190., main_2=260.)
    road, driver, each = yield_road(to_shared, promise=False)                     # v01 with yield-line calls on
    del handed[:]
    run(driver, road, 4, each)
    assert all(h == ['agent_1', 'main_2'] for h in handed)                        # v12's gap choice sees the whole stream
    assert driver.managers['agent_0'].call['need'].get('arrive_s') is None


# --------------------------------------------------------------------------- fixes from plumbing check 6

def test_a_helper_holding_a_timed_gap_does_not_also_follow_v12s_projection_of_the_asker(monkeypatch):
    """Development row 22: v12's constant-speed projection of the asker asked the helper for 4.5 m/s^2 while the
    asker was running up and the helper's own ghost said the gap was fine."""
    ahead = [(5.4, 10.5, 0., 'agent_0', SHARED, 40.), (60., 20., 0., 'main_11', SHARED, 10.)]
    monkeypatch.setattr(v12.RuleExpert, 'projections', lambda self, env, agent: (list(ahead), ['rear']))
    road = Road(dict(agent_0=car('agent_0', 'mlk_on_0', 0., 10.), agent_1=car('agent_1', 'sb1_0', -110., 20.)))
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(stream_calls=True, promise=True))
    driver._new_episode(road)
    assert driver.projections(road, 'agent_1') == (ahead, ['rear'])              # not helping: v12's own
    driver.managers['agent_1'] = helper = C.CallManager('agent_1')
    timed = dict(mode='stream', lane=SHARED, to_point_m=60., speed=10., length=4.8, arrive_s=3., entry_speed=15.)
    helper.helping = dict(call='agent_0#1', asker='agent_0', role=C.REAR, since_t=0., heard_t=0., urgency_s=9.,
                          need=timed)
    leaders, rears = driver.projections(road, 'agent_1')
    assert [l[3] for l in leaders] == ['main_11'] and rears == ['rear']          # the asker is its ghost's business
    helper.helping['need'] = dict(timed, arrive_s=None)                          # v01's call: nothing is left out
    assert [l[3] for l in driver.projections(road, 'agent_1')[0]] == ['agent_0', 'main_11']
    helper.helping = dict(helper.helping, need=timed, asker='agent_9')
    assert [l[3] for l in driver.projections(road, 'agent_1')[0]] == ['agent_0', 'main_11']


def test_the_early_ask_is_made_on_a_ramp_the_lane_map_counts_as_a_junction(scripted):
    """Development row 28: the I-110 ramp has a junction decision (committed, nothing to wait for) until the car is
    on the junction lane, so the first version asked only 0.1 s before the lane began."""
    script, seen = scripted
    road, driver = ramp_road(-120., ahead_s=6., beside_match=False, refused_s=0., stream_calls=True, promise=True)
    script['agent_0'] = dict(junction=dict(committed=True, waited_for=[], arrive_s=4., entry_m_s=12., rear=None))
    run(driver, road, 8, obey(road))
    asker = driver.managers['agent_0']
    assert asker.events and asker.events[0]['event'] == 'ask' and asker.events[0]['t'] == 0.
    assert asker.call['need']['mode'] == 'beside' and asker.call['state'] == 'confirmed'


def test_an_asker_with_a_helper_holds_room_ahead_only_until_it_starts_across(scripted):
    script, seen = scripted
    road, driver = ramp_road(-60., slot=True, refused_s=0.)
    road.states['agent_0'].update(lane_id='sb2_0', y=10., lane_position=10.)
    road.flow_contexts['agent_0'] = dict(corridors=dict(
        left=dict(lane_id='sb2_1', front=dict(id='main_10', bumper_gap_m=12., relative_speed_m_s=4.)),
        right=dict(lane_id=None)))
    script['agent_0'] = dict(mandatory=1, safety=dict(delta=1, safe=False, mask=False))
    records = run(driver, road, 2, obey(road))
    assert not any('slot' in extra for _, who, extra in seen if who == 'agent_0')    # asked, not yet acknowledged
    records = run(driver, road, 6, obey(road))
    slots = [extra['slot'] for _, who, extra in seen if who == 'agent_0' and 'slot' in extra]
    assert slots and all(-1.0 <= s < 0. for s in slots)                          # 12 m behind a faster car: too close
    assert records[-1]['agent_0'][2]['hivemind']['slot_term'] == pytest.approx(slots[-1], abs=1e-4)
    count = len(slots)
    road.maneuvers = dict(agent_0=dict())                                        # the change is under way
    script['agent_0'] = dict(maneuver=True)
    run(driver, road, 3, obey(road))
    assert len([1 for _, who, extra in seen if who == 'agent_0' and 'slot' in extra]) == count
    assert not any('slot' in extra for _, who, extra in seen if who == 'agent_1')    # the helper has its ghost only


# --------------------------------------------------------------------------- the car behind a committed merge (v04)

class Lanes:
    lanes = {'mlk_on_0': dict(internal=False), ':n1_0_0': dict(internal=True), SHARED: dict(internal=False),
             'sb1_0': dict(internal=False)}


def behind_road(**hive):
    """agent_0 on the ramp, committed to a gap with agent_1 behind it; agent_1 on the mainline at 15 m/s."""
    road = Road(dict(agent_0=car('agent_0', 'mlk_on_0', 0., 5.), agent_1=car('agent_1', 'sb1_0', -60., 15.)),
                entry=dict(agent_0=SHARED))
    road.graph = Lanes()
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(dict(rear_holds=True), **hive))
    to_shared = dict(agent_0=50., agent_1=110.)
    driver._distances = lambda env, vehicle: {SHARED: to_shared[vehicle]}
    driver._new_episode(road)
    driver._commit['agent_0'] = dict(committed=True, rear='agent_1', waited_for=[])
    return road, driver, to_shared


def test_the_car_behind_a_committed_merge_holds_its_speed_and_follows_the_merging_car():
    """Step p2-02, hivemind-p1 row 26: the helper was released when the ramp car crossed its stop line, sped up from
    the speed the ramp car's test had judged it at, and met the ramp car in the junction 5.5 s later."""
    road, driver, to_shared = behind_road()
    state = road.states['agent_1']
    first = driver._rear_hold(road, 'agent_1', state)
    assert driver._behind['agent_1']['cap'] == 15. and first <= 0.              # at its speed: it does not speed up
    state['speed'] = 17.
    assert driver._rear_hold(road, 'agent_1', state) < 0.                       # faster than it was judged at: back
    state['speed'] = 12.
    assert driver._rear_hold(road, 'agent_1', state) <= 0.                      # and a new, lower speed is the cap
    assert driver._behind['agent_1']['cap'] == 12.
    driver._commit.pop('agent_0')                                # the ramp car has crossed its stop line: v12 forgets
    road.states['agent_0']['lane_id'] = ':n1_0_0'                # the commit, and the car behind does not
    to_shared.update(agent_0=30., agent_1=42.)                   # 7.2 m behind a 5 m/s car, at 12 m/s
    close = driver._rear_hold(road, 'agent_1', state)
    assert close == pytest.approx(-G.SETTINGS['promise_firm_m_s2'])              # it follows it, firmly
    to_shared.update(agent_0=30., agent_1=20.)                   # it is the nearer one now: its own speed only
    assert driver._rear_hold(road, 'agent_1', state) == pytest.approx(0.)
    assert driver._rear_hold(road, 'agent_0', road.states['agent_0']) is None    # the merging car itself: nothing


def test_the_car_behind_is_let_go_when_the_merging_car_is_out_of_the_junction():
    road, driver, to_shared = behind_road()
    state = road.states['agent_1']
    driver._rear_hold(road, 'agent_1', state)
    road.states['agent_0']['lane_id'] = ':n1_0_0'
    assert driver._rear_hold(road, 'agent_1', state) is not None and driver._behind['agent_1']['inside']
    road.states['agent_0']['lane_id'] = SHARED                   # on the lane they share: ordinary following again
    driver._commit.pop('agent_0')
    assert driver._rear_hold(road, 'agent_1', state) is None and 'agent_1' not in driver._behind
    road, driver, to_shared = behind_road()                      # or when it has reached that lane first
    driver._rear_hold(road, 'agent_1', road.states['agent_1'])
    to_shared['agent_1'] = 0.
    assert driver._rear_hold(road, 'agent_1', road.states['agent_1']) is None
    road, driver, to_shared = behind_road()                      # or after 30 s, whatever has happened
    driver._rear_hold(road, 'agent_1', road.states['agent_1'])
    driver._commit.pop('agent_0')
    road.time = 31.
    assert driver._rear_hold(road, 'agent_1', road.states['agent_1']) is None
    road, driver, to_shared = behind_road()                      # a car no commit names is never held
    driver._commit['agent_0']['rear'] = 'main_2'
    assert driver._rear_hold(road, 'agent_1', road.states['agent_1']) is None
    driver._commit['agent_0'].update(rear='agent_1', committed=False)            # nor for a car that is still waiting
    assert driver._rear_hold(road, 'agent_1', road.states['agent_1']) is None


def test_the_hold_reaches_level_1_as_one_more_term(scripted):
    script, seen = scripted
    road, driver, to_shared = behind_road()
    driver._new_episode(road)
    driver._commit['agent_0'] = dict(committed=True, rear='agent_1', waited_for=[])
    for a in ('agent_0', 'agent_1'):
        driver.decide(road, a, 2.)
    extras = {who: extra for _, who, extra in seen}
    assert 'rear_hold' in extras['agent_1'] and extras['agent_0'] == {}
    road, driver, to_shared = behind_road(rear_holds=False)                      # v01 to v03: no such term
    del seen[:]
    driver._commit['agent_0'] = dict(committed=True, rear='agent_1', waited_for=[])
    driver.decide(road, 'agent_1', 2.)
    assert seen[-1][2] == {}


# --------------------------------------------------------------------------- v05: follow only inside the junction

def test_v05_does_not_brake_for_a_committed_ramp_car_that_is_still_on_its_ramp():
    """Step p3-04, validation row 41: the ramp car had committed while queued behind a background car, 50 m short of
    the shared lane and standing still. Under v04 the mainline car named behind its gap braked to follow it."""
    road, old, to_shared = behind_road()
    road.states['agent_0']['speed'] = 0.                       # the committed ramp car stands on its ramp
    to_shared.update(agent_0=50., agent_1=110.)
    state = road.states['agent_1']
    assert old._rear_hold(road, 'agent_1', state) < -1.        # v04: it brakes for it, on an open road
    road, new, to_shared = behind_road(rear_follow='inside')
    road.states['agent_0']['speed'] = 0.
    to_shared.update(agent_0=50., agent_1=110.)
    state = road.states['agent_1']
    assert new._rear_hold(road, 'agent_1', state) == pytest.approx(0.)          # v05: it only keeps to its speed
    state['speed'] = 17.
    assert new._rear_hold(road, 'agent_1', state) < 0.                          # (faster than it was judged at: back)
    state['speed'] = 15.
    road.states['agent_0'].update(lane_id=':n1_0_0', speed=5.)                 # the ramp car is in the junction now,
    to_shared.update(agent_0=30., agent_1=42.)                                 # 7.2 m ahead by distance to the lane
    assert new._rear_hold(road, 'agent_1', state) == pytest.approx(-G.SETTINGS['promise_firm_m_s2'])   # so it follows


def test_v05_lets_the_car_go_when_no_commit_names_it_and_nobody_is_in_the_junction():
    road, driver, to_shared = behind_road(rear_follow='inside')
    state = road.states['agent_1']
    assert driver._rear_hold(road, 'agent_1', state) is not None and 'agent_1' in driver._behind
    driver._commit['agent_0'].update(committed=False)          # the ramp car's test no longer passes: it waits
    assert driver._rear_hold(road, 'agent_1', state) is None and 'agent_1' not in driver._behind
    road, old, to_shared = behind_road()                       # v04 kept holding, for up to 30 s
    old._rear_hold(road, 'agent_1', road.states['agent_1'])
    old._commit['agent_0'].update(committed=False)
    assert old._rear_hold(road, 'agent_1', road.states['agent_1']) is not None
    road, driver, to_shared = behind_road(rear_follow='inside')  # inside the junction the hold stays, named or not
    driver._rear_hold(road, 'agent_1', road.states['agent_1'])
    road.states['agent_0']['lane_id'] = ':n1_0_0'
    driver._commit.pop('agent_0')
    assert driver._rear_hold(road, 'agent_1', road.states['agent_1']) is not None
    with pytest.raises(ValueError):
        D.RuleExpert(lambda: road, record=False, hive=dict(rear_follow='sometimes'))


def test_v05_is_registered_beside_v04_and_the_learned_policies_stay_on_v04():
    assert HP.DRIVERS[HP.V05] == dict(HP.DRIVERS[HP.V04], rear_follow='inside')
    assert HP.DRIVERS[HP.V05 + '-notice'] == dict(HP.DRIVERS[HP.V04 + '-notice'], rear_follow='inside')
    assert D.HIVE['rear_follow'] == 'always' and 'rear_follow' not in HP.DRIVERS[HP.V04]
    assert HP.hive_settings(HP.TEACH, dict(seed=1)) == dict(HP._V04, seed=1)
