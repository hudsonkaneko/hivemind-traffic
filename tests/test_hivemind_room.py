"""Hive-mind plan v02, Phase 0 (experiments/hivemind_room.py): the count of the room for an early merge order, and
the classes the saved records are sorted into. No SUMO and no ledger."""
import pytest

from experiments import hivemind_benchmark as B
from experiments import hivemind_pool as HP
from experiments import hivemind_room as R
from traffic import hivemind_driver as D
from traffic import hivemind_ghost as G

LANE, RAMP, MAIN = 'main_1', ':j_0_0', ':j_1_0'


def scene(cars, front=None, rear=None, merging=()):
    """A logged decision: cars is {id: (ours, distance to the point, speed, 'ramp' or 'main')}; the ramp cars of
    ours get the plan a v01 ask carries (a run-up at 1.5 m/s^2 to 20 m/s)."""
    from traffic import v15_rule_expert as v3
    tick = dict(kind='tick', t=.1, cars={}, points={LANE: {}})
    notes = {}
    for name, (ours, distance, speed, where) in cars.items():
        tick['cars'][name] = [int(ours), 'ramp_0' if where == 'ramp' else 'main_0', 0., speed, 5., 0., 0.]
        tick['points'][LANE][name] = [distance, RAMP if where == 'ramp' else MAIN]
        if ours:
            notes[name] = dict(kind='car', t=.1, agent=name, front=(front or {}).get(name), rear=(rear or {}).get(name),
                               merging=name in merging, mandatory=None, maneuver=False)
            if where == 'ramp':
                eta, entry = v3.run_up(speed, distance, 20.)
                notes[name]['ramp'] = dict(lane=LANE, to_point_m=distance, stop_line_m=distance - 10., eta_s=eta,
                                           entry_m_s=entry, committed=False, waited_for=[])
    return tick, notes


def test_the_probe_is_v05_with_a_log():
    assert R.PROBE == HP.PROBE and R.PARENT == HP.V05 and HP.DRIVERS[HP.PROBE] == HP.DRIVERS[HP.V05]
    assert issubclass(R.Probe, D.RuleExpert)
    own = {name for name in vars(R.Probe) if not name.startswith('__')}
    assert own == {'_start', '_begin_tick', 'decide', '_write', '_snapshot', '_note'}       # nothing that decides
    driver = HP._driver(HP.PROBE)
    assert type(driver) is R.Probe and driver.name == HP.PROBE
    assert driver.hive == dict(D.HIVE, **HP.DRIVERS[HP.V05], seed=0)
    assert type(HP._driver(HP.V05)) is D.RuleExpert


def test_phase_0_has_its_own_ledger_phase_and_approval():
    assert B.phase_of('p0-01') == 'hivemind-5' and B.ALLOWANCE['hivemind-5']['seconds'] == 400.
    assert '"Start Phase 0"' in B.AUTHORIZATIONS['hivemind-5']
    assert B.phase_of('p2-01') == 'hivemind-2' and 'hivemind-2' not in B.AUTHORIZATIONS       # the earlier phases' text
    assert 'experiments/hivemind_room.py' in B.SOURCES


def test_the_line_is_ordered_and_a_later_car_plans_behind_the_car_ahead():
    tick, notes = scene(dict(r1=(True, 36., 10., 'ramp'), r2=(True, 75., 10., 'ramp'), h=(False, 40., 10., 'ramp'),
                             s1=(True, 200., 20., 'main'), s2=(False, 90., 20., 'main'), slow=(False, 30., .2, 'main')))
    line, stream = R.line_of(tick, notes, LANE)
    assert [c['car'] for c in line] == ['r1', 'h', 'r2']
    assert [c['behind_human'] for c in line] == [False, False, True]
    assert line[1]['eta_s'] == pytest.approx(max(4., line[0]['eta_s'] + 1.), abs=1e-3)       # the human: 40 m at 10 m/s
    assert line[2]['eta_s'] >= line[1]['eta_s'] + 1. - 1e-9
    assert [c for _, c in stream] == ['s2', 's1']                                             # the stopped car is left out
    assert stream[0][0] == pytest.approx(4.5) and stream[1][0] == pytest.approx(10.)


def test_a_car_has_room_only_behind_a_car_of_ours_that_can_open_the_gap():
    # one ramp car 75 m out; the stream car behind its place is ours, far enough back to ease off in time
    tick, notes = scene(dict(r=(True, 75., 10., 'ramp'), ahead=(False, 20., 20., 'main'), s=(True, 180., 20., 'main')))
    row, = R.places(tick, notes, LANE)
    assert row['position'] == 1 and row['behind'] == 's' and row['room'] == 'room' and 0. <= row['brake_m_s2'] <= 1.
    # the same car 90 m out: it passes just after the ramp car would arrive, and gentle braking cannot open the gap
    tick, notes = scene(dict(r=(True, 75., 10., 'ramp'), s=(True, 90., 20., 'main')))
    row, = R.places(tick, notes, LANE)
    assert row['behind'] == 's' and row['room'] == 'refuses: too_late' and row['brake_m_s2'] is None
    # a human driver behind the place, nobody behind it, and a helper inside its own merge
    tick, notes = scene(dict(r=(True, 75., 10., 'ramp'), s=(False, 180., 20., 'main')))
    assert R.places(tick, notes, LANE)[0]['room'] == 'the car behind is a human driver'
    tick, notes = scene(dict(r=(True, 75., 10., 'ramp'), s=(True, 20., 20., 'main')))
    assert R.places(tick, notes, LANE)[0]['room'] == 'nobody behind its place'
    tick, notes = scene(dict(r=(True, 75., 10., 'ramp'), s=(True, 180., 20., 'main')), merging=('s',))
    assert R.places(tick, notes, LANE)[0]['room'] == 'refuses: own merge'


def test_a_car_behind_a_human_driver_in_its_line_has_no_room():
    tick, notes = scene(dict(h=(False, 36., 10., 'ramp'), r=(True, 75., 10., 'ramp'), s=(True, 250., 20., 'main')))
    row, = R.places(tick, notes, LANE)
    assert row['position'] == 2 and row['room'] == 'behind a human driver in its line'


def test_the_answer_is_the_drivers_own_offer():
    tick, notes = scene(dict(r=(True, 75., 10., 'ramp'), s=(True, 180., 20., 'main'), h=(False, 195., 20., 'main')),
                        rear=dict(s=['h', 10., 0.]))
    row, = R.places(tick, notes, LANE)
    line, _ = R.line_of(tick, notes, LANE)
    need = dict(to_point_m=75., speed=10., length=5., eta_s=line[0]['eta_s'], entry_speed=line[0]['entry_m_s'])
    me = R.helper(tick, notes, 's', 180.)
    assert me['human_behind'] is True and me['followers'] == 1          # 10 m behind at 20 m/s: 0.5 s
    offer = G.offer(me, need)
    assert (row['room'] == 'room') == (offer['can'] == 'rear') and row['brake_m_s2'] == offer.get('brake_m_s2')
    # the helper's own leader delays the gap: it cannot open before that car has passed by the headway
    tick, notes = scene(dict(r=(True, 75., 10., 'ramp'), s=(True, 180., 20., 'main'), lead=(False, 150., 20., 'main')),
                        front=dict(s=['lead', 25., 0.]))
    me = R.helper(tick, notes, 's', 180.)
    assert me['leader'] == 'lead' and me['leader_passes_s'] == pytest.approx((180. - 25. - 5.) / 20.)


def test_one_place_a_helper_moves_the_second_ramp_car_back_once():
    cars = dict(r1=(True, 60., 10., 'ramp'), r2=(True, 70., 10., 'ramp'),
                s1=(True, 230., 20., 'main'), s2=(True, 330., 20., 'main'))
    tick, notes = scene(cars)
    first, second = R.places(tick, notes, LANE)
    assert first['behind'] == second['behind'] == 's1' and first['room'] == 'room'
    assert first['shared'] is False and second['shared'] is True
    assert second['one_each'] in ('room', 'refuses: too_late', 'refuses: too_slow')         # asked of s2, not s1
    del cars['s2']
    tick, notes = scene(cars)
    assert R.places(tick, notes, LANE)[1]['one_each'] == 'nobody behind its place'


def test_the_rule_counts_second_and_later_ramp_cars_at_12_and_16_of_16():
    def episode(name, share, rooms):
        return dict(road=name, share=share, ramp=[dict(position=p, room=r) for p, r in rooms])
    episodes = [episode('pasadena', 16, [(1, 'room'), (2, 'room'), (3, 'the car behind is a human driver')]),
                episode('adams', 12, [(1, 'refuses: too_late'), (2, 'room'), (3, 'refuses: too_late'), (4, 'room')]),
                episode('pasadena', 8, [(2, 'room')]), episode('i110', 16, [(2, 'room')])]
    result = R.rule(episodes)
    assert result['rows'] == 2 and result['cars'] == 5 and result['with_room'] == 3
    assert result['share'] == .6 and result['passes'] is True and result['threshold'] == .4
    assert R.rule(episodes[:1] + [episode('adams', 16, [(2, 'refuses: too_late')] * 4)])['passes'] is False
    assert R.rule([])['passes'] is False


def record(t, committed, stop=20., leaders=(), waited=(), rear=None, a=0., v=5.):
    return dict(t=t, v=v, a=a, leaders=[list(x) for x in leaders],
                junction=dict(committed=committed, stop_line=stop, waited_for=list(waited), rear=rear, dilemma=False))


def test_what_a_ramp_car_was_doing_before_it_asked():
    ours = {'agent_1'}
    assert R.before_asking(record(.1, True), ours) == 'committed'
    assert R.before_asking(record(.1, False, leaders=[('own', 'x', 8.)], waited=['agent_1']), ours) == 'not first in line'
    assert R.before_asking(record(.1, False, leaders=[('own', 'x', 30.)], waited=['agent_1']), ours) == \
        'waiting for a car of ours, not asked'                         # the car ahead is past the stop line
    assert R.before_asking(record(.1, False, waited=['main_3']), ours) == 'waiting, no car of ours to ask'
    assert R.doing(record(.1, False, leaders=[('own', 'x', 8.)])) == 'not first in line'
    assert R.doing(record(.1, False)) == 'waiting' and R.doing(record(.1, True)) == 'committed'
    assert R.doing(dict(t=.1, v=5., junction=None)) == R.doing(None) == 'past its junction plan'


def test_switches_from_go_to_wait_are_sorted_by_cause():
    ours = {'agent_1'}
    queue = [record(.1, True, rear='main_3'), record(.2, False, leaders=[('own', 'x', 5.)])]
    assert [s['cause'] for s in R.switches(queue, ours)] == ['a car ahead on the ramp']
    braking = [record(.1, False), record(.2, True, a=-1.4, rear='agent_1'), record(.3, True, a=.5, rear='agent_1'),
               record(.4, False)]
    assert [s['cause'] for s in R.switches(braking, ours)] == ['committed while braking']
    assert [s['cause'] for s in R.switches([record(.1, True, rear='agent_1'), record(.2, False)], ours)] == \
        ['the car behind is ours']
    assert [s['cause'] for s in R.switches([record(.1, True, rear='main_3'), record(.2, False)], ours)] == \
        ['the car behind is a human driver']
    assert [s['cause'] for s in R.switches([record(.1, True), record(.2, False)], ours)] == ['no car behind']
    twice = [record(.1, True, rear='main_3'), record(.2, False), record(.3, True, a=-2., rear='main_3'),
             record(.4, False), record(.5, True)]
    assert [s['cause'] for s in R.switches(twice, ours)] == ['the car behind is a human driver',
                                                              'committed while braking']
    assert R.switches([record(.1, False), record(.2, True), record(.3, True)], ours) == []


def test_the_lane_end_asks_the_car_behind_in_the_lane_it_wants():
    cars = dict(a=[1, 'sb2_0', 50., 13., 5., 0., 0.], b=[1, 'sb2_1', 20., 17., 5., 0., 0.],
                far=[1, 'sb2_1', 5., 17., 5., 0., 0.], h=[0, 'sb2_1', 90., 17., 5., 0., 0.],
                other=[1, 'sb1_1', 49., 17., 5., 0., 0.])
    tick = dict(kind='tick', t=.6, points={}, cars=cars)
    note = lambda name, **extra: dict(dict(kind='car', t=.6, agent=name, front=None, rear=None,             # noqa: E731
                                           merging=False, mandatory=None, maneuver=False), **extra)
    notes = dict(a=note('a', mandatory=1, beside=dict(lane='sb2_1', front=['h', 35., 4.], rear=None)), b=note('b'),
                 far=note('far'))
    assert R.behind_on_lane(cars, 'a', 'sb2_1') == ['b', 25.]            # nearest behind on that lane: 50 - 20 - 5
    assert R.behind_on_lane(cars, 'a', 'sb3_1') is None and R.behind_on_lane(cars, 'a', None) is None
    row, = R.lane_end(tick, notes)
    assert row['car'] == 'a' and row['behind'] == 'b' and row['gap_m'] == 25.
    assert row['room'] in ('room', 'refuses: too_late', 'refuses: too_slow')
    cars['b'][0] = 0
    assert R.lane_end(tick, notes)[0]['room'] == 'the car behind is a human driver'
    del cars['b'], cars['far']
    assert R.lane_end(tick, notes)[0]['room'] == 'nobody behind on the same stretch of the lane it wants'
    notes['a']['maneuver'] = True
    assert R.lane_end(tick, notes) == []


def test_one_place_a_helper_strictly_follows_a_whole_line():
    # three ramp cars 2 s apart and stream cars of ours 3.5 s apart: the first two share a gap of the stream
    cars = dict(r1=(True, 60., 10., 'ramp'), r2=(True, 80., 10., 'ramp'), r3=(True, 100., 10., 'ramp'),
                s1=(True, 150., 20., 'main'), s2=(True, 220., 20., 'main'), s3=(True, 290., 20., 'main'))
    tick, notes = scene(cars)
    first = {row['car']: row['behind'] for row in R.places(tick, notes, LANE)}
    assert first['r1'] == first['r2'] == 's1'
    strict = R.zipper(tick, notes, LANE)
    assert set(strict) == {'r1', 'r2', 'r3'} and strict['r1'] == 'room'
    assert all(value in ('room', 'refuses: too_late', 'refuses: too_slow') for value in strict.values())
    # with a human driver next in the stream, the second ramp car has nobody of ours to take
    tick, notes = scene(dict(cars, s2=(False, 220., 20., 'main')))
    assert R.zipper(tick, notes, LANE)['r2'] == 'the car behind is a human driver'
    # and behind a human driver in its own line it has no place at all
    tick, notes = scene(dict(cars, r1=(False, 60., 10., 'ramp')))
    assert R.zipper(tick, notes, LANE) == dict(r2='behind a human driver in its line',
                                              r3='behind a human driver in its line')
