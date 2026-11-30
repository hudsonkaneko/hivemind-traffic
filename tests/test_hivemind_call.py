"""Hive-mind MAPPO plan v01, Phase 1: the call, its channel, who is asked, and the gap opening (pure pieces; no
SUMO). traffic/hivemind_channel.py, hivemind_call.py, hivemind_group.py, hivemind_ghost.py."""
import math

import pytest

from traffic import hivemind_call as C
from traffic import hivemind_ghost as G
from traffic import hivemind_group as GR
from traffic import v15_rule_expert as v3
from traffic.hivemind_channel import Channel, draw

HERE = {c: (0., 10. * i) for i, c in enumerate('ABCDEFGH')}       # everyone within reach of everyone


def rear(cost=1.5, brake=.5, **extra):
    return dict(can=C.REAR, cost_s=cost, brake_m_s2=brake, **extra)


class World:
    """A few call managers on one channel, stepped the way the driver will step them."""

    def __init__(self, cars, offers=None, positions=None, settings=None, **channel):
        self.channel = Channel(**channel)
        self.m = {c: C.CallManager(c, settings) for c in cars}
        self.offers = offers or {}
        self.positions = positions or HERE
        self.k = 0

    @property
    def t(self):
        return round(self.k * .1, 1)

    def tick(self, before=None):
        inbox = self.channel.deliver(self.k, self.positions)
        for car, m in self.m.items():
            m.receive(self.t, inbox.get(car, []))
        if before:
            before(self)
        for car, m in self.m.items():
            m.offering(self.t, lambda ask, car=car: self.offers.get(car, dict(can=C.DECLINE, reason='no')))
            if m.call and m.call['state'] == 'confirmed':
                m.update(self.t, dict(m.call['need'], seen=self.t))
            for message, to in m.step(self.t):
                self.channel.send(self.k, car, message, to)
        self.k += 1

    def run(self, ticks, before=None):
        for _ in range(ticks):
            self.tick(before)

    def events(self, car, *names):
        return [(e['t'], e['event']) for e in self.m[car].events if not names or e['event'] in names]


# --------------------------------------------------------------------------- the channel

def test_channel_delivers_one_step_late_and_only_in_reach():
    ch = Channel(reach_m=250.)
    ch.send(0, 'A', dict(kind='ask'), ['B', 'C', 'A'])
    where = dict(A=(0., 0.), B=(0., 249.), C=(0., 251.))
    assert ch.deliver(0, where) == {}
    got = ch.deliver(1, where)
    assert list(got) == ['B'] and got['B'][0]['sender'] == 'A' and got['B'][0]['sent_step'] == 0
    assert ch.counts['sent'] == 2 and ch.counts['delivered'] == 1 and ch.counts['out_of_reach'] == 1
    assert ch.counts['delivered:ask'] == 1 and ch.pending() == 0


def test_channel_loss_is_seeded_and_does_not_depend_on_order():
    def run(order):
        ch = Channel(loss=.3, seed=7)
        for car in order:
            ch.send(0, car, dict(kind='ask'), [c for c in 'ABCDEFGH' if c != car])
        got = ch.deliver(1, HERE)
        return {r: sorted(m['sender'] for m in ms) for r, ms in got.items()}, dict(ch.counts)
    first, counts = run('ABCDEFGH')
    assert (first, counts) == run('HGFEDCBA')
    assert counts['delivered'] + counts['lost'] == counts['sent'] == 56 and 5 < counts['lost'] < 30
    assert 0. <= draw(7, 1, 'A', 'B', 1) < 1. and draw(7, 1, 'A', 'B', 1) != draw(8, 1, 'A', 'B', 1)


def test_channel_silent_car_and_outage():
    ch = Channel()
    ch.silent.add('B')
    ch.send(0, 'A', dict(kind='ask'), ['B', 'C'])
    ch.send(0, 'B', dict(kind='ask'), ['A'])
    assert list(ch.deliver(1, HERE)) == ['C'] and ch.counts['silenced'] == 2
    ch = Channel()
    ch.outage(3, 5)
    for k in range(6):
        ch.send(k, 'A', dict(kind='ask'), ['B'])
    heard = [bool(ch.deliver(k, HERE)) for k in range(1, 8)]
    assert heard == [True, True, False, False, False, True, False]


# --------------------------------------------------------------------------- the call

def test_a_call_runs_ask_offer_confirm_ack_done_in_about_0p4_s():
    w = World('ABC', offers=dict(B=rear(), C=dict(can=C.DECLINE, reason='not_in_lane')))
    assert w.m['A'].ask(0., dict(eta_s=6.), urgency_s=9., group=['B', 'C'])
    w.run(6)
    assert w.events('A', 'ask', 'confirm', 'acked') == [(0., 'ask'), (.2, 'confirm'), (.4, 'acked')]
    assert w.m['A'].call['rear'] == 'B' and w.m['A'].role == 'asker'
    assert w.m['B'].role == C.REAR and w.m['C'].role is None
    ghost = w.m['B'].ghost(w.t)
    assert ghost['asker'] == 'A' and ghost['eta_s'] == 6. and ghost['age_s'] <= .2 + 1e-9
    w.m['A'].finish(w.t, 'done')
    w.run(3)
    assert w.m['B'].role is None and w.m['A'].outcomes[0]['outcome'] == 'done'
    assert C.tally(w.m.values()) == dict(calls=1, open=0, confirmed=1, acked=1, done=1, cancelled=0, declined=0,
                                         not_worth=0, timed_out=0, silent=0, helper_cannot=0)


def test_the_first_car_behind_the_gap_is_named_not_the_cheapest():
    """Code check 4: the second car back offered a little less braking and was named, and the first car back, not
    part of the call, sat in the gap. The car that reaches the point first, of those that can be behind, is it."""
    offers = dict(B=rear(2., .5, passes_s=9.), C=rear(1., .5, passes_s=7.2), D=rear(.1, .1, passes_s=7.2),
                  E=dict(can=C.FRONT, passes_s=3.))
    assert C.choose(offers) == ('C', None)                                          # first to pass; the lower id
    assert C.choose(dict(B=rear(.1, .1, passes_s=9.), C=rear(3., 1., passes_s=7.))) == ('C', None)   # not the cheapest
    assert C.choose(dict(B=rear(1.), C=rear(.5))) == ('B', None)                    # no times given: the lower id
    assert C.choose(dict(E=dict(can=C.FRONT), F=dict(can=C.DECLINE))) == (None, 'declined')
    assert C.offer_score(rear(1., .5, behind_cost_s=2.)) == 3.5                     # what a call costs the group


def test_a_call_is_dropped_when_it_is_not_worth_its_cost():
    s = dict(C.SETTINGS, worth=1.)
    assert C.choose(dict(B=rear(4., .5)), gain_s=3., settings=s) == (None, 'not_worth')
    assert C.choose(dict(B=rear(4., .5)), gain_s=5., settings=s) == ('B', None)
    w = World('AB', offers=dict(B=rear(4.)), settings=dict(worth=1.))
    w.m['A'].ask(0., dict(eta_s=6., gain_s=3.), 9., ['B'])
    w.run(5)
    assert w.m['A'].outcomes[0]['outcome'] == 'not_worth' and w.m['B'].role is None


def test_nobody_can_help_ends_the_call_and_the_car_waits_before_asking_again():
    w = World('ABC')
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B', 'C'])
    w.run(4)
    assert w.m['A'].outcomes[0]['outcome'] == 'declined' and w.m['A'].call is None
    assert not w.m['A'].can_ask(w.t) and not w.m['A'].ask(w.t, dict(eta_s=6.), 9., ['B'])
    assert w.m['A'].can_ask(w.m['A'].last_end_t + 3.)
    assert not w.m['A'].ask(10., dict(eta_s=6.), 9., [])                           # nobody in reach


def test_the_asker_stops_waiting_for_offers_after_offer_wait():
    w = World('AB', positions=dict(A=(0., 0.), B=(0., 400.)))                      # B never hears the ask
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B'])
    w.run(6)
    assert w.events('A', 'declined') == [(.4, 'declined')]


def test_a_call_survives_lost_messages():
    w = World('ABC', offers=dict(B=rear(), C=rear(3.)), loss=.3, seed=3)
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B', 'C'])
    w.run(40)
    assert w.channel.counts['lost'] > 10
    assert w.m['A'].call and w.m['A'].call['state'] == 'confirmed' and w.m['A'].call['ack_t'] is not None
    assert w.m[w.m['A'].call['rear']].role == C.REAR


def test_silence_ends_the_call_on_both_sides():
    w = World('AB', offers=dict(B=rear()))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B'])
    w.run(10)
    assert w.m['B'].role == C.REAR
    w.channel.silent.add('B')                                  # the helper's radio fails
    w.run(8)
    assert w.m['A'].outcomes[0]['outcome'] == 'silent' and w.m['B'].role is None
    assert w.events('B', 'silent')
    ended = w.m['A'].outcomes[0]['end_t']
    assert 1.0 < ended <= 1.0 + C.SETTINGS['silent_s'] + .3


def test_a_confirmed_call_times_out():
    w = World('AB', offers=dict(B=rear()), settings=dict(timeout_s=2.))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B'])
    w.run(30)
    out = w.m['A'].outcomes[0]
    assert out['outcome'] == 'timed_out' and out['end_t'] == pytest.approx(out['confirm_t'] + 2.1)
    assert w.m['B'].role is None and w.events('B', 'released')


def test_one_job_at_a_time_the_first_confirm_keeps_the_helper():
    w = World('ABH', offers=dict(H=rear()))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['H'])
    w.m['B'].ask(0., dict(eta_s=6.), 9., ['H'])
    w.run(8)
    assert w.m['H'].helping['asker'] == 'A'                    # equal urgency: the lower id
    assert w.m['B'].outcomes[0]['outcome'] == 'helper_cannot' and w.m['B'].outcomes[0]['reason'] == 'busy'
    assert w.m['A'].call['state'] == 'confirmed'


def test_a_much_more_urgent_call_takes_the_helper_over():
    w = World('ABH', offers=dict(H=rear()))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['H'])
    w.run(8)
    assert w.m['H'].helping['asker'] == 'A'
    w.m['B'].ask(w.t, dict(eta_s=3.), 4., ['H'])               # 5 s more urgent than A's
    w.run(8)
    assert w.m['H'].helping['asker'] == 'B' and w.events('H', 'preempted')
    assert w.m['A'].outcomes[0]['outcome'] == 'helper_cannot' and w.m['A'].outcomes[0]['reason'] == 'preempted'


def test_a_slightly_more_urgent_call_does_not():
    w = World('ABH', offers=dict(H=rear()))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['H'])
    w.run(8)
    w.m['B'].ask(w.t, dict(eta_s=5.), 8., ['H'])               # within the 2 s margin
    w.run(8)
    assert w.m['H'].helping['asker'] == 'A' and w.m['B'].outcomes[0]['outcome'] == 'declined'


def test_a_car_that_is_asking_declines_other_asks():
    w = World('ABC', offers=dict(B=rear(), C=rear()))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B'])
    w.m['B'].ask(0., dict(eta_s=6.), 9., ['C'])
    w.run(6)
    assert w.m['A'].outcomes[0]['outcome'] == 'declined'       # B was busy with its own call
    assert w.m['B'].call['rear'] == 'C'


def test_a_helper_that_can_no_longer_help_says_so():
    w = World('AB', offers=dict(B=rear()))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B'])
    w.run(8)
    w.m['B'].withdraw(w.t, 'a human driver cut in')
    w.run(3)
    out = w.m['A'].outcomes[0]
    assert out['outcome'] == 'helper_cannot' and out['reason'] == 'a human driver cut in' and w.m['B'].role is None


def test_the_car_ahead_of_the_gap_is_named_when_it_is_ours():
    w = World('ABF', offers=dict(B=rear(leader='F'), F=dict(can=C.FRONT, passes_s=2.)))
    w.m['A'].ask(0., dict(eta_s=6.), 9., ['B', 'F'])
    w.run(8)
    assert w.m['A'].call['rear'] == 'B' and w.m['A'].call['front'] == 'F'
    assert w.m['F'].role == C.FRONT and w.m['B'].role == C.REAR


def test_an_offer_must_say_what_the_car_can_do():
    m = C.CallManager('B')
    m.receive(0., [dict(kind='ask', call='A#1', sender='A', group=['B'], urgency_s=9., need={})])
    with pytest.raises(ValueError):
        m.offering(0., lambda ask: dict(cost_s=1.))


# --------------------------------------------------------------------------- who is asked

def cars():
    """A ramp car at the origin, 6 s from the merge point; four of ours on the mainline stream; one in a far lane."""
    return dict(
        S1=dict(x=0., y=-60., speed=20., to_point_m=60.),       # passes in 3 s: ahead of the asker's gap
        S2=dict(x=0., y=-110., speed=20., to_point_m=110.),     # 5.5 s: behind the gap (after 6 s less 1 s headway)
        S3=dict(x=0., y=-150., speed=20., to_point_m=150.),     # 7.5 s
        S4=dict(x=0., y=-240., speed=20., to_point_m=240.),     # 12 s
        F=dict(x=8., y=-5., speed=20., to_point_m=None),        # level with the asker, two lanes over
        OLD=dict(x=0., y=-100., speed=20., to_point_m=100., age_s=.8),
        FAR=dict(x=0., y=-300., speed=20., to_point_m=300.))


def test_nearest_is_the_users_rule():
    asker = dict(id='A', x=0., y=0.)
    assert GR.nearest(asker, cars()) == ['F', 'S1', 'S2', 'S3', 'S4']
    assert GR.nearest(asker, cars(), n=2) == ['F', 'S1']
    assert GR.nearest(asker, cars(), reach_m=150.) == ['F', 'S1', 'S2', 'S3']
    assert 'OLD' not in GR.nearest(asker, cars(), n=9) and 'FAR' not in GR.nearest(asker, cars(), n=9)


def test_relevant_takes_the_cars_either_side_of_the_gap_first():
    asker = dict(id='A', x=0., y=0.)
    assert GR.relevant(asker, cars(), eta_s=6.) == ['S2', 'S1', 'S3', 'S4']        # never the far-lane car
    assert GR.relevant(asker, cars(), eta_s=6., n=2) == ['S2', 'S1']
    assert GR.relevant(asker, cars(), eta_s=6., reach_m=150.) == ['S2', 'S1', 'S3']
    assert GR.relevant(dict(asker, leader='F'), cars(), eta_s=6.)[-1] == 'F'       # its own leader, last
    both = GR.compare(asker, cars(), eta_s=6., n=3)
    assert both['nearest'] == ['F', 'S1', 'S2'] and both['relevant'] == ['S2', 'S1', 'S3']
    assert not both['same'] and both['missed_by_nearest'] == ['S3']


def test_a_stopped_car_has_no_passing_time():
    assert GR.passing_s(dict(speed=.2, to_point_m=50.)) is None
    assert GR.passing_s(dict(speed=20., to_point_m=None)) is None
    assert GR.passing_s(dict(speed=20., to_point_m=50.)) == 2.5


# --------------------------------------------------------------------------- the gap opening

def test_the_following_term_is_the_rule_drivers_own():
    merge = dict(a_max=1.8, b=2.0, time_gap=1.2, min_gap=3.0)
    for v, u, gap in ((20., 20., 30.), (22., 12., 40.), (10., 15., 8.), (5., 0., 3.)):
        assert G.idm_term(v, u, gap) == pytest.approx(v3.idm_interaction(v, u, gap, **merge))


NEED = dict(to_point_m=90., speed=15., length=4.8, eta_s=6., entry_speed=15.)


def test_a_car_that_passes_first_offers_to_be_the_car_ahead():
    out = G.offer(dict(to_point_m=60., speed=20.), NEED)
    assert out == dict(can=C.FRONT, passes_s=3., cost_s=0., brake_m_s2=0.)
    assert G.offer(dict(to_point_m=None, speed=20.), NEED) == dict(can=C.DECLINE, reason='not_in_lane')


def test_a_car_already_far_enough_back_offers_at_no_cost():
    out = G.offer(dict(to_point_m=200., speed=20.), NEED)        # 80 m short of the point when the asker arrives
    assert out['can'] == C.REAR and out['cost_s'] == 0. and out['brake_m_s2'] == 0. and out['fall_back_m'] == 0.


def test_the_cost_of_falling_back_is_the_distance_over_the_speed():
    me = dict(to_point_m=140., speed=20., followers=2)           # 20 m short of the point at 6 s: not enough
    out = G.offer(me, NEED)
    assert out['can'] == C.REAR and out['opens_s'] == 6. and out['passes_s'] == 7.   # 140 m at 20 m/s
    slower = out['brake_m_s2'] * 6.
    want = 4.8 + G.desired_gap(20. - slower, 15.)                # the gap it wants at the speed it will have then
    assert 20. + out['fall_back_m'] == pytest.approx(want, abs=.05) and out['gap_m'] == pytest.approx(want, abs=.05)
    assert out['fall_back_m'] == pytest.approx(slower * 6. / 2., abs=.02)          # braking steadily for 6 s
    assert out['cost_s'] == pytest.approx(out['fall_back_m'] / 20., abs=.002)
    assert out['behind_cost_s'] == pytest.approx(2. * out['cost_s'], abs=.002)
    assert out['speed_then'] == pytest.approx(20. - slower, abs=.02) and .5 < out['brake_m_s2'] < .8


def test_a_car_that_cannot_open_the_gap_gently_declines():
    late = G.offer(dict(to_point_m=70., speed=20.), dict(NEED, eta_s=3.))          # 10 m short of the point at 3 s
    assert late['can'] == C.DECLINE and late['reason'] == 'too_late' and late['short_m'] > 0.
    assert G.offer(dict(to_point_m=140., speed=20.), NEED)['brake_m_s2'] > .5
    gentle = G.offer(dict(to_point_m=140., speed=20., human_behind=True), NEED)    # the limit is 0.5 m/s^2 then
    assert gentle['can'] == C.DECLINE and gentle['reason'] == 'too_late'
    slow = G.offer(dict(to_point_m=42., speed=6.), dict(NEED, eta_s=6., entry_speed=6.))
    assert slow['can'] == C.DECLINE and slow['reason'] == 'too_slow'               # it may not drop below 5 m/s


def test_the_gap_cannot_open_before_the_helpers_own_leader_has_passed():
    me = dict(to_point_m=200., speed=20., leader='M', leader_passes_s=8.)
    out = G.offer(me, NEED)
    assert out['opens_s'] == 9. and out['leader'] == 'M'         # the leader passes at 8 s, plus the 1 s headway
    assert out['can'] == C.REAR and out['fall_back_m'] > 0.      # by then it would be only 20 m short of the point


def test_the_ghost_is_the_asker_seen_in_the_helpers_lane():
    shadow = G.ghost(140., NEED)
    assert shadow == dict(gap_m=140. - 90. - 4.8, speed=15.)
    assert G.ghost(None, NEED) is None and G.ghost(400., NEED) is None             # not in the lane; too far ahead
    assert G.ghost(80., NEED)['gap_m'] < 0.                                         # the asker is still behind me
    term = G.ghost_term(20., shadow)
    assert term == pytest.approx(G.idm_term(20., 15., shadow['gap_m']))
    assert G.ghost_term(20., G.ghost(100., NEED)) == -1.0                           # never harder than the call allows
    assert G.ghost_term(20., G.ghost(100., NEED), human_behind=True) == -.5
    assert G.ghost_term(20., None) is None
    assert G.on_track(dict(gap_m=40., speed=15.), 15.) and not G.on_track(dict(gap_m=10., speed=15.), 15.)


def test_beside_the_helper_matches_speed_and_keeps_the_checks_gap():
    from traffic.highway_flow_rl_v03_rewards import required_gap
    for f, l in ((12., 8.), (18., 14.), (5., 15.), (26.8, 26.8)):
        assert G.required_gap(f, l) == required_gap(f, l)                          # the environment's own
    behind = dict(gap_m=48., speed=11.5)
    assert G.beside_term(11.5, behind) == pytest.approx(0.)                        # same speed, room to spare: hold
    assert G.beside_term(15.5, behind) == -1.0                                     # faster than the asker: ease off
    assert G.beside_term(15.5, behind, human_behind=True) == -.5
    assert G.beside_term(9.5, behind) > 0.                                         # slower: nothing to give up
    close = dict(gap_m=15., speed=11.5)                                            # under the check's 19.75 m
    assert G.beside_term(11.5, close) < 0. and G.beside_term(11.5, close) >= -1.0
    assert G.beside_term(11.5, None) is None
    assert G.ghost_term(15.5, behind) > 0.                                         # the yield-line rule would close in


def test_a_helper_is_not_slowed_far_below_what_it_agreed_to():
    assert G.floor_speed(19.4, 18.4) == pytest.approx(16.4)                        # 2 m/s under the entry speed
    assert G.floor_speed(11.7, 11.45) == pytest.approx(9.45)
    assert G.floor_speed(6., 3.) == 5.                                             # never under 5 m/s


def test_lost_time_is_the_distance_fallen_back_over_the_speed():
    assert G.lost_time_s([20.] * 50, 20.) == 0.
    assert G.lost_time_s([18.] * 50, 20.) == pytest.approx(10. / 20.)              # 2 m/s for 5 s: 10 m, half a second
    assert G.lost_time_s([18.] * 50, 0.) == 0.


def test_a_helper_following_the_ghost_opens_the_gap_by_the_askers_arrival():
    """A helper 6 m behind where it should be, both cars at 20 m/s, 8 s from the point: following the ghost at no
    more than 1.0 m/s^2 opens the rule driver's merge gap before the asker arrives."""
    v, d_asker, d_me = 20., 160., 160. + 4.8 + G.desired_gap(20., 20.) - 6.
    hardest = 0.
    for _ in range(80):
        need = dict(to_point_m=d_asker, speed=20., length=4.8)
        a = min(G.ghost_term(v, G.ghost(d_me, need)), 1.8 * (1. - (v / 20.) ** 4) if v < 20. else 0.)
        hardest = min(hardest, a)
        v = max(0., v + a * .1)
        d_me -= v * .1
        d_asker -= 20. * .1
    assert d_asker == pytest.approx(0., abs=1e-6) and hardest >= -1.0
    assert d_me - 4.8 >= G.desired_gap(v, 20.) - 1.5 and math.isclose(v, 20., abs_tol=1.5)
