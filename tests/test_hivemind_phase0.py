"""Hive-mind MAPPO plan v01, Phase 0: the pure pieces of the offline count (experiments/hivemind_phase0.py) and of
the cost estimate's record reading (experiments/hivemind_phase0_cost.py). No SUMO, no saved records."""
import math

import pytest

from experiments import hivemind_phase0 as H
from experiments import hivemind_phase0_cost as C

NUL = chr(0)


def state(t=0., lane='sb2_0', x=0., y=0., v=20., angle=0., **extra):
    """A decision state as read_episode builds it: heading north (SUMO angle 0), nothing around."""
    base = dict(t=t, lane=lane, pos=0., v=v, acc=0., x=x, y=y, angle=angle, length=4.8, kind='mainline', allowed=25.,
                front=dict(own=None, left=None, right=None), side=dict(left=None, right=None), entry={}, checks={},
                neighbor=None, sample_t=t + .1, done=False, moving=False)
    base.update(extra)
    return base


def test_lane_index_reads_the_number_after_the_last_underscore():
    assert H.lane_index('sb2_0') == 0
    assert H.lane_index(':n1_1_2') == 2
    assert H.lane_index('mlk_on_0') == 0
    assert H.lane_index(None) is None


def test_along_uses_sumo_headings():
    north = state(angle=0.)
    assert H.along(north, state(x=0., y=10.)) == pytest.approx((10., 0.))
    assert H.along(north, state(x=-3.66, y=0.)) == pytest.approx((0., 3.66))          # west is to the left
    south = state(angle=180.)
    assert H.along(south, state(x=0., y=-10.))[0] == pytest.approx(10.)
    assert H.along(south, state(x=3.66, y=0.))[1] == pytest.approx(3.66)              # east is to the left


def test_rear_match_finds_our_car_by_the_recorded_gap():
    me = state(lane='sb2_0')
    behind = state(lane='sb2_1', x=-3.66, y=-34.8)                 # front bumper 34.8 m back: a 30 m bumper gap
    assert H.rear_match(me, dict(agent_2=behind), 30.) == 'agent_2'
    assert H.rear_match(me, dict(agent_2=behind), 20.) is None      # another car holds that gap
    assert H.rear_match(me, dict(agent_2=state(lane='sb2_2', x=-7.3, y=-34.8)), 30.) is None      # two lanes over
    assert H.rear_match(me, dict(agent_2=state(lane='sb2_1', x=-3.66, y=5.)), 0.) is None         # ahead: a front car


def test_rear_match_takes_an_overlapping_car_at_a_clamped_gap():
    me = state(lane='sb2_0')
    alongside = state(lane='sb2_1', x=-3.66, y=-2.)                 # its front is inside our length
    assert H.rear_match(me, dict(agent_3=alongside), 0.) == 'agent_3'


def test_kinds_put_a_mainline_car_of_ours_first():
    ours, ramp = {'agent_0', 'agent_1', 'agent_5'}, {'agent_0', 'agent_5'}
    assert H.kind_of('agent_1', ours, ramp) == 'ours mainline'
    assert H.kind_of('agent_5', ours, ramp) == 'ours ramp'
    assert H.kind_of('main_3', ours, ramp) == 'background'
    assert H.best_kind({'background', 'ours ramp'}) == 'ours ramp'
    assert H.best_kind({'background', 'ours ramp', 'ours mainline'}) == 'ours mainline'
    assert H.best_kind(set()) == 'none'


def test_gap_bins():
    assert H.gap_bin(.5) == '<0.6'
    assert H.gap_bin(1.6) == '<2.0'
    assert H.gap_bin(2.99) == '<3.0'
    assert H.gap_bin(3.) is None


def test_a_tagged_neighbour_is_the_same_car():
    tagged = dict(id='agent_5' + NUL + 'occupied:sb3_1', bumper_gap_m=3., relative_speed_m_s=0.)
    assert H._car(tagged)['id'] == 'agent_5'
    assert H._car(None) is None
    assert H._entry(dict(front=tagged, rear=None))['front']['id'] == 'agent_5'
    data = dict(actions={.2: dict(agent_0=dict(flow_context=dict(
        entry=dict(front=dict(tagged), rear=None), corridors=dict(left=dict(front=dict(tagged)), own=dict(front=None)))))})
    fc = C.plain_ids(data)['actions'][.2]['agent_0']['flow_context']
    assert fc['entry']['front']['id'] == 'agent_5' and fc['corridors']['left']['front']['id'] == 'agent_5'


def yield_episode():
    """agent_0 waits 2 s at a yield line for agent_1 (ours, mainline) then main_3, commits, and merges at 3.0 s.
    agent_1 drives past on the mainline, 200 m off at first."""
    ramp, mainline, expert = {}, {}, {}
    for i in range(1, 41):
        t = round(i * .1, 1)
        waiting = t <= 2.
        ramp[t] = state(t=t, lane='mlk_on_0', kind='ramp', v=3. if waiting else 8., y=0., done=t >= 3.,
                        neighbor=-3.5 if t == 3.5 else 0.)
        mainline[t] = state(t=t, lane='sb1_0', y=-200. + 20. * t, x=-10., acc=-3.5 if t == 3.6 else 0.)
        waited = ['agent_1', 'main_3'] if t <= 1. else ['main_3']
        expert[t] = dict(t=t, agent='agent_0', task='merge', junction=dict(
            committed=not waiting, waited_for=waited if waiting else [], rear=None if waiting else 'main_7'))
    return dict(cars=dict(agent_0=ramp, agent_1=mainline), expert=dict(agent_0=expert, agent_1={}))


def test_merge_car_counts_the_wait_and_who_it_was_for():
    data = yield_episode()
    c = H.merge_car('agent_0', data, {'agent_0', 'agent_1'}, {'agent_0'})
    assert c['merge_completed_t'] == 3.
    assert c['yield']['wait_s'] == 2. and c['waited_s'] == 2.
    assert c['below_5_s'] == 2.                                     # the 20 waiting decisions at 3 m/s
    assert c['stream_ours'] == ['agent_1'] and c['stream_ours_mainline'] == ['agent_1']
    assert c['stream_background'] == ['main_3']
    assert c['yield']['best_car_by_decision'] == {'ours mainline': 10, 'background': 10}
    assert c['yield']['last_car_by_decision'] == {'background': 20}
    assert c['yield']['accepted_rear'] == 'main_7' and c['yield']['accepted_rear_driver'] == 'background'
    detail = c['stream_ours_detail'][0]
    assert detail['origin'] == 'mainline' and detail['first_t'] == .1 and detail['rank'] == 1
    assert detail['distance_m'] == pytest.approx(math.hypot(10., 198.), abs=.1)       # beyond the 150 m range
    assert c['stream_ours_in_range'] == []


def test_merge_car_names_a_braking_neighbour_of_ours_by_its_own_record():
    data = yield_episode()
    c = H.merge_car('agent_0', data, {'agent_0', 'agent_1'}, {'agent_0'})
    assert c['neighbor_brakes'] == [dict(t=3.6, m_s2=-3.5, car='agent_1', driver='ours')]
    data['cars']['agent_1'][3.6]['acc'] = -1.                       # nobody of ours braked like that: a background car
    c = H.merge_car('agent_0', data, {'agent_0', 'agent_1'}, {'agent_0'})
    assert c['neighbor_brakes'][0]['driver'] == 'background' and c['braking_ours'] == []


def test_merge_car_measures_the_room_beside_a_car_of_ours():
    """A lane change the car must make, refused for 1 s: the rear car is ours and the gap is 12 m short."""
    recs, expert = {}, {}
    check = dict(permitted=False, checks=dict(
        front=dict(current_gap_m=30., projected_gap_m=35., required_gap_m=25., permitted=True),
        rear=dict(current_gap_m=20., projected_gap_m=14., required_gap_m=26., permitted=False)))
    for i in range(1, 11):
        t = round(i * .1, 1)
        recs[t] = state(t=t, lane='sb3_0', kind='ramp', v=14., side=dict(left='sb3_1', right=None),
                        checks=dict(left=check), entry=dict(
                            lane_delta=1, front=dict(id='main_11', bumper_gap_m=30., relative_speed_m_s=2.),
                            rear=dict(id='agent_4', bumper_gap_m=20., relative_speed_m_s=4.)))
        expert[t] = dict(t=t, agent='agent_0', task='merge', mandatory=1, maneuver=False)
    data = dict(cars=dict(agent_0=recs, agent_4={t: state(t=t, lane='sb3_1', y=-25.) for t in recs}),
                expert=dict(agent_0=expert, agent_4={}))
    c = H.merge_car('agent_0', data, {'agent_0', 'agent_4'}, {'agent_0'})
    lane = c['lane_change']
    assert lane['wait_s'] == 1. and lane['gap_cars_by_decision'] == {'ours mainline': 10}
    assert lane['refused_by'] == {'rear:ours': 10}
    assert lane['beside_ours']['short_median_m'] == 12. and lane['beside_ours']['rear_ours_s'] == 1.
    assert lane['beside_ours']['rear_speed_first'] == 18.
    assert c['stream_ours_mainline'] == ['agent_4'] and c['stream_ours_in_range'] == ['agent_4']


def test_passing_row_names_whose_car_refused_the_left_lane():
    """agent_0 could reach the pass for 2 s. For the first second a car of ours sits 10 m behind in the left lane; for
    the second a background car is ahead there. Then it changes lanes."""
    recs, expert = {}, {}
    for i in range(1, 31):
        t = round(i * .1, 1)
        first = t <= 1.
        check = (dict(rear=dict(current_gap_m=10., projected_gap_m=4., required_gap_m=30., permitted=False)) if first
                 else dict(front=dict(current_gap_m=8., projected_gap_m=12., required_gap_m=25., permitted=False)))
        recs[t] = state(t=t, lane='sb2_0', checks=dict(left=dict(permitted=False, checks=check)),
                        front=dict(own=None, right=None, left=None if first else dict(
                            id='main_13', bumper_gap_m=8., relative_speed_m_s=1.)))
        expert[t] = dict(t=t, agent='agent_0', task='passing',
                         early_pass=dict(reachable=t <= 2.5, lane=True, route=True, mask=t > 2., safe=t > 2.),
                         reason='passing_early' if t == 2.1 else None)
    other = {t: state(t=t, lane='sb2_1', x=-3.66, y=-14.8) for t in recs}        # 14.8 m back: a 10 m bumper gap
    data = dict(cars=dict(agent_0=recs, agent_2=other), expert=dict(agent_0=expert, agent_2={}))
    out = H.passing_row(data, {'agent_0', 'agent_2'})
    assert set(out) == {'agent_0'}
    car = out['agent_0']
    assert car['changed_t'] == 2.1 and car['reachable_s'] == 2. and car['refused_s'] == 2.
    assert car['refused_by'] == {'ours': 1., 'background': 1.}
    assert car['ours_blocking_s'] == {'agent_2': 1.}


def test_following_sorts_decisions_by_the_car_ahead():
    def car(front, v=20.):
        return state(v=v, front=dict(own=front, left=None, right=None))
    data = dict(cars=dict(
        agent_0={.1: car(dict(id='agent_1', bumper_gap_m=50., relative_speed_m_s=0.)),      # 2.5 s behind ours
                 .2: car(dict(id='main_2', bumper_gap_m=30., relative_speed_m_s=0.)),       # 1.5 s behind SUMO's
                 .3: car(dict(id='agent_1', bumper_gap_m=80., relative_speed_m_s=0.)),      # 4 s: free
                 .4: car(None), .5: car(None, v=2.)}))                                      # free; slow
    f = H.following(data, {'agent_0', 'agent_1'})
    assert (f['decisions'], f['slow'], f['free'], f['ours'], f['background']) == (5, 1, 2, 1, 1)
    assert f['bins'] == dict(ours={'<3.0': 1}, background={'<2.0': 1})
    assert f['spare_m'] == pytest.approx(50. - .6 * 20.)


def test_crossed_is_the_first_decision_off_the_source_lane():
    where = {.1: (0., 0., 'mlk_on_0'), .2: (0., 0., 'mlk_on_0'), .3: (0., 0., ':n2_5_0'), .4: (0., 0., 'sb2_0')}
    assert C.crossed(where, 'mlk_on_0') == .3
    assert C.crossed(where, 'sb9_0') is None
