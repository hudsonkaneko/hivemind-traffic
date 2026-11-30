"""Hive-mind MAPPO plan v01, Phase 1: the code checks' evidence builder (experiments/hivemind_phase1_report.py).

The pieces that read an episode's records, on made-up records. No SUMO."""
import gzip
import json

from experiments import hivemind_phase1_report as R


def record(acceleration=0., lane=0, cut_in=None):
    return dict(requested_acceleration=acceleration, lane_request=lane, v14_cut_in=cut_in)


def test_a_background_car_braking_hard_behind_one_of_ours_is_listed_with_its_braking():
    rows = {5.1: dict(agent_0=record(), agent_4=record()),
            5.2: dict(agent_0=record(cut_in=dict(excess_m_s2=1.4999999, followers=['ramp_1'])), agent_4=record()),
            5.3: dict(agent_0=record(cut_in=dict(excess_m_s2=0., followers=[])), agent_4=record())}
    assert R.hard_braking_behind(rows) == [dict(t=5.2, ahead='agent_0', braking=['ramp_1'], braking_m_s2=4.5)]
    assert R.hard_braking_behind({1.: dict(agent_0=record())}) == []
    assert R.brake_text(R.hard_braking_behind(rows)) == 'ramp_1 behind agent_0 at 5.2 s (4.5 m/s²)'
    assert R.brake_text([]) == 'none'


def test_the_first_decision_that_differs_is_found_car_by_car():
    v12 = {4.7: dict(agent_0=record(-2.), agent_4=record(0.), agent_7=record(0.)),
           4.8: dict(agent_0=record(-2.7), agent_4=record(0.), agent_7=record(0.)),
           5.2: dict(agent_0=record(-1.99), agent_4=record(0.), agent_7=record(0.)),
           7.6: dict(agent_0=record(.8), agent_4=record(0.), agent_7=record(0.))}
    on = {4.7: dict(agent_0=record(-2.), agent_4=record(0.), agent_7=record(0.)),
          4.8: dict(agent_0=record(-2.7), agent_4=record(-.3), agent_7=record(0.)),
          5.2: dict(agent_0=record(-1.89), agent_4=record(-1.), agent_7=record(0.)),
          7.6: dict(agent_0=record(.8, lane=1), agent_4=record(-1.)),            # agent_7 has left: not compared
          9.9: dict(agent_0=record(1.))}                                          # a time v12's run does not have
    assert R.first_difference(v12, on) == dict(agent_0=5.2, agent_4=4.8)
    assert R.first_difference(v12, v12) == {}
    lane_only = {4.7: dict(agent_0=record(-2., lane=1))}
    assert R.first_difference({4.7: dict(agent_0=record(-2.))}, lane_only) == dict(agent_0=4.7)


def test_the_merge_gates_numbers_and_the_call_events_are_read_from_the_report(tmp_path):
    report = dict(
        quality_merges=dict(agent_0=dict(qualified=False, samples=161, speed_match_fraction=.98757763975,
                                         scope='Observed approach'), note='not a car'),
        v09_graded_quality=dict(agent_0=dict(neighbor_calm_fraction=.99378881987, speed_match_fraction=.98757763975)),
        hivemind=dict(events=[dict(event='ask', car='agent_0', t=4.4)]))
    (tmp_path / 'report.json').write_text(json.dumps(report), encoding='utf-8')
    assert R.gate(tmp_path) == dict(agent_0=dict(qualified=False, samples=161, speed_match_fraction=.988,
                                                 neighbor_calm_fraction=.994))
    assert R.call_events(tmp_path) == [dict(event='ask', car='agent_0', t=4.4)]
    (tmp_path / 'report.json').write_text(json.dumps(dict(quality_merges=dict(agent_2=dict(
        qualified=True, samples=161, speed_match_fraction=1.)))), encoding='utf-8')
    assert R.gate(tmp_path)['agent_2']['neighbor_calm_fraction'] is None      # no graded record for that car
    assert R.call_events(tmp_path) == []                                       # a run without the cooperative driver


def test_an_action_log_is_read_by_time(tmp_path):
    episode = tmp_path / 'episode-1-abc'
    episode.mkdir()
    with gzip.open(episode / 'actions.jsonl.gz', 'wt', encoding='utf-8') as f:
        for time in (.1, .2, .30000000000000004):
            f.write(json.dumps(dict(time=time, control_mode='x', agents=dict(agent_0=record(time)))) + '\n')
    rows = R.steps(tmp_path)
    assert sorted(rows) == [.1, .2, .3] and rows[.3]['agent_0']['requested_acceleration'] == .30000000000000004


def test_merging_cars_are_the_ones_with_a_completed_merge():
    movement = dict(agent_0=dict(merge_completed_t=10.5), agent_4=dict(merge_completed_t=None))
    assert R.merging(movement) == dict(agent_0=dict(merge_completed_t=10.5))
    assert len(R.CHECKS) == 5 and [c[0] for c in R.CHECKS] == [1, 2, 3, 4, 5]
