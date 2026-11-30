"""Hive-mind MAPPO plan v01, Phases 2 to 4: the charged benchmark runner (experiments/hivemind_benchmark.py).

Its pieces that need neither SUMO nor the ledger: blocks and rows, sizing, the baseline twin of a radio-fault row,
the row-by-row comparison with expert v12 and the summary."""
import pytest

from experiments import hivemind_benchmark as B


def row(case, cars=8, seed=1, scenario=None, faults=None, horizon=800):
    out = dict(case=dict(id=case), controlled_count=cars, seed=seed, horizon_steps=horizon)
    if scenario is not None:
        out.update(scenario=scenario, hivemind=faults or {})
    return out


PASADENA, I110 = 'v12-val-la-nb-pasadena-model-merge-8of16-medium', 'v05-validation-i110-merge'
P1 = [row(PASADENA, 8, 7400001, 'A2-pasadena-8of16'), row(PASADENA, 8, 7400002, 'A2-pasadena-8of16'),
      row(I110, 8, 7400001, 'A5-i110-8of16'), row(I110 + '-16of16', 16, 7400001, 'A5-i110-16of16'),
      row(PASADENA, 8, 7400001, 'C1-pasadena-8of16-loss-10', dict(loss=.1)),
      row(PASADENA, 8, 7400002, 'C1-pasadena-8of16-loss-10', dict(loss=.1)),
      row(I110, 8, 7400001, 'C3-i110-8of16-no-messages-3s', dict(outage=[50, 80]))]
DEV = [row(I110 if i % 14 == 0 else f'case-{i % 14}', 8 if i % 14 in (0, 3, 5) else 1, 6952000 + i, horizon=800 - i)
       for i in range(70)]
BUILT = {B.DEV: DEV, B.P1: P1}


def test_a_block_names_its_driver_row_set_and_rows():
    assert B.parse_block('rule:hivemind-v01@hivemind-p1@scenario:A5') == dict(
        driver='rule:hivemind-v01', row_set='hivemind-p1', rows='scenario:A5')
    for bad in ('rule:x@rows', 'a@b@c@d', 'a@@c'):
        with pytest.raises(ValueError):
            B.parse_block(bad)


def test_rows_are_named_by_number_range_case_scenario_and_car_count():
    assert B.rows_of('all', P1) == list(range(7))
    assert B.rows_of('0,2-3', P1) == [0, 2, 3]
    assert B.rows_of('scenario:A5', P1) == [2, 3] and B.rows_of('scenario:C', P1) == [4, 5, 6]
    assert B.rows_of('case:i110', P1) == [2, 3, 6]
    assert B.rows_of('cars>=16', P1) == [3] and B.rows_of('cars>=8', DEV) == [i for i in range(70) if i % 14 in (0, 3, 5)]
    assert B.rows_of('scenario:A5,0', P1) == [0, 2, 3]                    # a union
    assert B.rows_of([3, 1], P1) == [1, 3]
    for bad in ('scenario:Z', '7', '-1-2'):
        with pytest.raises(ValueError):
            B.rows_of(bad, P1)


def test_expected_decisions_come_from_the_development_case_or_the_road_and_share():
    assert B.expected_decisions(B.DEV, 28, DEV[28]) == 3182 and B.expected_decisions(B.DEV, 5, DEV[5]) == 6666
    assert B.expected_decisions(B.P1, 0, P1[0]) == 2216            # 277 a car on Pasadena, 8 cars
    assert B.expected_decisions(B.P1, 3, P1[3]) == 6368            # 398 a car on I-110, 16 cars
    assert len(B.DEV_MEAN) == 14 and sum(B.DEV_MEAN.values()) * 5 == 135_435   # dev-06 charged 135,462 on the 70 rows


def test_tasks_follow_the_blocks_and_the_parity_task_is_added_once():
    blocks = [dict(driver=B.V12, row_set=B.DEV, rows='case:i110'), dict(driver='rule:hivemind-v01', row_set=B.P1, rows='2-3')]
    tasks, decisions = B.tasks_of(blocks, BUILT)
    assert [(t['row_set'], t['row'], t['driver']) for t in tasks] == (
        [(B.DEV, r, B.V12) for r in (0, 14, 28, 42, 56)] + [(B.P1, 2, 'rule:hivemind-v01'), (B.P1, 3, 'rule:hivemind-v01')])
    assert not any(t.get('parity') for t in tasks) and decisions == [3182] * 5 + [3184, 6368]   # row 28 is a block's
    tasks, decisions = B.tasks_of(blocks[1:], BUILT)
    assert tasks[-1] == dict(row_set=B.DEV, row=28, driver=B.V12, parity=B.PARITY['source']) and decisions[-1] == 3182
    with pytest.raises(ValueError, match='two blocks'):
        B.tasks_of([blocks[1], dict(blocks[1], rows='3')], BUILT)
    with pytest.raises(ValueError, match='Unknown row set'):
        B.tasks_of([dict(driver=B.V12, row_set='v16-study', rows='all')], BUILT)
    with pytest.raises(ValueError, match='Held-out'):
        B.tasks_of([dict(driver=B.V12, row_set='v16-held-out-7', rows='all')], dict(BUILT, **{'v16-held-out-7': DEV}))


def test_a_radio_fault_rows_baseline_is_the_fault_free_row_of_the_same_road_share_and_seed():
    assert [B.twin(B.P1, i, P1) for i in range(7)] == [0, 1, 2, 3, 0, 1, 2]
    assert B.twin(B.DEV, 28, DEV) == 28
    with pytest.raises(ValueError, match='twin'):
        B.twin(B.P1, 1, [P1[0], row(PASADENA, 8, 7400009, 'C1-x', dict(loss=.1))])


def test_a_step_belongs_to_a_phase_with_an_approved_allowance():
    assert B.phase_of('p2-01') == 'hivemind-2' and B.ALLOWANCE['hivemind-2']['seconds'] == 1300.
    # Phases 3 and 4 at the plan's caps, under the user's instruction of November 30 to work through the phases
    assert B.phase_of('p3-01') == 'hivemind-3' and B.ALLOWANCE['hivemind-3']['seconds'] == 6500.
    assert B.phase_of('p4-01') == 'hivemind-4' and B.ALLOWANCE['hivemind-4']['seconds'] == 600.
    for bad in ('p5-01', 'x-1', 'study-03'):
        with pytest.raises(ValueError, match='allowance'):
            B.phase_of(bad)


def test_held_out_rows_run_only_in_a_phase_4_step():
    held = dict(BUILT, **{B.HELD_OUT: DEV})
    block = [dict(driver=B.V12, row_set=B.HELD_OUT, rows='0')]
    for phase in (None, 'hivemind-2', 'hivemind-3'):
        with pytest.raises(ValueError, match='Phase 4'):
            B.tasks_of(block, held, phase)
    tasks, _ = B.tasks_of(block, held, 'hivemind-4')
    assert tasks[0] == dict(row_set=B.HELD_OUT, row=0, driver=B.V12)


def car(merged, lowest, below, last, lane=None):
    return dict(lane_change_t=lane, merge_completed_t=merged, lowest_m_s=lowest, below_5_s=below, last_t=last)


def graded(gates, events=None, trace='t', movement=None, hive=None):
    return dict(case=I110, seed=1, decisions=3000, trace_sha=trace, report_sha='r', events=events or {},
                gates=dict(zip(('option_1', 'approved_rule', 'v15_rules', 'recorded'), gates)), failures={},
                failing_cars={}, waived=None, movement=movement or {}, hivemind=hive)


def test_a_row_is_compared_with_v12_by_gates_events_and_movement():
    base = graded((True, True, True, True), dict(cut_ins=1), 'a',
                  dict(agent_0=car(40.5, 2.28, 8.4, 55.), agent_4=car(None, 17., 0., 50.), agent_7=car(None, 17., 0., 52.)))
    mine = graded((False, False, False, False), dict(cut_ins=1), 'b',
                  dict(agent_0=car(10.5, 9.89, 0., 35.9), agent_4=car(None, 12., 0., 51.1), agent_7=car(None, 14., 0., 52.8)))
    c = B.compare(mine, base)
    assert not c['same_trace'] and c['gained'] == [] and sorted(c['lost']) == ['approved_rule', 'option_1', 'recorded', 'v15_rules']
    assert c['events_changed'] == {} and c['merging_cars'] == ['agent_0'] and c['merged_under_v12_only'] == []
    assert (c['merge_completed_s'], c['below_5_s'], c['last_decision_s']) == (-30.0, -8.4, -17.2)
    worse = graded((True, True, True, False), dict(cut_ins=2, emergencies=1), 'c', dict(agent_0=car(None, 1., 20., 80.)))
    c = B.compare(worse, base)
    assert c['events_changed'] == dict(cut_ins=1, emergencies=1) and c['lost'] == ['recorded']
    assert c['merged_under_v12_only'] == ['agent_0'] and c['merging_cars'] == [] and c['merge_completed_s'] == 0
    assert B.compare(base, base)['same_trace'] and B.compare(base, base)['last_decision_s'] == 0


def test_the_summary_counts_gates_events_calls_and_who_paid():
    tally = dict(acked=1, calls=1, cancelled=0, confirmed=1, declined=0, done=1, helper_cannot=0, not_worth=0, open=0,
                 silent=0, timed_out=0)
    pays = dict(background_lost_s=0, behind_background=0, behind_lost_s=.271, calls_measured=1,
                hardest_behind_m_s2=-.921, hardest_helper_m_s2=-1., helper_lost_s=.761, lost_s=1.032)
    base = graded((True, True, True, True), dict(cut_ins=1), 'a', dict(agent_0=car(40.5, 2.28, 8.4, 55.)))
    mine = graded((False, True, True, False), dict(cut_ins=1), 'b', dict(agent_0=car(10.5, 9.89, 0., 35.9)),
                  dict(tally=tally, who_pays=pays))
    quiet = graded((True, True, True, True), {}, 'q', {}, dict(tally=dict(tally, calls=0, confirmed=0, done=0, acked=0),
                                                               who_pays=dict(pays, calls_measured=0, helper_lost_s=0,
                                                                             behind_lost_s=0, hardest_helper_m_s2=None,
                                                                             hardest_behind_m_s2=None)))
    rows = [dict(mine, row=28, v12=base, against_v12=B.compare(mine, base)),
            dict(quiet, row=0, v12=quiet, against_v12=B.compare(quiet, quiet))]
    s = B.summarize(rows, 'group')
    assert s['rows'] == 2 and s['compared'] == 2 and s['different_trace'] == 1
    assert s['gates'] == dict(option_1=1, approved_rule=2, v15_rules=2, recorded=1)
    assert s['v12_gates'] == dict(option_1=2, approved_rule=2, v15_rules=2, recorded=2)
    assert s['lost_option_1'] == [28] and s['lost_recorded'] == [28] and s['gained_option_1'] == []
    assert s['events'] == dict(cut_ins=1) and s['v12_events'] == dict(cut_ins=1)
    assert (s['merge_completed_s'], s['below_5_s'], s['last_decision_s'], s['merging_cars']) == (-30.0, -8.4, -19.1, 1)
    assert s['calls']['calls'] == 1 and s['calls']['done'] == 1
    assert s['who_pays'] == dict(calls_measured=1, helper_lost_s=.76, behind_lost_s=.27, background_lost_s=0,
                                 behind_background=0, hardest_helper_m_s2=-1., hardest_behind_m_s2=-.921)
    text = B._markdown(dict(step='p2-01', phase='hivemind-2', summary={'rule:hivemind-v01': dict(
        all=s, row_sets=[s], groups=[])}, charge=dict(status='complete', charged_seconds=100.2, decisions=12345,
                                                      evaluation_episodes=9, workers=16)))
    assert 'lost rows [28]' in text and '1 asked, 1 confirmed, 1 done' in text and '100.2 s and 12,345 decisions' in text
    alone = B.summarize([graded((True, True, True, True))], 'v12 only')        # nothing to compare with
    assert 'v12_gates' not in alone and alone['compared'] == 0 and 'calls' not in alone
