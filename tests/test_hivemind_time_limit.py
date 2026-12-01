"""Hive-mind plan v02, decision H-22: driver v05 with a longer time limit on an agreed call, and its comparison."""
import pytest

from experiments import hivemind_benchmark as B
from experiments import hivemind_phase2 as P2
from experiments import hivemind_pool as HP
from experiments import hivemind_time_limit as T
from traffic import hivemind_call as C
from traffic import hivemind_driver as D
from traffic import hivemind_order as O

QUIET = dict(collisions=0, emergencies=0, controlled_emergencies=0, cut_ins=0, stops=0, free_road_stops=0,
             override_episodes=0)


def test_the_new_driver_is_v05_with_the_time_limit_and_nothing_else():
    assert T.DRIVER == HP.V05_30S == 'rule:hivemind-v05-30s'
    mine, v05 = HP.DRIVERS[T.DRIVER], HP.DRIVERS[HP.V05]
    assert {k: v for k, v in mine.items() if k != 'call_timeout_s'} == v05 and mine['call_timeout_s'] == T.LIMIT_S == 30.
    assert D.HIVE['call_timeout_s'] is None and mine.get('order') is None

    def limits(driver):
        return D.RuleExpert(lambda: None, hive=HP.hive_settings(driver, {}), name=driver)._call_limits()
    # v05 keeps the call's own 15 s; the v06 drivers have the order settings' 30 s; the new driver has 30 s and no order
    assert limits(HP.V05) == dict(group=5) and C.SETTINGS['timeout_s'] == T.OLD_LIMIT_S == 15.
    assert limits(T.DRIVER) == dict(group=5, timeout_s=30.)
    assert limits(HP.V06) == dict(group=5, timeout_s=O.SETTINGS['timeout_s']) and O.SETTINGS['timeout_s'] == 30.
    assert C.CallManager('a', limits(HP.V05)).settings['timeout_s'] == 15.
    assert C.CallManager('a', limits(T.DRIVER)).settings == dict(C.SETTINGS, timeout_s=30.)
    with pytest.raises(ValueError, match='Unknown hive settings'):
        D.RuleExpert(lambda: None, hive=dict(call_timeout=30.))


def test_the_test_has_its_own_allowance_and_the_users_words():
    assert B.phase_of('tl-01') == 'hivemind-8' and B.ALLOWANCE['hivemind-8'] == dict(decisions=454_000, seconds=250.)
    words = B.AUTHORIZATIONS['hivemind-8']
    assert '"Yes, test it"' in words and 'December 1, 2026' in words and 'about 210 s' in words
    assert 'No fresh validation row and no held-out row is run' in words
    built = {'hivemind-val2': [dict(case=dict(id='la-nb-pasadena'), controlled_count=16)],
             'hivemind-held-out': [dict(case=dict(id='la-nb-pasadena'), controlled_count=16)], B.DEV: [{}] * 70}
    with pytest.raises(ValueError, match='Phase 3'):     # the fresh rows stay Phase 3's
        B.tasks_of([dict(driver=T.DRIVER, row_set='hivemind-val2', rows=[0])], built, 'hivemind-8')
    with pytest.raises(ValueError, match='Held-out'):
        B.tasks_of([dict(driver=T.DRIVER, row_set='hivemind-held-out', rows=[0])], built, 'hivemind-8')


def test_the_step_is_the_new_driver_on_the_development_rows_and_a_code_check():
    assert T.blocks() == [f'rule:hivemind-v05-30s@hivemind-train@{P2.development_rows()}',
                          'rule:hivemind-v05@hivemind-val@2,8,56']
    assert T.SAVED == 'd2-02' and T.ROW_SET == P2.TRAIN
    text = T.__doc__
    for line in ('fixed before the step was run', 'must give v05\'s exact trace', 'the comparison is void',
                 'at least as many of those rows as `rule:hivemind-v06` did', 'passes no\n   more than v05',
                 'no fewer\n   rows and no fewer patterns pass', 'no more seconds on the road', 'five-line rule',
                 'can only be shown on fresh rows'):
        assert line in text


def row(passes, seed, case='v05-validation-i110-merge-16of16', share=16, timed_out=0, trace='t', on_road=400.,
        merged=30., lengths=(), events=None, last=40.):
    tally = dict(calls=len(lengths) + 1, confirmed=len(lengths), done=len(lengths) - timed_out, declined=1,
                 timed_out=timed_out, cancelled=0, helper_cannot=0, silent=0, not_worth=0, open=0)
    measured = [dict(outcome='timed_out' if i < timed_out else 'done', seconds=s) for i, s in enumerate(lengths)]
    moved = dict(agent_0=dict(merge_completed_t=merged, last_t=last, below_5_s=1.),
                 agent_1=dict(merge_completed_t=None, last_t=50., below_5_s=0.))
    return dict(gates=dict(option_1=passes, recorded=passes), failures=dict(option_1=[] if passes else ['merge']),
                events=dict(QUIET, **(events or {})), movement=moved, ramp={}, cooperation={},
                on_road_all_s=on_road, on_road_ours_s=on_road, trips=[16, 16], trace_sha=trace, case=case, seed=seed,
                share=share, road=P2.road(case),
                hivemind=dict(tally=tally, calls=measured,
                              who_pays=dict(helper_lost_s=0., behind_lost_s=0., background_lost_s=0.)))


def rows_of(**drivers):
    names = dict(v05=T.BASELINE, new=T.DRIVER, v06=T.V06)
    return {(names[d], T.ROW_SET, n): r for d, items in drivers.items() for n, r in enumerate(items)}


RAMP = 'la-110-nb-pasadena-onramp-16of16'


def test_a_row_where_no_call_timed_out_must_be_driven_exactly_as_v05_drives_it():
    base = [row(True, 1), row(False, 2, timed_out=1, lengths=(15.1,)), row(True, 3)]
    mine = [row(True, 1), row(True, 2, trace='other', lengths=(22.,)), row(True, 3)]
    same = T.unchanged(T.of(rows_of(new=mine), T.DRIVER), T.of(rows_of(v05=base), T.BASELINE))
    assert same == dict(rows=3, no_call_timed_out=2, same_trace=2, different=[], driven_differently=1)
    mine[2] = row(True, 3, trace='changed')              # no call timed out there, yet it drove differently
    broken = T.unchanged(T.of(rows_of(new=mine), T.DRIVER), T.of(rows_of(v05=base), T.BASELINE))
    assert broken['different'] == [[T.ROW_SET, 2]] and broken['same_trace'] == 1


def test_the_calls_and_the_merges_are_counted_car_by_car():
    base = [row(False, 1, timed_out=1, lengths=(15.1, 6.), merged=40.), row(True, 2, lengths=(4.,))]
    mine = [row(True, 1, lengths=(21.5, 6.), merged=33., trace='x', last=31.), row(True, 2, lengths=(4.,))]
    rows = rows_of(v05=base, new=mine, v06=mine)
    c = T.calls(T.of(rows, T.BASELINE))
    assert c['tally']['confirmed'] == 3 and c['tally']['timed_out'] == 1 and c['measured'] == 3
    assert c['measured_by_outcome'] == dict(done=2, timed_out=1) and c['longer_than_old_limit'] == 1
    assert T.calls(T.of(rows, T.DRIVER))['longest_s'] == 21.5
    m = T.merges(T.of(rows, T.DRIVER), T.of(rows, T.BASELINE))
    assert m == dict(cars=2, sooner_s=3.5, sooner_sum_s=7., below_5_s=0., cars_sooner=1, cars_later=0,
                     merged_under_baseline_only=0, merged_under_this_driver_only=0)
    late = T.late(T.of(rows, T.DRIVER), T.of(rows, T.BASELINE))
    assert late == dict(cars=4, later=0, sooner=1, worst_s=0., sum_s=-9.)
    assert T.agreement(T.of(rows, T.DRIVER), T.of(rows, T.V06)) == dict(rows=2, same_verdict=2, same_trace=2)
    assert T.timed_out(dict(hivemind=None)) == 0


def reading(i110, ramps, check=None, same=None):
    """The reading of made-up rows: `i110` and `ramps` are (v05 rows, new rows, v06 rows)."""
    def part(v05, new, v06, case):
        fix = [[dict(r, case=case, road=P2.road(case)) for r in group] for group in (v05, new, v06)]
        return T.part(rows_of(v05=fix[0], new=fix[1], v06=fix[2]), lambda r: True)
    check = check or dict(compared=3, same=3, different=[])
    same = same or dict(different=[])
    return T.reading(part(*i110, 'v05-validation-i110-merge-16of16'), part(*ramps, RAMP), check, same)


def test_the_reading_at_the_lane_end_has_three_answers():
    two = lambda a, b: [row(a, 1), row(b, 2)]             # noqa: E731
    quiet = (two(True, True), two(True, True), two(True, True))
    assert reading((two(False, False), two(True, True), two(True, True)), quiet)['i110'] == 'accounts for it'
    assert reading((two(False, False), two(True, False), two(True, True)), quiet)['i110'] == 'in part'
    assert reading((two(True, False), two(False, True), two(True, True)), quiet)['i110'] == 'does not'
    assert reading((two(True, False), two(False, False), two(True, True)), quiet)['i110'] == 'does not'
    assert reading((two(True, True), two(True, True), two(True, False)), quiet)['i110'] == 'nothing to account for'
    found = reading((two(False, False), two(True, True), two(True, False)), quiet)
    assert found['i110_rows'] == dict(v05=0, v05_30s=2, v06=1) and found['i110'] == 'accounts for it'
    assert found['void'] is False and found['ramps']['costs_nothing'] is True


def test_each_line_of_the_cost_at_the_ramps_can_fail_and_a_failed_check_voids_it():
    lane = ([row(False, 1)], [row(True, 1)], [row(True, 1)])
    base = [row(True, 1), row(True, 2)]

    def cost(*mine, **checks):
        return reading(lane, (base, list(mine), base), **checks)
    assert cost(row(True, 1), row(True, 2))['ramps'] == dict(
        no_fewer_rows_pass=True, no_fewer_patterns_pass=True, no_collision=True,
        no_more_emergency_braking_or_cut_ins=True, no_more_seconds_on_the_road=True, costs_nothing=True)
    fewer = cost(row(True, 1), row(False, 2))['ramps']
    assert fewer['no_fewer_rows_pass'] is False and fewer['no_fewer_patterns_pass'] is False
    assert fewer['costs_nothing'] is False
    assert cost(row(True, 1, events=dict(collisions=1)), row(True, 2))['ramps']['no_collision'] is False
    assert cost(row(True, 1, events=dict(cut_ins=1)), row(True, 2))['ramps'][
        'no_more_emergency_braking_or_cut_ins'] is False
    assert cost(row(True, 1, on_road=400.1), row(True, 2))['ramps']['no_more_seconds_on_the_road'] is False
    assert cost(row(True, 1), row(True, 2), check=dict(compared=3, same=2, different=[['hivemind-val', 8]]))['void']
    assert cost(row(True, 1), row(True, 2), check=dict(compared=2, same=2, different=[]))['void']
    assert cost(row(True, 1), row(True, 2), same=dict(different=[['hivemind-train', 4]]))['void']


def test_the_report_text_says_what_was_read():
    v05 = [row(False, 1, timed_out=1, lengths=(15.1,)), row(True, 2, case=RAMP, timed_out=1, lengths=(15.1,))]
    new = [row(True, 1, trace='x', lengths=(20.,), merged=25.), row(False, 2, case=RAMP, trace='y', on_road=405.)]
    rows = rows_of(v05=v05, new=new, v06=[row(True, 1, trace='x'), row(True, 2, case=RAMP)])
    i110, ramps = T.part(rows, lambda r: r['road'] == 'i110'), T.part(rows, lambda r: r['road'] != 'i110')
    check, same = dict(compared=3, same=3, different=[]), T.unchanged(T.of(rows, T.DRIVER), T.of(rows, T.BASELINE))
    added = dict(step='tl-01', code_check=check, unchanged=same, reading=T.reading(i110, ramps, check, same),
                 rule=P2.compare(rows, T.DRIVER)['rule'], i110=i110, ramps=ramps,
                 i110_table=T.table(rows, lambda r: r['road'] == 'i110'),
                 ramp_table=T.table(rows, lambda r: r['road'] != 'i110'))
    text = T.markdown(added)
    assert 'v05 gave its saved trace on 3 of the 3 rows' in text and '- Both hold.' in text
    assert 'the limit accounts for the v06 driver\'s development gain: rows passing v05 0, the new driver 1, v06 1' in text
    assert 'the longer limit has a cost' in text and 'no fewer rows pass: NO' in text
    assert '| 0 | 1 | 16 | fail | pass | pass | 1 | 0 | 0 | no | yes | +0.0 s |' in text
    assert 'Row 1 (pasadena, seed 2, 16 of 16 ours): v05 pass, the new driver fail (merge); v05 had 1 calls time out' in text
    assert 'Calls under v05: 2 asked, 1 agreed, 0 done, 1 timed out' in text
    void = T.markdown(dict(added, reading=dict(added['reading'], void=True)))
    assert '- **The comparison is void.**' in void and '- Both hold.' not in void
    assert 'the same verdict on 1 of 1 rows, the same trace on 1' in text
