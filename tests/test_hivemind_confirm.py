"""Hive-mind plan v02, decision H-23: the confirmation rows, their guards, and the rule fixed beforehand."""
import json

import pytest

from experiments import hivemind_benchmark as B
from experiments import hivemind_check as K
from experiments import hivemind_confirm as CF
from experiments import hivemind_phase2 as P2
from experiments import hivemind_time_limit as T
from experiments import v15_runner as R
from traffic import hivemind_scenarios as S

QUIET = dict(collisions=0, emergencies=0, controlled_emergencies=0, cut_ins=0, stops=0, free_road_stops=0,
             override_episodes=0)
I110 = 'v05-validation-i110-merge'


def test_the_confirmation_rows_are_the_lane_end_at_twenty_seeds_nobody_has_used():
    built = B._built_rows()
    rows = built[CF.ROW_SET]
    assert CF.ROW_SET == S.CONFIRM_SET == B.CONFIRM and len(rows) == 40 and not any(r.get('hivemind') for r in rows)
    assert all(r['case']['id'].startswith(I110) and P2.road(r['case']['id']) == 'i110' for r in rows)
    assert [r['controlled_count'] for r in rows] == [8] * 20 + [16] * 20          # the rows at 16 of 16 are 20 to 39
    assert [r['seed'] for r in rows[:20]] == [r['seed'] for r in rows[20:]] == list(range(7405001, 7405021))
    assert len({P2.pattern(dict(case=r['case']['id'], seed=r['seed'])) for r in rows}) == CF.SEEDS == 20
    others = {r['seed'] for name in ('hivemind-p1', 'hivemind-train', 'hivemind-val', 'hivemind-held-out',
                                     'hivemind-val2') for r in built[name]}
    assert not others & {r['seed'] for r in rows}        # no seed is shared with a set a driver has seen
    assert not set(range(7404001, 7404021)) & {r['seed'] for r in rows}            # left for plan v02's Phase 4
    assert len(built['hivemind-val2']) == 100 and len(built['hivemind-train']) == 240           # the others unchanged


def test_the_rows_run_once_in_their_own_step_and_never_as_a_code_check(tmp_path, monkeypatch):
    assert B.phase_of('tc-01') == 'hivemind-9' and B.ALLOWANCE['hivemind-9'] == dict(decisions=545_000, seconds=300.)
    words = B.AUTHORIZATIONS['hivemind-9']
    assert '"Yes, confirm it"' in words and 'up to 300 s' in words and 'December 1, 2026' in words
    assert 'The rows run once' in words and 'no held-out row is run' in words
    block = [dict(driver=CF.DRIVER, row_set=CF.ROW_SET, rows=[0])]
    built = {CF.ROW_SET: [dict(case=dict(id=I110), controlled_count=8)], B.DEV: [{}] * 70}
    for phase in ('hivemind-8', 'hivemind-7', 'hivemind-6', 'hivemind-4'):
        with pytest.raises(ValueError, match='its own step'):
            B.tasks_of(block, built, phase)
    tasks, _ = B.tasks_of(block, built, 'hivemind-9')
    assert tasks[0] == dict(row_set=CF.ROW_SET, row=0, driver=CF.DRIVER)
    with pytest.raises(ValueError, match='Phase 3'):     # and the fresh validation rows stay Phase 3's
        B.tasks_of([dict(driver=CF.DRIVER, row_set='hivemind-val2', rows=[0])],
                   {'hivemind-val2': [dict(case=dict(id=I110), controlled_count=8)], B.DEV: [{}] * 70}, 'hivemind-9')
    with pytest.raises(SystemExit, match='never a code check'):
        K.run(CF.ROW_SET, [0], [CF.DRIVER], tmp_path / 'check')
    assert not (tmp_path / 'check').exists()

    monkeypatch.setattr(B, 'OUT_ROOT', tmp_path)

    def step(name, row_set, finished=True):
        out = tmp_path / name
        out.mkdir()
        (out / 'resolved-config.json').write_text(json.dumps(dict(blocks=[dict(row_set=row_set)])), encoding='utf-8')
        if finished:
            (out / 'results.jsonl').write_text('', encoding='utf-8')
    assert B.uses(CF.ROW_SET, 'tc') == [] and B.CONFIRM_USES == 1
    step('tc-01', CF.ROW_SET, finished=False)            # a step that has not run is not a use
    assert B.uses(CF.ROW_SET, 'tc') == []
    step('tc-02', CF.ROW_SET)
    step('d3-01', 'hivemind-val2')
    assert B.uses(CF.ROW_SET, 'tc') == ['tc-02'] and B.uses(CF.ROW_SET, 'tc', 'tc-02') == []
    assert B.fresh_uses() == ['d3-01']                   # the fresh rows' own count is not disturbed
    with pytest.raises(ValueError, match='not run again'):
        B.resolve('tc-03', [dict(driver=CF.DRIVER, row_set=CF.ROW_SET, rows='0')])


def test_the_step_is_both_drivers_on_every_row_with_the_long_rows_first():
    assert CF.blocks() == ['rule:hivemind-v05@hivemind-confirm-i110@20-39',
                           'rule:hivemind-v05-30s@hivemind-confirm-i110@20-39',
                           'rule:hivemind-v05@hivemind-confirm-i110@0-19',
                           'rule:hivemind-v05-30s@hivemind-confirm-i110@0-19']
    built = B._built_rows()
    tasks, _ = B.tasks_of([B.parse_block(b) for b in CF.blocks()], built, 'hivemind-9')
    mine = [t for t in tasks if t['row_set'] == CF.ROW_SET]
    assert len(mine) == 80 and len(tasks) == 81          # and the benchmark's own expert v12 row
    assert {(t['driver'], t['row']) for t in mine} == {(d, r) for d in (CF.BASELINE, CF.DRIVER) for r in range(40)}
    assert all(built[CF.ROW_SET][t['row']]['controlled_count'] == 16 for t in mine[:40])
    assert len({built[t['row_set']][t['row']]['horizon_steps'] for t in tasks}) == 1           # so this order is kept
    text = CF.__doc__
    for line in ('fixed before the step was run', 'They run once', 'exact two-sided sign test',
                 'no collision, no more emergency braking, no more cut-ins', 'p < 0.05',
                 'at least 6 better with none worse, 8 with one worse, or 10 with two worse',
                 'must give v05\'s exact trace', 'the comparison is void', 'What to expect, written beforehand'):
        assert line in text


def test_the_bar_is_six_better_with_none_worse():
    assert CF.ALPHA == .05
    for better, worse, met in ((6, 0, True), (5, 0, False), (8, 1, True), (7, 1, False), (10, 2, True), (9, 2, False),
                               (12, 0, True), (2, 0, False), (0, 6, False)):
        assert (better > worse and P2.sign_test(better, worse) < CF.ALPHA) is met


def found(better, worse, events=None, baseline=None, patterns=20):
    return dict(patterns=dict(patterns=patterns, better=[['i110', 7405001 + i] for i in range(better)],
                              worse=[['i110', 7405020 - i] for i in range(worse)],
                              sign_test_p=round(P2.sign_test(better, worse), 4)),
                events=dict(QUIET, **(events or {})), baseline_events=dict(QUIET, **(baseline or {})))


def test_the_rule_reads_confirmed_not_confirmed_harmful_or_void():
    same, files = dict(different=[]), dict(different=[])
    v = CF.verdict(found(6, 0), same, files)
    assert v['reading'] == 'confirmed' and v['confirmed'] and v['better'] == 6 and v['worse'] == 0
    assert v['sign_test_p'] == 0.0312 and v['patterns'] == 20
    assert CF.verdict(found(5, 0), same, files)['reading'] == 'not confirmed'
    assert CF.verdict(found(9, 2), same, files)['reading'] == 'not confirmed'
    assert CF.verdict(found(0, 0), same, files)['reading'] == 'not confirmed'
    assert CF.verdict(found(1, 8), same, files)['reading'] == 'harmful'
    assert CF.verdict(found(1, 7), same, files)['reading'] == 'not confirmed'      # p = 0.07: the same bar both ways
    # a safety count above v05's keeps a better driver from being confirmed
    for events in (dict(collisions=1), dict(emergencies=1), dict(controlled_emergencies=1), dict(cut_ins=1)):
        worse = CF.verdict(found(8, 0, events=events), same, files)
        assert worse['reading'] == 'not confirmed' and worse['more_better_than_worse']
    assert CF.verdict(found(8, 0, events=dict(cut_ins=2), baseline=dict(cut_ins=2)), same, files)['confirmed']
    assert CF.verdict(found(8, 0, events=dict(collisions=1), baseline=dict(collisions=1)), same,
                      files)['no_collision'] is False                                # a collision is never level
    assert CF.verdict(found(8, 0), dict(different=[['hivemind-confirm-i110', 3]]), files)['reading'] == 'void'
    assert CF.verdict(found(8, 0), same, dict(different=['traffic/hivemind_driver.py']))['reading'] == 'void'


def row(passes, seed, share=16, timed_out=0, trace='t', on_road=400., merged=30., cars=None, failures=None):
    tally = dict(calls=2, confirmed=1, done=1 - timed_out, declined=1, timed_out=timed_out, cancelled=0,
                 helper_cannot=0, silent=0, not_worth=0, open=0)
    moved = dict(agent_0=dict(merge_completed_t=merged, last_t=40., below_5_s=1.),
                 agent_1=dict(merge_completed_t=None, last_t=50., below_5_s=0.))
    case = I110 if share == 8 else f'{I110}-16of16'
    return dict(gates=dict(option_1=passes, recorded=passes), events=dict(QUIET), movement=moved, ramp={},
                failures=dict(option_1=[] if passes else list(failures or ['rolling_merge_quality'])),
                failing_cars=cars or {}, cooperation={}, on_road_all_s=on_road, on_road_ours_s=on_road, trips=[16, 16],
                trace_sha=trace, case=case, seed=seed, share=share, road='i110',
                hivemind=dict(tally=tally, calls=[dict(outcome='timed_out' if timed_out else 'done', seconds=15.1)],
                              who_pays=dict(helper_lost_s=0., behind_lost_s=0., background_lost_s=0.)))


def rows_of(v05, new):
    return {(d, CF.ROW_SET, n): r for d, items in ((CF.BASELINE, v05), (CF.DRIVER, new)) for n, r in enumerate(items)}


SLOW = dict(agent_0=dict(speed_match=.82, neighbor_below_3=0))
HARD = dict(agent_0=dict(speed_match=1., neighbor_below_3=4))


def test_a_failing_row_is_named_by_its_kind_and_counted_fixed_or_broken():
    assert CF.kind(row(False, 1, cars=SLOW)) == 'speed match'
    assert CF.kind(row(False, 1, cars=HARD)) == 'a neighbour braking hard'
    assert CF.kind(row(False, 1, cars=dict(a=dict(speed_match=.5, neighbor_below_3=2)))) \
        == 'speed match and a neighbour braking hard'
    assert CF.kind(row(False, 1, failures=['stable_merge', 'raw_request_jerk'])) == 'stable_merge / raw_request_jerk'
    v05 = [row(False, 1, cars=SLOW, timed_out=1), row(False, 2, cars=HARD, timed_out=1), row(True, 3, timed_out=1),
           row(True, 4)]
    new = [row(True, 1, trace='a'), row(False, 2, cars=HARD, trace='b'), row(False, 3, cars=SLOW, trace='c'),
           row(True, 4)]
    rows = rows_of(v05, new)
    f = CF.failing(CF.pick(rows, CF.DRIVER), CF.pick(rows, CF.BASELINE))
    assert f['baseline_failing'] == 2 and f['baseline_passing'] == 2
    assert f['fixed'] == [dict(row=0, was='speed match')]
    assert f['still'] == [dict(row=1, was='a neighbour braking hard', now='a neighbour braking hard')]
    assert f['broken'] == [dict(row=2, now='speed match')]
    assert f['by_kind'] == {'speed match': dict(rows=1, fixed=1), 'a neighbour braking hard': dict(rows=1, fixed=0)}
    table = CF.table(CF.pick(rows, CF.DRIVER), CF.pick(rows, CF.BASELINE))
    assert table[0] == dict(row=0, seed=1, share=16, v05=False, v05_30s=True, v05_timed_out=1, timed_out=0,
                            as_v05=False, on_road_s=0., v05_kind='speed match', kind=None)
    assert table[3]['as_v05'] is True and table[2]['kind'] == 'speed match'


def test_the_driver_files_must_be_the_ones_v05_was_last_checked_with(tmp_path, monkeypatch):
    monkeypatch.setattr(B, 'CONFIG_DIR', tmp_path)
    then = {p: f'digest of {p}' for p in B.SOURCES}
    now = dict(then, **{p: 'changed for this step' for p in CF.CHANGED})
    R.write_slim(B.config_path('tl-01'), dict(sources=then, batches=[]))
    R.write_slim(B.config_path('tc-01'), dict(sources=now, batches=[]))
    files = CF.driver_files('tc-01')
    assert files['different'] == [] and files['compared'] == len(B.SOURCES) - 3 and files['earlier'] == 'tl-01'
    assert set(CF.CHANGED) < set(B.SOURCES) and 'traffic/hivemind_driver.py' not in CF.CHANGED
    R.write_slim(B.config_path('tc-01'), dict(sources=dict(now, **{'traffic/hivemind_driver.py': 'other'}), batches=[]))
    assert CF.driver_files('tc-01')['different'] == ['traffic/hivemind_driver.py']


def test_the_report_text_says_the_rule_first():
    v05 = [row(False, s, cars=SLOW, timed_out=1) for s in range(1, 7)] + [row(True, 7), row(True, 7, share=8)]
    new = [row(True, s, trace=f'n{s}', merged=26., on_road=398.) for s in range(1, 7)] + [row(True, 7),
                                                                                         row(True, 7, share=8)]
    rows = rows_of(v05, new)
    compared = P2.compare(rows, CF.DRIVER)
    mine, base = CF.pick(rows, CF.DRIVER), CF.pick(rows, CF.BASELINE)
    same, files = T.unchanged(mine, base), dict(earlier='tl-01', compared=21, different=[])
    part = lambda f: {k: f[k] for k in ('gates', 'baseline_gates', 'events', 'baseline_events', 'on_road')}   # noqa: E731
    added = dict(step='tc-01', rows=len(mine), code_check=same, driver_files=files,
                 verdict=CF.verdict(compared, same, files), patterns=compared['patterns'], all=part(compared),
                 by_share={s: part(p) for s, p in compared['by_share'].items()},
                 calls={CF.BASELINE: T.calls(base), CF.DRIVER: T.calls(mine)}, merges=T.merges(mine, base),
                 late=T.late(mine, base), failing=CF.failing(mine, base), table=CF.table(mine, base))
    text = CF.markdown(added)
    assert '**Confirmed.** Better in 6 of the 7 patterns and worse in 0; exact two-sided sign test p = 0.0312' in text
    assert 'no collision: yes; no more emergency braking: yes; no more cut ins: yes' in text
    assert 'On the 2 rows where no call of v05\'s timed out, the new driver gave v05\'s exact trace on 2' in text
    assert 'Of the 21 pinned files that decide how the drivers drive, 0 differ from step tl-01\'s.' in text
    assert '**All rows:** rows passing 8 of 8 (v05 2)' in text and '**8 of 16 ours:** rows passing 1 of 1 (v05 1)' in text
    assert 'v05 fails 6 of the 8 rows and passes 2.' in text and 'By kind: speed match: 6 rows, 6 fixed.' in text
    assert 'Passing rows it breaks (0): none.' in text
    assert '| 0 | 1 | 16 | fail | pass | 1 | 0 | no | -2.0 s | speed match |  |' in text
    void = CF.markdown(dict(added, verdict=dict(added['verdict'], reading='void')))
    assert '**Void:** a code check failed.' in void
