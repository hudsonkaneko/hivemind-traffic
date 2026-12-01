"""Hive-mind plan v02, Phase 3: the fresh validation rows, their guards, and the phase's comparison."""
import json

import pytest

from experiments import hivemind_benchmark as B
from experiments import hivemind_check as K
from experiments import hivemind_phase2 as P2
from experiments import hivemind_phase3 as P3
from traffic import hivemind_scenarios as S

QUIET = dict(collisions=0, emergencies=0, controlled_emergencies=0, cut_ins=0, stops=0, free_road_stops=0,
             override_episodes=0)


def test_the_fresh_rows_are_ten_scenarios_at_ten_seeds_nobody_has_used():
    built = B._built_rows()
    rows = built[P3.ROW_SET]
    assert len(rows) == 100 and not any(r.get('hivemind') for r in rows)
    assert sorted({r['seed'] for r in rows}) == list(range(7403001, 7403011))
    scenarios = {r['scenario'] for r in rows}
    assert len(scenarios) == 10 and all(sum(r['scenario'] == s for r in rows) == 10 for s in scenarios)
    assert len({P2.pattern(dict(case=r['case']['id'], seed=r['seed'])) for r in rows}) == 30
    others = {r['seed'] for name in ('hivemind-p1', 'hivemind-train', 'hivemind-val', 'hivemind-held-out')
              for r in built[name]}
    assert not others & {r['seed'] for r in rows}        # no seed is shared with a set a driver has seen
    assert all(7400001 <= r['seed'] <= 7499999 for r in rows)                  # inside this track's reserved seeds
    assert P3.ROW_SET == S.VAL2_SET and P3.ROW_SET in S.ROW_SETS


def test_the_fresh_rows_run_in_phase_three_only_and_never_as_a_code_check(tmp_path):
    assert B.phase_of('d3-01') == 'hivemind-7' and B.ALLOWANCE['hivemind-7'] == dict(decisions=1_089_000, seconds=600.)
    words = B.AUTHORIZATIONS['hivemind-7']
    assert '"Yes, start Phase 3"' in words and 'December 1, 2026' in words and 'at most twice' in words
    block = [dict(driver=P3.FIRST, row_set=P3.ROW_SET, rows=[0])]
    built = {P3.ROW_SET: [dict(case=dict(id='la-nb-pasadena'), controlled_count=16)], B.DEV: [{}] * 70}
    for phase in ('hivemind-6', 'hivemind-2', 'hivemind-4'):
        with pytest.raises(ValueError, match='Phase 3'):
            B.tasks_of(block, built, phase)
    tasks, _ = B.tasks_of(block, built, 'hivemind-7')
    assert tasks[0] == dict(row_set=P3.ROW_SET, row=0, driver=P3.FIRST)
    with pytest.raises(SystemExit, match='never a code check'):
        K.run(P3.ROW_SET, [0], [P3.FIRST], tmp_path / 'check')
    assert not (tmp_path / 'check').exists()


def test_the_fresh_rows_are_used_at_most_twice(tmp_path, monkeypatch):
    monkeypatch.setattr(B, 'OUT_ROOT', tmp_path)
    assert B.fresh_uses() == []

    def step(name, row_set, finished=True):
        out = tmp_path / name
        out.mkdir()
        (out / 'resolved-config.json').write_text(json.dumps(dict(blocks=[dict(row_set=row_set)])), encoding='utf-8')
        if finished:
            (out / 'results.jsonl').write_text('', encoding='utf-8')
    step('d3-01', P3.ROW_SET)
    step('d3-02', 'hivemind-val')                        # a Phase 3 step on other rows is not a use
    step('d3-03', P3.ROW_SET, finished=False)            # nor is one that has not run
    assert B.fresh_uses() == ['d3-01'] and B.fresh_uses('d3-01') == []
    step('d3-04', P3.ROW_SET)
    assert B.fresh_uses('d3-05') == ['d3-01', 'd3-04'] and B.VAL2_USES == 2
    with pytest.raises(ValueError, match='not run again'):
        B.resolve('d3-05', [dict(driver=P3.FIRST, row_set=P3.ROW_SET, rows='0')])


def test_the_step_is_three_drivers_on_every_fresh_row_and_a_code_check():
    assert P3.DRIVERS == ('rule:hivemind-v05', 'rule:hivemind-v06-first', 'rule:hivemind-v06-near')
    assert P3.blocks() == ['rule:hivemind-v05@hivemind-val2@all', 'rule:hivemind-v06-first@hivemind-val2@all',
                           'rule:hivemind-v06-near@hivemind-val2@all', 'rule:hivemind-v05@hivemind-val@2,8,56']
    from experiments import hivemind_pool as HP
    assert all(d in HP.DRIVERS for d in P3.DRIVERS)
    text = P3.__doc__
    for line in ('later ramp cars move better', 'no collision', 'no more emergency braking and no more cut-ins',
                 'no fewer patterns pass', 'no more seconds on the road', 'used at most twice',
                 'not for a second try at the\nsame driver'):
        assert line in text


def row(passes, seed, on_road, share=16, case='la-nb-pasadena-16of16'):
    ramp = dict(agent_0=dict(later=False, crawl_s=1., done=0, entry_m_s=9., bonded_s=0.),
                agent_1=dict(later=True, crawl_s=2., done=0, entry_m_s=8., bonded_s=0.))
    moved = dict(agent_0=dict(merge_completed_t=20., last_t=40.), agent_1=dict(merge_completed_t=30., last_t=45.))
    return dict(gates=dict(option_1=passes, recorded=passes), events=dict(QUIET), movement=moved, ramp=ramp,
                cooperation={}, on_road_all_s=on_road, on_road_ours_s=on_road, trips=[16, 16], hivemind=None,
                trace_sha=f'{passes}{on_road}', case=case, seed=seed, share=share, road=P2.road(case))


def test_the_two_drivers_are_set_against_each_other_on_the_fresh_rows_only():
    rows = {(P3.FIRST, P3.ROW_SET, 0): row(True, 1, 400.), (P3.NEAR, P3.ROW_SET, 0): row(False, 1, 410.),
            (P3.FIRST, P3.ROW_SET, 1): row(False, 2, 400.), (P3.NEAR, P3.ROW_SET, 1): row(False, 2, 395.),
            (P3.FIRST, P3.CHECK_SET, 2): row(True, 3, 1.), (P3.NEAR, P3.CHECK_SET, 2): row(False, 3, 99.)}
    assert set(P3.fresh(rows)) == {k for k in rows if k[1] == P3.ROW_SET}
    h = P3.head_to_head(rows)
    assert h['driver'] == P3.FIRST and h['baseline'] == P3.NEAR and h['rows'] == 2
    assert h['gates']['option_1'] == 1 and h['baseline_gates']['option_1'] == 0
    assert h['patterns']['better'] == [['pasadena', 1]] and h['patterns']['worse'] == []
    assert h['on_road']['all_s'] == -5.                  # 10 s fewer on one row, 5 s more on the other
