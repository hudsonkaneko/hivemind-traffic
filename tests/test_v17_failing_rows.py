"""Decision v17-13: the study rows outside the merge cases that expert v11 still fails, with passing on the right
allowed (experiments/v17_failing_rows.py). No simulation: the step's constants, its tasks and its pins."""
from experiments import v16_benchmark as B
from experiments import v16_pool as V
from experiments import v17_failing_rows as F
from experiments import v17_overtake_right as O


def test_the_rows_are_study_rows_outside_the_merge_cases():
    assert F.ROWS == (142, 167, 211, 324, 335, 419) and len(set(F.ROWS)) == 6
    assert all(r % 14 not in F.MERGE_CASES and 0 <= r < 420 for r in F.ROWS)
    assert F.MERGE_CASES == (0, 4, 6, 7, 8, 9, 10, 11)
    assert sorted(r % 14 for r in F.ROWS) == [1, 2, 2, 13, 13, 13]


def test_tasks_are_expert_v11_on_the_rows_and_the_parity_row_last():
    batch = F.tasks()
    assert [t['row'] for t in batch[:-1]] == list(F.ROWS) and len(batch) == 7
    assert all(t['driver'] == V.V11 and t['row_set'] == F.ROW_SET for t in batch[:-1])
    assert batch[-1] == dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3',
                             background='idm')


def test_the_step_has_its_own_phase_the_adopted_background_and_the_users_raise():
    assert F.PHASE == 'v17-13' and F.PHASE not in O.PHASES.values()
    assert F.BACKGROUND == O.BACKGROUND == 'idm-overtake-right'
    assert F.RAISE_S == 15. and B.STUDY_RAISE_S == 800. + 300. + 50. + 571. + 5.5 + F.RAISE_S + 571.7
    assert 'Yes, raise 15 s' in F.AUTHORIZATION and 'try running other simulations that were failing now' in F.AUTHORIZATION
    assert 'experiments/v17_failing_rows.py' in F.SOURCES and set(O.SOURCES) <= set(F.SOURCES)


def test_the_failing_set_comes_from_the_graded_study_rows():
    graded = {(V.V11, r): dict(passed=r != 142) for r in (142, 143, 8, 2)}
    graded[(V.V11, 8)] = dict(passed=False)          # row 8 is a merge case: not counted
    graded[('rule:expert-v3', 2)] = dict(passed=False)   # another driver: not counted
    assert F.failing_rows(graded) == [142]
