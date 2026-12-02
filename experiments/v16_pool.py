"""The v15 worker pool (experiments/v15_pool.py, unchanged) with plan v16's additions: experts v5-v8 as rule drivers
and v16's development and held-out row sets.

- **'rule:expert-v5'** (traffic/v16_rule_expert_v5.py), **'rule:expert-v6'** (traffic/v16_rule_expert_v6.py, added
  after dev-b-01, rejected after dev-02), **'rule:expert-v7'** (traffic/v16_rule_expert_v7.py, added after dev-02,
  rejected after dev-03), **'rule:expert-v8'** (traffic/v16_rule_expert_v8.py) and **'rule:expert-v9'**
  (traffic/v16_rule_expert_v9.py: v7's gap selection with v8's decide; both added after the held-out check) and
  **'rule:expert-v10'** (traffic/v16_rule_expert_v10.py: v9 with a shorter merge time gap, added after dev-c-01) and
  **'rule:expert-v11'** (traffic/v16_rule_expert_v11.py: v10 without its smaller bound margin, added after dev-c-02)
  and **'rule:expert-v12'** (traffic/v16_rule_expert_v12.py: v11 with an earlier passing lane change on passing
  tasks, added after held-out-6) and **'rule:expert-v13'** (traffic/v16_rule_expert_v13.py: v12 with a timed
  slow-down and run-up while a ramp car waits at a yield entry, added after held-out-7 and the user's "Driver fix
  first") and **'rule:expert-v14'** (traffic/v16_rule_expert_v14.py: v11 with a lane mode on plan v16's
  acceleration-lane roads, v11 unchanged elsewhere; step A2b, decision v16-15, "Yes, make it fair") drive through
  the pool exactly as v15's rule drivers do (validate only).
- **'v16-held-out'**: the 14 benchmark cases (traffic/v15_benchmark.cases) at 3 seeds never used before
  (HELD_OUT_SEEDS), ordered as v15's rows are (row 14 * k + c is case c at the k-th seed). The user's goal of
  November 28, 2026 ("using test benchmarks, keep going until the vehicle can pass atleast 90%") is checked on them
  once, for the final driver (experiments/v16_benchmark.py refuses a second run). v15's held-out rows stay reserved
  and are never re-run.
- **'v16-development-b'** (added after development step dev-01): the same 14 cases at 3 more seeds never used before
  (DEV_B_SEEDS), ordered the same way. A second development set, so a driver is judged on 112 development rows rather
  than tuned to 70; it is run as often as development needs and is not held out.
- **'v16-development-c'** (added after the held-out check failed, 32 of 42, on November 28, 2026): the 42 spent
  'v16-held-out' rows (the same seeds, HELD_OUT_SEEDS, so the same rows), now a third development set. They are no
  longer held out: expert v5's record there is the held-out run itself.
- **'v16-held-out-2'**: the same 14 cases at 3 seeds never used before (HELD_OUT_2_SEEDS), ordered the same way: a
  fresh held-out set for a second, disclosed check of a final driver, once (experiments/v16_benchmark.py refuses a
  second run). It ran once (expert v9, 37 of 42).
- **'v16-development-d'** (added after held-out-2, with the user's approval of a development raise, "Yes, raise it", November 28, 2026):
  the 42 spent 'v16-held-out-2' rows (HELD_OUT_2_SEEDS), a fourth development set. Expert v9's record there is the
  held-out-2 run itself.
- **'v16-held-out-3'**: the same 14 cases at 3 seeds never used before (HELD_OUT_3_SEEDS), ordered the same way: a
  fresh held-out set for a third, disclosed check of the best kept driver, once. It ran once (expert v11, 38 of 42).
- **'v16-held-out-4'** (added after held-out-3, with the user's answer "Run 210 fresh rows (Recommended)", November 28, 2026): the same 14 cases at
  15 seeds never used before (HELD_OUT_4_SEEDS), ordered the same way (row 14 * k + c): 210 rows, a larger fresh
  held-out set that narrows the uncertainty of a 42-row check, run once. It ran once (expert v11, 186 of 210).
- **'v16-study'** (added after held-out-4, with the user's request "raise budget to get more data to study", November 28, 2026): the same 14 cases at 30
  seeds never used before (STUDY_SEEDS), ordered the same way: 420 rows of data to study where the drivers fail. Not
  held out: it can be run and studied as often as development needs.
- **'v16-held-out-5'** (added after the study, with the user's approval "Yes, fix the gate", November 28, 2026): the same 14 cases at
  15 seeds never used before (HELD_OUT_5_SEEDS), ordered the same way: 210 rows, a fifth, disclosed held-out check,
  run once, graded with plan v16's added gate rule (experiments/v16_regrade.py) beside v15's rules alone. It ran
  once (expert v11, 184 of 210; 181 under v15's rules alone).
- **'v16-held-out-6'** (added after held-out-5, with the user's answer to plan v16's decision v16-7, "Option 1: widen, run", November 28, 2026):
  the same 14 cases at 15 seeds never used before (HELD_OUT_6_SEEDS), ordered the same way: 210 rows, a sixth,
  disclosed held-out check, run once, graded with decision v16-7 option 1 (experiments/v16_regrade.py: the
  queued-rear rule at up to 5 m/s and the Adams unreachable-pass waiver) beside v15's rules alone and the approved
  rule alone. It ran once (expert v11: 188 of 210 under option 1, 187 with the approved rule alone, 181 under
  v15's rules alone).
- **'v16-held-out-7'** (added after held-out-6, with the user's answer to plan v16's decision v16-8, "just do
  what you think", November 28, 2026, on which Claude chose option 1): the same 14 cases at 15 seeds never used
  before (HELD_OUT_7_SEEDS), ordered the same way: 210 rows, a seventh, disclosed held-out check, run once, graded as
  held-out-6 is (decision v16-7 option 1) beside v15's rules alone and the approved rule alone.
- **'v16-study-accel'** (added with the acceleration-lane roads, plan v16's decision v16-11, "Yes, start A0-A2",
  November 30, 2026): the 420 'v16-study' rows with the six LA cases (c = 8-13) moved onto the acceleration-lane roads
  (traffic/v16_accel_lane.py: only the case's id, network, checksum and road notes change), so row 14 * k + c is the
  same case and seed as in 'v16-study' and the road is the only difference. Rows with c = 0-7 are the 'v16-study' rows
  themselves (those roads have no acceleration lane). Results here are a separate series, never pooled with today's
  roads.
- **'v16-study-accel-b'** (added with plan v16's decision v16-15, "Yes, make it fair", November 30, 2026, step A2b):
  the 'v16-study-accel' rows with every car of an LA case starting at its world start point on today's road
  (traffic/v16_accel_lane.write_same_start: today's traffic, written by the environment's own writer on today's
  road, each start moved onto the new road's lane of the same kind). A2 found that 'v16-study-accel' starts some
  mainline cars 15-62 m away from their start on today's road in 11 of the 60 LA-merge rows, and every ramp car 1.84
  or 1.93 m further along the ramp. Row 14 * k + c is the same case and seed again; results are a separate series.

- **'branch:v12/...'** (plan v17 Phase B, decision v17-1, "Yes, start A-C", December 2, 2026): the ceiling search's
  branch driver (experiments/v17_branch.py): expert v12, with one car's drive replaced by a candidate from its branch
  time. The id names the subject, the candidate and, for candidate 7, the branch time ('branch:v12/agent_0:c3',
  'branch:v12/agent_0:c7:t0.1'); 'branch:v12/none' never branches. RULE_DRIVERS takes these ids (`_Drivers`).

Importing this module patches the pool module in this process (`install`). Workers start through this module's
`_worker_main`, so a spawned worker imports this module, and so the patch, before it takes a task. Nothing in
experiments/v15_pool.py changes, and without this import the pool behaves exactly as before.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_pool as P                    # noqa: E402

V5 = 'rule:expert-v5'
V6 = 'rule:expert-v6'
V7 = 'rule:expert-v7'
V8 = 'rule:expert-v8'
V9 = 'rule:expert-v9'
V10 = 'rule:expert-v10'
V11 = 'rule:expert-v11'
V12 = 'rule:expert-v12'
V13 = 'rule:expert-v13'
V14 = 'rule:expert-v14'
DRIVERS = (V5, V6, V7, V8, V9, V10, V11, V12, V13, V14)
BRANCH_PREFIX = 'branch:v12/'                 # plan v17's ceiling search (experiments/v17_branch.PREFIX)
HELD_OUT_ROW_SET = 'v16-held-out'
# Disjoint from the v15 development seeds (6,952,001-6,952,005), the v15 held-out seeds (6,953,001-6,953,003), the v14
# diagnosis seeds (6,951,001-6,951,011), the v02 held-out rows (8,500,000-8,500,005) and the training seeds (9,100,000
# and up); chosen on November 28, 2026 before any v16 run, never run before.
HELD_OUT_SEEDS = (6954001, 6954002, 6954003)
DEV_B_ROW_SET = 'v16-development-b'
# Disjoint from every set above and from HELD_OUT_SEEDS; chosen on November 28, 2026 after dev-01, before any run on them.
DEV_B_SEEDS = (6955001, 6955002, 6955003)
DEV_C_ROW_SET = 'v16-development-c'
DEV_C_SEEDS = HELD_OUT_SEEDS                 # the spent held-out rows, re-used for development (disclosed)
HELD_OUT_2_ROW_SET = 'v16-held-out-2'
# Disjoint from every seed above; chosen on November 28, 2026 after the held-out check, before any run on them.
HELD_OUT_2_SEEDS = (6956001, 6956002, 6956003)
DEV_D_ROW_SET = 'v16-development-d'
DEV_D_SEEDS = HELD_OUT_2_SEEDS               # the spent second held-out rows, re-used for development (disclosed)
HELD_OUT_3_ROW_SET = 'v16-held-out-3'
# Disjoint from every seed above (no tracked file or ledger entry holds them); chosen on November 28, 2026 after
# held-out-2, before any run on them.
HELD_OUT_3_SEEDS = (6957001, 6957002, 6957003)
HELD_OUT_4_ROW_SET = 'v16-held-out-4'
# Disjoint from every seed above (no tracked file on this branch, main or the Codex branches, and no ledger entry,
# holds them); chosen on November 28, 2026 after held-out-3, before any run on them.
HELD_OUT_4_SEEDS = tuple(range(6958001, 6958016))
STUDY_ROW_SET = 'v16-study'
# Disjoint from every seed above (no tracked file on this branch, main or the Codex branches holds them); chosen on
# November 28, 2026 after held-out-4, before any run on them.
STUDY_SEEDS = tuple(range(6959001, 6959031))
HELD_OUT_5_ROW_SET = 'v16-held-out-5'
# Disjoint from every seed above (no tracked file on this branch, main or the Codex branches, and no ledger entry,
# holds them); chosen on November 28, 2026 after the study, before any run on them.
HELD_OUT_5_SEEDS = tuple(range(6960001, 6960016))
HELD_OUT_6_ROW_SET = 'v16-held-out-6'
# Disjoint from every seed above (no tracked file on this branch, main or the Codex branches, and no ledger entry,
# holds them); chosen on November 28, 2026 after held-out-5, before any run on them.
HELD_OUT_6_SEEDS = tuple(range(6961001, 6961016))
HELD_OUT_7_ROW_SET = 'v16-held-out-7'
# Disjoint from every seed above (no tracked file on this branch, main or the Codex branches, and no ledger entry,
# holds them); chosen on November 28, 2026 after held-out-6, before any run on them.
HELD_OUT_7_SEEDS = tuple(range(6962001, 6962016))
STUDY_ACCEL_ROW_SET = 'v16-study-accel'       # the study seeds, LA cases on the acceleration-lane roads
STUDY_ACCEL_B_ROW_SET = 'v16-study-accel-b'   # the same, every car starting where it does on today's road

_ORIGINAL = dict(row_set=P._row_set, driver=P._driver, worker_main=P._worker_main, worker_setup=P._worker_setup)


def held_out_rows(cfg):
    """The 42 v16 held-out rows: v15's 14 cases with only the seed changed."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_SEEDS)


def dev_b_rows(cfg):
    """The 42 rows of the second development set: v15's 14 cases with only the seed changed."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), DEV_B_SEEDS)


def dev_c_rows(cfg):
    """The 42 rows of the third development set: the spent v16 held-out rows (the same seeds)."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), DEV_C_SEEDS)


def held_out_2_rows(cfg):
    """The 42 rows of the second held-out set: v15's 14 cases with only the seed changed."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_2_SEEDS)


def dev_d_rows(cfg):
    """The 42 rows of the fourth development set: the spent second held-out rows (the same seeds)."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), DEV_D_SEEDS)


def held_out_3_rows(cfg):
    """The 42 rows of the third held-out set: v15's 14 cases with only the seed changed."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_3_SEEDS)


def held_out_4_rows(cfg):
    """The 210 rows of the fourth held-out set: v15's 14 cases at 15 new seeds."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_4_SEEDS)


def study_rows(cfg):
    """The 420 rows of the study set: v15's 14 cases at 30 new seeds."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), STUDY_SEEDS)


def held_out_5_rows(cfg):
    """The 210 rows of the fifth held-out set: v15's 14 cases at 15 new seeds."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_5_SEEDS)


def held_out_6_rows(cfg):
    """The 210 rows of the sixth held-out set: v15's 14 cases at 15 new seeds."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_6_SEEDS)


def held_out_7_rows(cfg):
    """The 210 rows of the seventh held-out set: v15's 14 cases at 15 new seeds."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_7_SEEDS)


def study_accel_rows(cfg):
    """The 420 study rows with the six LA cases on the acceleration-lane roads (row 14 * k + c as in 'v16-study')."""
    from traffic import v16_accel_lane
    return v16_accel_lane.on_accel_roads(study_rows(cfg))


def study_accel_b_rows(cfg):
    """'v16-study-accel' with every car of an LA case starting at its world start point on today's road."""
    from traffic import v16_accel_lane
    return v16_accel_lane.on_accel_roads(study_rows(cfg), same_start=True)


def _same_start_env_for(env_for):
    """The runner's env_for, with a row whose case names `start_points` writing its demand through
    traffic/v16_accel_lane.write_same_start. Every other row's environment is unchanged."""
    def wrapped(cfg, row, *args, **kwargs):
        env = env_for(cfg, row, *args, **kwargs)
        start_points = (row.get('case') or {}).get('start_points')
        if start_points:
            from traffic import v16_accel_lane
            write = env._write_demand

            def write_same_start(path, seed):
                return v16_accel_lane.write_same_start(env, write, path, seed, start_points)
            env._write_demand = write_same_start
        return env
    wrapped.same_start = True
    return wrapped


def _worker_setup(*args, **kwargs):
    """The pool's worker setup, then the same-start wrapper around the runner's env_for (once)."""
    result = _ORIGINAL['worker_setup'](*args, **kwargs)
    base = P._W['base']
    if not getattr(base.env_for, 'same_start', False):
        base.env_for = _same_start_env_for(base.env_for)
    return result


def _row_set(cfg, name):
    if name == HELD_OUT_ROW_SET:
        return held_out_rows(cfg)
    if name == DEV_B_ROW_SET:
        return dev_b_rows(cfg)
    if name == DEV_C_ROW_SET:
        return dev_c_rows(cfg)
    if name == HELD_OUT_2_ROW_SET:
        return held_out_2_rows(cfg)
    if name == DEV_D_ROW_SET:
        return dev_d_rows(cfg)
    if name == HELD_OUT_3_ROW_SET:
        return held_out_3_rows(cfg)
    if name == HELD_OUT_4_ROW_SET:
        return held_out_4_rows(cfg)
    if name == STUDY_ROW_SET:
        return study_rows(cfg)
    if name == HELD_OUT_5_ROW_SET:
        return held_out_5_rows(cfg)
    if name == HELD_OUT_6_ROW_SET:
        return held_out_6_rows(cfg)
    if name == HELD_OUT_7_ROW_SET:
        return held_out_7_rows(cfg)
    if name == STUDY_ACCEL_ROW_SET:
        return study_accel_rows(cfg)
    if name == STUDY_ACCEL_B_ROW_SET:
        return study_accel_b_rows(cfg)
    return _ORIGINAL['row_set'](cfg, name)


class _Drivers(tuple):
    """The pool's RULE_DRIVERS, also taking plan v17's branch driver ids (experiments/v17_branch.parse)."""

    def __contains__(self, driver):
        if tuple.__contains__(self, driver):
            return True
        if isinstance(driver, str) and driver.startswith(BRANCH_PREFIX):
            from experiments import v17_branch
            v17_branch.parse(driver)                  # a bad id raises here
            return True
        return False


def _driver(driver, task=None, key=None):
    if isinstance(driver, str) and driver.startswith(BRANCH_PREFIX):
        from experiments import v17_branch
        case = P._W['rows'][task.row_set][task.row]['case']['id'] if task is not None else None
        return v17_branch.BranchDriver(lambda: P._W.get('env'), driver, case)
    if driver == V5:
        from traffic import v16_rule_expert_v5 as v5
        return v5.RuleExpert(lambda: P._W.get('env'))
    if driver == V6:
        from traffic import v16_rule_expert_v6 as v6
        return v6.RuleExpert(lambda: P._W.get('env'))
    if driver == V7:
        from traffic import v16_rule_expert_v7 as v7
        return v7.RuleExpert(lambda: P._W.get('env'))
    if driver == V8:
        from traffic import v16_rule_expert_v8 as v8
        return v8.RuleExpert(lambda: P._W.get('env'))
    if driver == V9:
        from traffic import v16_rule_expert_v9 as v9
        return v9.RuleExpert(lambda: P._W.get('env'))
    if driver == V10:
        from traffic import v16_rule_expert_v10 as v10
        return v10.RuleExpert(lambda: P._W.get('env'))
    if driver == V11:
        from traffic import v16_rule_expert_v11 as v11
        return v11.RuleExpert(lambda: P._W.get('env'))
    if driver == V12:
        from traffic import v16_rule_expert_v12 as v12
        return v12.RuleExpert(lambda: P._W.get('env'))
    if driver == V13:
        from traffic import v16_rule_expert_v13 as v13
        return v13.RuleExpert(lambda: P._W.get('env'))
    if driver == V14:
        from traffic import v16_rule_expert_v14 as v14
        return v14.RuleExpert(lambda: P._W.get('env'))
    return _ORIGINAL['driver'](driver, task, key)


def _worker_main(*args, **kwargs):
    install()
    return _ORIGINAL['worker_main'](*args, **kwargs)


def install():
    """Register the v16 drivers and row set in the pool module (once per process)."""
    if getattr(P, '_v16_installed', False):
        return
    P.RULE_DRIVERS = _Drivers(tuple(P.RULE_DRIVERS) + DRIVERS)
    P.ROW_SETS = tuple(P.ROW_SETS) + (HELD_OUT_ROW_SET, DEV_B_ROW_SET, DEV_C_ROW_SET, HELD_OUT_2_ROW_SET,
                                       DEV_D_ROW_SET, HELD_OUT_3_ROW_SET, HELD_OUT_4_ROW_SET,
                                       STUDY_ROW_SET, HELD_OUT_5_ROW_SET, HELD_OUT_6_ROW_SET,
                                       HELD_OUT_7_ROW_SET, STUDY_ACCEL_ROW_SET, STUDY_ACCEL_B_ROW_SET)
    P._row_set, P._driver, P._worker_main, P._worker_setup = _row_set, _driver, _worker_main, _worker_setup
    P._v16_installed = True


install()
