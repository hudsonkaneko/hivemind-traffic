"""Plan v16 benchmark runs: a rule driver on the development rows (the iterations), or once on a 42-row held-out set.

The user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going until the
vehicle can pass atleast 90%". Read as: iterate on the development rows until the driver passes at least 63 of 70 under
the re-baselined gates (experiments/v15_regrade.py, rules every_merge, restart_at_stop_line, eligible_samples_only) with
no new safety event, then check it once on v16's held-out rows (experiments/v16_pool.HELD_OUT_SEEDS, never run before),
where 90% is 38 of 42. v15's held-out rows are never re-run.

That check ran once (step held-out, expert v5, November 28): 32 of 42, the goal not met. Its rows then became a third
development set ('v16-development-c', the same rows), and a second held-out set with seeds never used before
('v16-held-out-2', experiments/v16_pool.HELD_OUT_2_SEEDS) was chosen for a second check of a final driver, once, in its
own ledger phase 'v16-4'. That phase's cap is the part of phase v16-3's cap the first check did not use (no raise), and
the report says it is a second attempt.

The second check ran once (step held-out-2, expert v9): 37 of 42, the goal not met. With the user's approval
("Yes, raise it", November 28, 2026), phase v16-2's decision cap rose from 1,200,000 to 2,000,000 (its time cap and the study total
unchanged); held-out-2's rows became a fourth development set ('v16-development-d'), and a third held-out set with
seeds never used before ('v16-held-out-3', experiments/v16_pool.HELD_OUT_3_SEEDS) checks the best kept driver once,
in its own phase 'v16-5', whose cap is the part of phase v16-4's cap held-out-2 did not use.

The third check ran once (step held-out-3, expert v11): 38 of 42, at the bar by one row (95% interval 78-96%). With
the user's answer ("Run 210 fresh rows (Recommended)", November 28, 2026), a fourth, larger held-out set ('v16-held-out-4',
experiments/v16_pool.HELD_OUT_4_SEEDS: 15 new seeds, 210 rows) checks the same driver once, in its own phase
'v16-6', whose cap comes from the study's remaining time (the study total is not raised). 90% is 189 of 210.

The fourth check ran once (step held-out-4, expert v11): 186 of 210, the goal not met. With the user's request
("raise budget to get more data to study", November 28, 2026), the v16 study cap rose by STUDY_RAISE_S over round 24's
total, and a 420-row study set ('v16-study', experiments/v16_pool.STUDY_SEEDS, 30 new seeds; not held out) gives
data for finding where the drivers fail, in its own phase 'v16-7'.

The study (documentation/v16-study-failure-analysis.md) found that at Pasadena's yield entry the gate's road target
comes from a gap plan whose rear is a car queued behind us on our own approach (traffic/highway_flow_context's
merge_context takes the nearest car behind on any lane). With the user's approval ("Yes, fix the gate", November 28, 2026), a fifth
held-out set ('v16-held-out-5', experiments/v16_pool.HELD_OUT_5_SEEDS: 15 new seeds, 210 rows) checks a driver once,
in its own phase 'v16-8', graded with v15's rules plus one rule (experiments/v16_regrade.py, 'queued_rear_ineligible');
the report gives v15's rules alone beside it. Its cap comes from the study's remaining time (not raised). 90% is 189
of 210.

The fifth check ran once (step held-out-5, expert v11): 184 of 210 with the rule (181 under v15's rules alone), the
goal not met. With the user's answer to plan v16's decision v16-7 ("Option 1: widen, run", November 28, 2026), option 1: the
rule's speed limit rises from 3 to 5 m/s, and the passing gate is waived on an Adams passing row where no car could
have passed the slow leader even at the speed cap (experiments/v16_regrade.py, 'unreachable_pass_waived';
experiments/v16_adams_reach.py). A sixth held-out set ('v16-held-out-6', experiments/v16_pool.HELD_OUT_6_SEEDS: 15
new seeds, 210 rows) checks expert v11 once, in its own phase 'v16-9', graded with both; the report gives v15's rules
alone and the approved rule alone (3 m/s, no waiver) beside it. Its cap comes from the study's remaining time (not
raised). 90% is 189 of 210.

The sixth check ran once (step held-out-6, expert v11): 188 of 210 under option 1 (187 with the approved rule alone,
181 under v15's rules alone), the goal not met by one row. With the user's answer to plan v16's decision v16-8
("just do what you think", November 28, 2026), Claude chose option 1: expert v12
(traffic/v16_rule_expert_v12.py, an earlier passing lane change on the Adams passing rows), checked on the study
set's Adams passing rows, then a seventh held-out set ('v16-held-out-7', experiments/v16_pool.HELD_OUT_7_SEEDS: 15
new seeds, 210 rows) run once in its own phase 'v16-10', graded as held-out-6 is; the report gives v15's rules alone
and the approved rule alone beside it. The study cap rises by 300 s more (STUDY_RAISE_S: 1,100 s over round 24's
total), the cost quoted with option 1; held-out-7's cap comes from the study's remaining time. 90% is 189 of 210.

The seventh check ran once (step held-out-7, expert v12): 189 of 210 under option 1, the goal met at the bar (185 with
the approved rule alone, 180 under v15's rules alone), and Claude stopped the benchmark there (decision v16-9). After a
3D view of five held-out-7 runs the user asked why ramp cars pause before merging, then "how can thi sbe fixed", and
answered "Driver fix first" (November 29, 2026): expert v13 (traffic/v16_rule_expert_v13.py, a timed slow-down and
run-up while a ramp car waits at a yield entry) is checked on 60 study rows in phase 'v16-7'. That phase had 16,303
of its 900,000 decisions left and the check expects about 83,000; with the user's answer to plan v16's decision
v16-10 ("Yes, raise it", November 29, 2026) its decision cap rises by 100,000 to 1,000,000. Its 700 s time cap and
the study total are unchanged; the check's clock time fits the study's remaining 391.8 s. No held-out row runs for it.

Every run is SUMO only (libsumo), IDM background, evaluation only, charged on the shared ledger in clock time (plan v15
decision 5), at most 16 workers at below-normal priority, under the shared lock. Ledger phases: 'v16-2' for the
development runs (all three development sets), 'v16-3' for the held-out run, 'v16-4' for the second held-out run;
their own decision allowances and time caps are below (ALLOWANCE), inside
the study's remaining time; no raise. Each run is one batch: the driver on every row asked for, plus a parity task
(expert v3 on development row PARITY_ROW must reproduce Phase 2 run 3's report and trace hashes, or the run stops: the
pool or environment changed), plus the pool's canary. Results stay in outputs/; the report's summary goes to
documentation/evidence/v16-benchmark/<step>/.

usage (from the checkout root, with .venv-traffic's Python):
  python experiments/v16_benchmark.py resolve STEP --driver rule:expert-v5 [--row-set v15-development] [--rows 0,9]
      (--row-set v16-development-b or v16-development-c: the second and third development sets, 42 rows each;
       v16-development-d: the fourth, 42 rows; v16-held-out: the first held-out check, run; v16-held-out-2: the
       second, run; v16-held-out-3: the third, run; v16-held-out-4: the fourth, 210 rows, run; v16-study: 420
       rows of study data, not held out; v16-held-out-5: the fifth, 210 rows, once, with the added gate rule;
       v16-held-out-6: the sixth, 210 rows, once, with decision v16-7 option 1's grading; v16-held-out-7: the
       seventh, 210 rows, once, graded as held-out-6)
  python experiments/v16_benchmark.py run STEP        check the committed configuration, take the lock, run, report
  python experiments/v16_benchmark.py report STEP     rebuild the step's report from its outputs
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_runner as R           # noqa: E402
from experiments import v16_pool as V             # noqa: E402

SCHEMA = 'highway_merge_v16_benchmark_v01'
CONFIG_DIR = ROOT / 'configs/evaluation/slim'
OUT_ROOT = ROOT / 'outputs/highway-merge-v16/benchmark'
EVIDENCE = ROOT / 'documentation/evidence/v16-benchmark'
DEV, HELD = 'v15-development', V.HELD_OUT_ROW_SET
DEV_B = V.DEV_B_ROW_SET                                    # the second development set (added after dev-01)
DEV_C = V.DEV_C_ROW_SET                                    # the third: the spent held-out rows (after the check)
HELD_2 = V.HELD_OUT_2_ROW_SET                              # the second held-out set (after the check)
DEV_D = V.DEV_D_ROW_SET                                    # the fourth: the spent held-out-2 rows (after held-out-2)
HELD_3 = V.HELD_OUT_3_ROW_SET                              # the third held-out set (after held-out-2)
HELD_4 = V.HELD_OUT_4_ROW_SET                              # the fourth, 210 rows (after held-out-3)
HELD_5 = V.HELD_OUT_5_ROW_SET                              # the fifth, 210 rows (after the study)
HELD_6 = V.HELD_OUT_6_ROW_SET                              # the sixth, 210 rows (after held-out-5)
HELD_7 = V.HELD_OUT_7_ROW_SET                              # the seventh, 210 rows (after held-out-6)
HELD_SETS = (HELD, HELD_2, HELD_3, HELD_4, HELD_5, HELD_6, HELD_7)
ADDED_RULE_SETS = (HELD_5, HELD_6, HELD_7)   # graded with experiments/v16_regrade's added rule (earlier: v15's)
WIDE_RULE_SETS = (HELD_6, HELD_7)    # ...at its wider speed limit, with the Adams waiver (decision v16-7 option 1)
STUDY = V.STUDY_ROW_SET                                    # 420 rows of study data (after held-out-4)
PHASES = {DEV: 'v16-2', DEV_B: 'v16-2', DEV_C: 'v16-2', DEV_D: 'v16-2', HELD: 'v16-3', HELD_2: 'v16-4',
          HELD_3: 'v16-5', HELD_4: 'v16-6', STUDY: 'v16-7', HELD_5: 'v16-8', HELD_6: 'v16-9', HELD_7: 'v16-10'}
# The phases' own caps, inside the 1,414.8 s the study had left on November 28 (no raise): the development runs (both
# development sets share phase v16-2 and its cap), and about 250 s kept for the one held-out check.
# Phase v16-2's decision cap: 1,200,000 until held-out-2, then 2,000,000 with the user's approval ("Yes, raise it", November 28, 2026);
# its 1,100 s time cap and the study total are unchanged.
ALLOWANCE = {DEV: dict(decisions=2_000_000, seconds=1_100.), HELD: dict(decisions=200_000, seconds=250.)}
ALLOWANCE[DEV_B] = ALLOWANCE[DEV_C] = ALLOWANCE[DEV_D] = ALLOWANCE[DEV]
# Phase v16-4: the 195 s of phase v16-3's 250 s cap that the first check (54.625 s charged) did not use; no raise.
ALLOWANCE[HELD_2] = dict(decisions=200_000, seconds=195.)
# Phase v16-5: what phase v16-4 left after held-out-2 (82,754 decisions and 51.844 s charged); no raise. v16-4 is
# closed: its rows run once and have run.
ALLOWANCE[HELD_3] = dict(decisions=117_246, seconds=143.)
# Phase v16-6 (the user's answer, "Run 210 fresh rows (Recommended)", November 28, 2026): from the study's remaining 413.8 s, which is
# not raised. About 423,000 decisions and 351 s are expected at the runner's estimate (held-out-3 took 55 s for 42).
ALLOWANCE[HELD_4] = dict(decisions=460_000, seconds=400.)
# The user's request after held-out-4 ("raise budget to get more data to study", November 28, 2026): the study cap rises by
# 800 s over round 24's total (231.5 s were left, so 1,031.5 s), for v16 runs only (the shared contract is unchanged).
# Phase v16-7, the study set: about 819,000 decisions and 656 s at the runner's estimate (held-out-4: 182 s for 210).
# After held-out-6 (plan v16's decision v16-8, the user's answer "just do what you think", November 28, 2026; Claude
# chose option 1): 300 s more, the cost quoted with option 1 (308.3 s were left, so 608.3 s).
# Plan v17's decision v17-7 (the user's answer "Score all merges", December 2, 2026): 50 s more, the raise that option
# came with (152.9 s were left, so 202.9 s), for experiments/v17_variant_all.py's phase v17-7, capped at 200 s.
# Physics plan v01's decision P-1 (the user's answer "Yes, run Steps 0–2", December 2, 2026): 571 s more, the raise the
# plan quoted (its 590 s cap less the 19.0 s left), for experiments/physics_v01.py's phase physics-1, capped at 590 s.
# + 5.5 s with decision v17-12 ("Yes, run all 240", December 2, 2026): step all-merges of experiments/v17_overtake_right.py
# (cap 150 s, 144.5 s of study time left after step i110).
# + 15 s with decision v17-13 ("Yes, raise 15 s", December 2, 2026): experiments/v17_failing_rows.py.
# + 571.7 s with physics plan v01's decision P-3 ("Yes, test C3", December 2, 2026): experiments/physics_v01_c3.py's
# phase physics-2, capped at 600 s (28.3 s were left).
STUDY_RAISE_S = 800. + 300. + 50. + 571. + 5.5 + 15. + 571.7
# Phase v16-7's decision cap: 900,000 until expert v13's study check, then 1,000,000 with the user's approval of plan
# v16's decision v16-10 ("Yes, raise it", November 29, 2026); its 700 s time cap and the study total are unchanged.
ALLOWANCE[STUDY] = dict(decisions=1_000_000, seconds=700.)
# Phase v16-8 (the user's approval, "Yes, fix the gate", November 28, 2026): held-out-4's cap, from the study's remaining
# time, which is not raised (held-out-4 charged 182 s for 210 rows).
ALLOWANCE[HELD_5] = dict(decisions=460_000, seconds=400.)
# Phase v16-9 (the user's answer to decision v16-7, "Option 1: widen, run", November 28, 2026): held-out-5's cap, from the
# study's remaining time, which is not raised (held-out-5 charged 191.8 s and 406,221 decisions for 210 rows).
ALLOWANCE[HELD_6] = dict(decisions=460_000, seconds=400.)
# Phase v16-10 (decision v16-8, the user's "just do what you think", November 28, 2026; Claude chose option 1):
# held-out-6's cap, from the study's remaining time after the 300 s raise (held-out-6 charged 182.9 s and 412,001
# decisions for 210 rows).
ALLOWANCE[HELD_7] = dict(decisions=460_000, seconds=400.)
BASELINE = 'outputs/highway-merge-v15/phase-2/run-03'      # expert v3 on the 70 development rows (re-baselined 62)
EXPERT_V3 = 'rule:expert-v3'
PARITY_ROW = 52                                            # experiments/v15_phase3.PARITY_ROW
WORKERS, PRIORITY, ROUND_INDEX, BACKGROUND = 16, 'below_normal', 24, 'idm'
START_S, SETTLE_S, PER_WORKER_RATE = 15., 10., 140.        # experiments/v15_expert_v4_recheck's clock estimate
GOAL = dict(development='at least 63 of 70 re-baselined, no new safety event kind',
            held_out='at least 38 of 42 re-baselined (90%), run once',
            held_out_2='at least 38 of 42 re-baselined (90%), run once; a second, disclosed attempt after the first '
                       'held-out check failed (32 of 42)',
            held_out_3='at least 38 of 42 re-baselined (90%), run once; a third, disclosed attempt after the second '
                       'held-out check failed (37 of 42), reported beside both earlier checks',
            held_out_4='at least 189 of 210 re-baselined (90%), run once; a fourth, larger disclosed check after '
                       'held-out-3 passed by one row (38 of 42), reported beside all three earlier checks',
            held_out_5='at least 189 of 210 (90%) under the re-baselined gates plus plan v16\'s queued-rear rule '
                       '(experiments/v16_regrade.py), run once; a fifth disclosed check after held-out-4 failed '
                       '(186 of 210), reported beside v15\'s rules alone and all four earlier checks',
            held_out_6='at least 189 of 210 (90%) under the re-baselined gates plus plan v16\'s queued-rear rule at up '
                       'to 5 m/s and the Adams unreachable-pass waiver (decision v16-7 option 1, '
                       'experiments/v16_regrade.py), run once; a sixth disclosed check after held-out-5 failed (184 of '
                       '210), reported beside v15\'s rules alone, the approved rule alone and all five earlier checks',
            held_out_7='at least 189 of 210 (90%) graded as held-out-6 (decision v16-7 option 1), run once; a '
                       'seventh disclosed check after held-out-6 failed by one row (188 of 210), reported beside '
                       'v15\'s rules alone, the approved rule alone and all six earlier checks')
AUTHORIZATION = ('The user\'s goal of November 28, 2026 (/goal, main Claude session): "using test benchmarks, keep going '
                 'until the vehicle can pass atleast 90%", with the standing autonomy grant of November 17 for '
                 'designing and running rounds. Defaults taken, not decided by the user: plan v16 option A (current '
                 'roads), rule-first, movement checks reported. v15 held-out rows never re-run. After held-out-2 the user approved '
                 'raising phase v16-2\'s decision cap ("Yes, raise it", November 28, 2026); the study total is unchanged. '
                 'After held-out-3 the user chose a 210-row fresh held-out check ("Run 210 fresh rows (Recommended)", November 28, 2026). '
                 'After held-out-4 the user asked to raise the budget for study data ("raise budget to get more data to study", November 28, 2026). '
                 'After the study the user approved plan v16\'s queued-rear gate rule and one fresh held-out set ("Yes, fix the gate", November 28, 2026). '
                 'After held-out-5 the user chose decision v16-7 option 1: the queued-rear rule to 5 m/s, the Adams '
                 'unreachable-pass waiver and one fresh held-out set ("Option 1: widen, run", November 28, 2026). '
                 'After held-out-6 the user answered decision v16-8 with "just do what you think" (November 28, '
                 '2026), and Claude chose option 1: an Adams passing fix (expert v12), 300 s more study time and '
                 'one fresh held-out set. '
                 'After held-out-7 and a 3D view of five of its runs the user asked "how can thi sbe fixed" and '
                 'answered "Driver fix first" (November 29, 2026): expert v13, checked on study rows. For that '
                 'check the user approved raising phase v16-7\'s decision cap by 100,000 (decision v16-10, "Yes, '
                 'raise it", November 29, 2026); the study total is unchanged.')
SOURCES = ('traffic/v15_rule_expert.py', 'traffic/v16_rule_expert_v5.py', 'traffic/v16_rule_expert_v6.py',
           'traffic/v16_rule_expert_v7.py', 'traffic/v16_rule_expert_v8.py', 'traffic/v16_rule_expert_v9.py',
           'traffic/v16_rule_expert_v10.py', 'traffic/v16_rule_expert_v11.py', 'traffic/v16_rule_expert_v12.py',
           'traffic/v16_rule_expert_v13.py',
           'experiments/v15_pool.py',
           'experiments/v16_pool.py', 'experiments/v15_regrade.py', 'experiments/v16_regrade.py',
           'experiments/v16_adams_reach.py',
           'experiments/v15_runner.py',
           'experiments/v16_benchmark.py')


def config_path(step):
    return CONFIG_DIR / f'v16-benchmark-{step}.json'


def out_dir(step):
    return OUT_ROOT / step


def _read_jsonl(path):
    return [json.loads(line) for line in Path(path).read_text(encoding='utf-8').splitlines() if line.strip()]


def _baseline_records():
    """Expert v3's first-attempt development records from Phase 2 run 3, by row."""
    found = {}
    for record in _read_jsonl(ROOT / BASELINE / 'results.jsonl'):
        f = record['fields']
        if record['attempt'] == 'first' and f['driver'] == EXPERT_V3 and f['row_set'] == DEV:
            found.setdefault(f['row'], record)
    if sorted(found) != list(range(70)):
        raise ValueError(f'{BASELINE} does not hold an expert v3 record for every development row')
    return found


def _settings(driver):
    if driver == V.V5:
        from traffic import v16_rule_expert_v5 as v5
        return {k: v5.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS}
    if driver == V.V6:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v6 as v6
        return {k: v6.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v6.NEW_SETTINGS}
    if driver == V.V7:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v7 as v7
        return {k: v7.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v7.NEW_SETTINGS}
    if driver == V.V8:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v8 as v8
        return {k: v8.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v8.NEW_SETTINGS}
    if driver == V.V9:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v9 as v9
        return {k: v9.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v9.NEW_SETTINGS}
    if driver == V.V10:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v10 as v10
        return {k: v10.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v10.NEW_SETTINGS}
    if driver == V.V11:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v11 as v11
        return {k: v11.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v11.NEW_SETTINGS}
    if driver == V.V12:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v12 as v12
        return {k: v12.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v12.NEW_SETTINGS}
    if driver == V.V13:
        from traffic import v16_rule_expert_v5 as v5
        from traffic import v16_rule_expert_v13 as v13
        return {k: v13.SETTINGS[k] for k in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS + v13.NEW_SETTINGS}
    if driver == EXPERT_V3:
        return {}
    raise ValueError(f'Unknown v16 benchmark driver {driver!r}')


def _grading(row_set):
    """The gate rules a row set is graded with: v15's re-baselined rules, plus plan v16's rule on ADDED_RULE_SETS, at
    its wider speed limit and with the Adams waiver on WIDE_RULE_SETS (decision v16-7 option 1)."""
    from experiments import v15_regrade as G
    from experiments import v16_regrade as G16
    added, wide = row_set in ADDED_RULE_SETS, row_set in WIDE_RULE_SETS
    return dict(rules=list(G.RULES) + ([G16.RULE] if added else []) + ([G16.PASS_RULE] if wide else []),
                wait_m_s=(G16.WIDE_WAIT_M_S if wide else G16.WAIT_M_S) if added else None)


def resolve(step, driver, row_set=DEV, rows=None):
    """The step's resolved configuration and expected charge (no simulation)."""
    from experiments import v15_ledger as L
    from traffic import highway_flow_contract as F
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    if row_set not in PHASES:
        raise ValueError(f'Unknown row set {row_set!r}; expected one of {sorted(PHASES)}')
    cfg = contract.build_config(ROUND_INDEX)
    built = (v15_benchmark.development_rows(cfg) if row_set == DEV else
             V.dev_b_rows(cfg) if row_set == DEV_B else V.dev_c_rows(cfg) if row_set == DEV_C else
             V.dev_d_rows(cfg) if row_set == DEV_D else V.held_out_3_rows(cfg) if row_set == HELD_3 else
             V.held_out_4_rows(cfg) if row_set == HELD_4 else V.study_rows(cfg) if row_set == STUDY else
             V.held_out_5_rows(cfg) if row_set == HELD_5 else V.held_out_6_rows(cfg) if row_set == HELD_6 else
             V.held_out_7_rows(cfg) if row_set == HELD_7 else
             V.held_out_2_rows(cfg) if row_set == HELD_2 else V.held_out_rows(cfg))
    dev = v15_benchmark.development_rows(cfg)
    chosen = list(range(len(built))) if rows is None else sorted({int(r) for r in rows})
    if not chosen or chosen[0] < 0 or chosen[-1] >= len(built):
        raise ValueError(f'Rows must lie in 0..{len(built) - 1}')
    if row_set in HELD_SETS and chosen != list(range(len(built))):
        raise ValueError('The held-out check runs every held-out row, once')
    baseline = _baseline_records()
    by_case = {}
    for r, record in baseline.items():
        by_case.setdefault(r % v15_benchmark.CASES, []).append(record['decisions'])
    per_row = {r: (baseline[r]['decisions'] if row_set == DEV else
                   round(sum(by_case[r % v15_benchmark.CASES]) / len(by_case[r % v15_benchmark.CASES])))
               for r in chosen}
    tasks = [dict(row_set=row_set, row=r, driver=driver) for r in chosen]
    tasks.append(dict(row_set=DEV, row=PARITY_ROW, driver=EXPERT_V3, parity='Phase 2 run 3'))
    decisions = [per_row[t['row']] if t.get('parity') is None else baseline[PARITY_ROW]['decisions'] for t in tasks]
    horizons = [(built if t['row_set'] == row_set else dev)[t['row']]['horizon_steps'] for t in tasks]
    canary = min(range(len(tasks)), key=lambda i: (horizons[i], i))          # experiments/v15_pool's rule
    expected = sum(decisions) + decisions[canary]
    run3 = json.loads((ROOT / BASELINE / 'charge.json').read_text())
    rate = run3['decisions'] / run3['clock_seconds']
    clock = START_S + max(expected / rate, max(decisions) / PER_WORKER_RATE) + SETTLE_S
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    # The hive-mind track charges the shared ledger on phases of its own ('hivemind-*'), each under a cap the user
    # approved for that phase alone, so the study cap rises by what they charged and plan v16's remainder is unchanged
    # by them (coordination master, November 30, 2026).
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + STUDY_RAISE_S + hivemind  # and the raises after held-out-4, -6
    phase = PHASES[row_set]
    used = totals['v15'].get(phase, dict(segments=0, decisions=0, seconds=0.))
    if row_set in HELD_SETS and used['segments']:
        raise ValueError(f'The {row_set} rows have been run: they run once')
    study_left = total_wall - totals['total']
    seconds_left = min(study_left, ALLOWANCE[row_set]['seconds'] - used['seconds'])
    charge = dict(expected_decisions=expected, projected_decisions=round(R.projected(expected)),
                  expected_episodes=len(tasks) + 1, expected_clock_seconds=round(clock, 1),
                  reserve_seconds=round(max(0., min(clock * 1.6 + 30., seconds_left)), 3), guard_margin=R.MARGIN,
                  decisions_left=ALLOWANCE[row_set]['decisions'] - used['decisions'],
                  seconds_left=round(seconds_left, 3), phase_used=dict(segments=used['segments'],
                                                                       decisions=used['decisions'],
                                                                       seconds=round(used['seconds'], 3)),
                  study_seconds_left=round(study_left, 3), total_wall_seconds=total_wall, raise_needed=False,
                  estimate_source=dict(per_row=f'expert v3\'s decisions in {BASELINE}' + (
                      '' if row_set == DEV else ' (rows outside it: the mean of the same case\'s development rows)'),
                      rate_decisions_per_clock_second=round(rate, 1), canary=dict(task=canary, row=tasks[canary]['row'])))
    return dict(schema=SCHEMA, step=step, phase=phase, row_set=row_set, driver=driver, settings=_settings(driver),
                requested_rows=chosen,
                round_index=ROUND_INDEX, backend='libsumo', workers=WORKERS, priority=PRIORITY,
                backgrounds=[BACKGROUND], mode='validate', allowance=ALLOWANCE[row_set], goal=GOAL,
                sources={p: F.file_digest(ROOT / p) for p in SOURCES},
                rows=[dict(row=r, case=built[r]['case']['id'], seed=built[r]['seed']) for r in chosen],
                batches=[dict(tasks=tasks, expected_decisions=expected)],
                parity=dict(driver=EXPERT_V3, row=PARITY_ROW, report_sha=baseline[PARITY_ROW]['report_sha'],
                            trace_sha=baseline[PARITY_ROW]['trace_sha'], source=BASELINE),
                charge=charge, authorization=AUTHORIZATION, simulator='SUMO (libsumo); no physics',
                grading=_grading(row_set),
                held_out=('v15 held-out rows: never built, never run' if row_set not in HELD_SETS else
                          f'v16 held-out rows (seeds {list(V.HELD_OUT_SEEDS)}): run once' if row_set == HELD else
                          f'v16 seventh held-out rows (seeds {V.HELD_OUT_7_SEEDS[0]}-{V.HELD_OUT_7_SEEDS[-1]}, 210 '
                          'rows): run once, graded as held-out-6 (decision v16-7 option 1) beside v15\'s rules alone '
                          'and the approved rule alone, after held-out-6 failed by one row (188 of 210)'
                          if row_set == HELD_7 else
                          f'v16 sixth held-out rows (seeds {V.HELD_OUT_6_SEEDS[0]}-{V.HELD_OUT_6_SEEDS[-1]}, 210 rows): '
                          'run once, graded with decision v16-7 option 1 (the queued-rear rule at up to 5 m/s, the '
                          'Adams unreachable-pass waiver) beside v15\'s rules alone and the approved rule alone, after '
                          'held-out-5 failed (184 of 210)' if row_set == HELD_6 else
                          f'v16 fifth held-out rows (seeds {V.HELD_OUT_5_SEEDS[0]}-{V.HELD_OUT_5_SEEDS[-1]}, 210 rows): '
                          'run once, graded with plan v16\'s queued-rear rule beside v15\'s rules alone, after '
                          'held-out-4 failed (186 of 210)' if row_set == HELD_5 else
                          f'v16 fourth held-out rows (seeds {V.HELD_OUT_4_SEEDS[0]}-{V.HELD_OUT_4_SEEDS[-1]}, 210 rows): '
                          'run once, a larger check after held-out-3 passed by one row (38 of 42)'
                          if row_set == HELD_4 else
                          f'v16 third held-out rows (seeds {list(V.HELD_OUT_3_SEEDS)}): run once, a third attempt '
                          'after the second held-out check failed (37 of 42)' if row_set == HELD_3 else
                          f'v16 second held-out rows (seeds {list(V.HELD_OUT_2_SEEDS)}): run once, a second attempt '
                          'after the first held-out check failed (32 of 42)'))


class ParityMismatch(RuntimeError):
    """Expert v3 on the parity row differs from Phase 2 run 3: the pool or the environment changed."""


def run(step):
    from experiments import v15_pool as P
    form = R.read_slim(config_path(step))
    s = form['settings']
    resolved = json.loads(json.dumps(resolve(step, s['driver'], s['row_set'], s['requested_rows'])))
    sha = R.pin(config_path(step), resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    out = out_dir(step)
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: a step runs once (results are keyed without the code)')
    R.write_resolved(out, resolved)
    log = R.Log(out / 'benchmark-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(PRIORITY) != PRIORITY:
        raise RuntimeError(f'The learner does not run at {PRIORITY} priority')
    with R.session(resolved, sha, out, phase=resolved['phase'],
                   decision_allowance=resolved['allowance']['decisions']) as session:
        session.segment['v16_step'] = step
        with P.WorkerPool(WORKERS, out, backend='libsumo', round_index=ROUND_INDEX, priority=PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {resolved["phase"]} step {step}'
            result, pool_tasks = R.dispatch(session, pool, batch['tasks'], index=0, run=f'v16-{step}',
                                            background=BACKGROUND, projected=R.projected(batch['expected_decisions']))
            log(dict(step=step, clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            parity = next(r for r, t in zip(result.records, batch['tasks']) if t.get('parity'))
            want = resolved['parity']
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise ParityMismatch(f'Expert v3 on row {PARITY_ROW} differs from {BASELINE}')
    R.write_charge(out, session)
    return report(step)


# --------------------------------------------------------------------------- the report

def grade_records(out, driver, row_set, added_rule=None, wide=None):
    """{row: dict(rebaselined, recorded, failures, events, cars)} for a run's first records of `driver` on `row_set`.
    Row sets in ADDED_RULE_SETS are graded with experiments/v16_regrade's added rule; added_rule=False grades them
    with v15's rules alone. Row sets in WIDE_RULE_SETS take the rule at its wider speed limit plus the Adams waiver
    (decision v16-7 option 1; a waived row records waived=['passing']); wide=False grades them with the approved
    rule alone (3 m/s, no waiver)."""
    from experiments import v15_regrade as G
    from experiments import v16_regrade as G16
    added_rule = row_set in ADDED_RULE_SETS if added_rule is None else added_rule
    wide = bool(added_rule) and (row_set in WIDE_RULE_SETS if wide is None else wide)
    found = {}
    for record in _read_jsonl(Path(out) / 'results.jsonl'):
        f = record['fields']
        if record['attempt'] == 'first' and f['driver'] == driver and f['row_set'] == row_set:
            found.setdefault(f['row'], record)
    graded = {}
    for row, record in sorted(found.items()):
        d = Path(out) / 'episodes' / record['key'][:16] / 'first'
        report = json.loads((d / 'report.json').read_text(encoding='utf-8'))
        steps = (G16.episode_steps(d, report, G16.WIDE_WAIT_M_S if wide else None) if added_rule else
                 G.episode_steps(d, report))
        quality = G.episode_quality(steps, report, G.RULES)
        verdict = G.verdict(report, quality)
        if wide:
            verdict, _ = G16.waive_unreachable_pass(verdict, record['fields']['case'], d, report)
        cars = {}
        for agent, q in quality.items():
            if q['qualified']:
                continue
            window = [steps[agent][i]['sample'] for i in G.window(steps[agent])]
            braking = [s['neighbor_acceleration'] for s in window if s['neighbor_acceleration'] is not None]
            cars[agent] = dict(speed_match=round(q['speed_match_fraction'], 3), counted=q['counted_samples'],
                               samples=q['samples'], stop_s=round(q['stop_seconds'], 1),
                               approach_stop_s=round(q['full_approach_stop_seconds'], 1),
                               neighbor_min=None if not braking else round(min(braking), 2),
                               neighbor_below_3=sum(1 for b in braking if b < -3.))
        graded[row] = dict(case=record['fields']['case'], seed=record['fields']['seed'],
                           rebaselined=bool(verdict['passed']), rebaselined_failures=verdict['failures'],
                           recorded=bool(record['passed']), recorded_failures=record['failures'],
                           events={k: v for k, v in record['events'].items() if v}, decisions=record['decisions'],
                           cars=cars)
        if verdict.get('waived'):
            graded[row]['waived'] = verdict['waived']
    return graded


def report(step):
    resolved = json.loads((out_dir(step) / 'resolved-config.json').read_text(encoding='utf-8'))
    rows = grade_records(out_dir(step), resolved['driver'], resolved['row_set'])
    chosen = [r['row'] for r in resolved['rows']]
    if sorted(rows) != chosen:
        raise ValueError(f'Step {step} has records for {sorted(rows)}, not {chosen}')
    result = dict(schema=SCHEMA, step=step, driver=resolved['driver'], row_set=resolved['row_set'], rows=len(rows),
                  rebaselined=sum(r['rebaselined'] for r in rows.values()),
                  recorded=sum(r['recorded'] for r in rows.values()),
                  events={k: sum(r['events'].get(k, 0) for r in rows.values())
                          for k in sorted({k for r in rows.values() for k in r['events']})},
                  failing={str(k): dict(case=v['case'], failures=v['rebaselined_failures'], cars=v['cars'],
                                        events=v['events']) for k, v in rows.items() if not v['rebaselined']},
                  goal=resolved['goal'])
    if resolved['row_set'] in ADDED_RULE_SETS:
        alone = grade_records(out_dir(step), resolved['driver'], resolved['row_set'], added_rule=False)
        result['v15_rules_alone'] = dict(
            rebaselined=sum(r['rebaselined'] for r in alone.values()),
            gained=[r for r in chosen if rows[r]['rebaselined'] and not alone[r]['rebaselined']],
            lost=[r for r in chosen if alone[r]['rebaselined'] and not rows[r]['rebaselined']])
    if resolved['row_set'] in WIDE_RULE_SETS:
        approved = grade_records(out_dir(step), resolved['driver'], resolved['row_set'], wide=False)
        result['approved_rule_alone'] = dict(
            rebaselined=sum(r['rebaselined'] for r in approved.values()),
            gained=[r for r in chosen if rows[r]['rebaselined'] and not approved[r]['rebaselined']],
            lost=[r for r in chosen if approved[r]['rebaselined'] and not rows[r]['rebaselined']])
        result['passing_waived'] = [r for r in chosen if rows[r].get('waived')]
    if resolved['row_set'] == DEV:
        base = grade_records(ROOT / BASELINE, EXPERT_V3, DEV)
        result['baseline'] = dict(driver=EXPERT_V3, source=BASELINE,
                                  rebaselined=sum(base[r]['rebaselined'] for r in chosen),
                                  recorded=sum(base[r]['recorded'] for r in chosen),
                                  events={k: sum(base[r]['events'].get(k, 0) for r in chosen)
                                          for k in sorted({k for r in chosen for k in base[r]['events']})},
                                  gained=[r for r in chosen if rows[r]['rebaselined'] and not base[r]['rebaselined']],
                                  lost=[r for r in chosen if base[r]['rebaselined'] and not rows[r]['rebaselined']],
                                  gained_recorded=[r for r in chosen if rows[r]['recorded'] and not base[r]['recorded']],
                                  lost_recorded=[r for r in chosen if base[r]['recorded'] and not rows[r]['recorded']])
    charge_path = out_dir(step) / 'charge.json'
    if charge_path.exists():
        charge = json.loads(charge_path.read_text())
        result['charge'] = {k: charge.get(k) for k in ('status', 'charged_seconds', 'decisions', 'evaluation_episodes',
                                                        'workers')}
    R.write_report(out_dir(step), result, _markdown)
    R.write_results(EVIDENCE / step, 'rows', {str(k): v for k, v in rows.items()},
                    summary={k: result[k] for k in ('step', 'driver', 'row_set', 'rows', 'rebaselined', 'recorded',
                                                    'events', 'v15_rules_alone', 'approved_rule_alone',
                                                    'passing_waived') if k in result})
    (EVIDENCE / step / 'report.md').write_text(_markdown(result), encoding='utf-8')
    return result


def _markdown(result):
    lines = [f'# v16 benchmark step {result["step"]}: {result["driver"]} on {result["row_set"]}', '',
             f'- Re-baselined: **{result["rebaselined"]} of {result["rows"]}**; recorded gates: {result["recorded"]}.',
             f'- Events: {result["events"] or "none"}.']
    alone, approved = result.get('v15_rules_alone'), result.get('approved_rule_alone')
    if alone and approved:
        lines.append(f'- Graded with decision v16-7 option 1: v15\'s rules plus plan v16\'s queued-rear rule at up to '
                     f'5 m/s and the Adams unreachable-pass waiver (experiments/v16_regrade.py). v15\'s rules alone: '
                     f'{alone["rebaselined"]} of {result["rows"]} (option 1 gains {alone["gained"] or "none"}, loses '
                     f'{alone["lost"] or "none"}); the approved rule alone (3 m/s, no waiver): '
                     f'{approved["rebaselined"]} of {result["rows"]} (option 1 gains {approved["gained"] or "none"}, '
                     f'loses {approved["lost"] or "none"}); passing waived on '
                     f'{result.get("passing_waived") or "no row"}.')
    elif alone:
        lines.append(f'- Graded with v15\'s rules plus plan v16\'s queued-rear rule (experiments/v16_regrade.py). '
                     f'v15\'s rules alone: {alone["rebaselined"]} of {result["rows"]}; the rule gains '
                     f'{alone["gained"] or "none"} and loses {alone["lost"] or "none"}.')
    base = result.get('baseline')
    if base:
        lines += [f'- Expert v3 on the same rows ({base["source"]}): {base["rebaselined"]} re-baselined, '
                  f'{base["recorded"]} recorded; events {base["events"] or "none"}.',
                  f'- Gained {base["gained"] or "none"}, lost {base["lost"] or "none"} (re-baselined); recorded gates '
                  f'gained {base["gained_recorded"] or "none"}, lost {base["lost_recorded"] or "none"}.']
    if result.get('charge'):
        lines.append(f'- Charge: {result["charge"]}.')
    lines += ['', '| Row | Case | Failures | Failing cars |', '|---|---|---|---|']
    for row, item in result['failing'].items():
        cars = '; '.join(f'{a} match {c["speed_match"]}, neighbour {c["neighbor_min"]} (x{c["neighbor_below_3"]})'
                         for a, c in item['cars'].items()) or '-'
        lines.append(f'| {row} | {item["case"]} | {", ".join(item["failures"])} | {cars} |')
    return '\n'.join(lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('resolve', 'run', 'report'))
    parser.add_argument('step')
    parser.add_argument('--driver', default=V.V5)
    parser.add_argument('--row-set', default=DEV)
    parser.add_argument('--rows', default='all')
    args = parser.parse_args(argv)
    if args.command == 'resolve':
        rows = None if args.rows == 'all' else [int(r) for r in args.rows.split(',')]
        resolved = resolve(args.step, args.driver, args.row_set, rows)
        R.check_limits(resolved)
        form = R.write_slim(config_path(args.step), resolved)
        print(json.dumps(dict(config=config_path(args.step).relative_to(ROOT).as_posix(),
                              resolved_sha256=form['resolved_sha256'], charge=resolved['charge']), indent=1))
    elif args.command == 'run':
        print(json.dumps({k: v for k, v in run(args.step).items() if k != 'failing'}, indent=1))
    else:
        print(json.dumps({k: v for k, v in report(args.step).items() if k != 'failing'}, indent=1))


if __name__ == '__main__':
    main()
