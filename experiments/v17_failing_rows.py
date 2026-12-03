"""Decision v17-13 (the user's "try running other simulations that were failing now" and "Yes, raise 15 s", December 2,
2026): the study rows outside the 240 merge rows that expert v11 still fails under option 1, run once with SUMO started
with --lanechange.overtake-right true (the background adopted by decision v17-12, 'idm-overtake-right').

The rows are fixed by grading study-01 under the benchmark's option-1 pipeline: the six rows of the cases that aren't
merge cases (0, 4, 6, 7, 8, 9, 10 and 11 are) that don't pass. They are three comfort and jerk failures on the 2-lane
road (rows 142, 211 and 324) and three Adams passing rows that the Adams waiver doesn't cover (167, 335 and 419).
`resolve` stops if the grading gives another set. The four other Adams passing failures of the older v15 grading pass
under option 1's waiver and aren't run.

A report-only check: there is no pass rule to fix in advance. It records, per row, the verdict under SUMO's default
(study-01 graded under option 1) and with passing on the right allowed, any collision or SUMO emergency braking the
option adds, and whether the trace changes. Nothing is adopted or changed by it: the background was adopted by decision
v17-12, no gate, verdict or recorded result changes, and no held-out row runs.

Phase v17-13 on the shared ledger, its own cap (likely time times 1.2, rounded up to 10 s), run once under the lock.
Of the study's time, 15 s are added to experiments/v16_benchmark.STUDY_RAISE_S with the user's approval.

usage: python experiments/v17_failing_rows.py resolve|run|report
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_runner as R                 # noqa: E402
from experiments import v16_benchmark as B              # noqa: E402
from experiments import v16_pool as V                   # noqa: E402
from experiments import v17_ceiling as C                # noqa: E402
from experiments import v17_overtake_right as O         # noqa: E402

P = V.P
SCHEMA = 'highway_merge_v17_failing_rows_v01'
STEP, PHASE = 'failing', 'v17-13'
BACKGROUND = O.BACKGROUND
ROW_SET = C.ROW_SET
OUT = ROOT / 'outputs/highway-merge-v17/overtake-right/failing'
CONFIG = B.CONFIG_DIR / 'v17-failing-rows.json'
EVIDENCE = ROOT / 'documentation/evidence/v17-merge/overtake-right'
MERGE_CASES = (0, 4, 6, 7, 8, 9, 10, 11)       # row % 14: the cases of the 240 merge rows decision v17-12 scored
ROWS = (142, 167, 211, 324, 335, 419)
RAISE_S = 15.                                  # added to experiments/v16_benchmark.STUDY_RAISE_S with this step
CAP_MARGIN = O.CAP_MARGIN
AUTHORIZATION = ('The user\'s requests of December 2, 2026: "try running other simulations that were failing now", '
                 'then "Yes, raise 15 s" (decision v17-13). Standing direction "stop fucking pinging just do what you '
                 'think". Study rows only; no held-out row is run; the gate, the expert, the recorded verdicts and '
                 'the background adopted by decision v17-12 are unchanged (decision v16-16).')
SOURCES = O.SOURCES + ('experiments/v17_failing_rows.py',)


def tasks():
    out = [dict(row_set=ROW_SET, row=r, driver=V.V11, part='failing') for r in ROWS]
    out.append(dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3', background='idm'))
    return out


def failing_rows(graded):
    """The non-merge study rows expert v11 fails in `graded` (experiments/v17_ceiling.grade of study-01)."""
    return sorted(r for (driver, r), g in graded.items()
                  if driver == V.V11 and r % 14 not in MERGE_CASES and not g['passed'])


def resolve():
    from traffic import highway_flow_contract as Fc
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    from experiments import v15_ledger as L
    cfg = contract.build_config(B.ROUND_INDEX)
    built = V.study_rows(cfg)
    dev = v15_benchmark.development_rows(cfg)
    base = C.grade(C.STUDY_RUN)
    if failing_rows(base) != list(ROWS):
        raise ValueError(f'Study-01 under option 1 fails {failing_rows(base)} outside the merge cases, not {list(ROWS)}')
    batch = tasks()
    study = C.study_records()
    baseline_v3 = B._baseline_records()

    def recorded(t):
        return baseline_v3[B.PARITY_ROW] if t.get('parity') else study[t['row']]
    decisions = [recorded(t)['decisions'] for t in batch]
    horizons = [(dev if t['row_set'] == B.DEV else built)[t['row']]['horizon_steps'] for t in batch]
    canary = min(range(len(batch)), key=lambda i: (horizons[i], i))
    if batch[canary].get('parity'):
        raise ValueError('The canary would be the parity row; it must be a run with the option')
    expected = sum(decisions) + decisions[canary]
    durations = [recorded(t)['seconds'] for t in batch]
    schedule = O.schedule_seconds(durations, canary, B.WORKERS)
    measured = O.overheads()
    likely = schedule + max(measured.values())
    cap = math.ceil(likely * CAP_MARGIN / 10.) * 10.
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + B.STUDY_RAISE_S + hivemind
    used = totals['v15'].get(PHASE, dict(segments=0, decisions=0, seconds=0.))
    study_left = total_wall - totals['total']
    seconds_left = min(study_left, cap - used['seconds'])
    charge = dict(expected_decisions=expected, projected_decisions=round(R.projected(expected)),
                  expected_episodes=len(batch) + 1, expected_clock_seconds=round(likely, 1),
                  reserve_seconds=round(max(0., min(likely * 1.6 + 30., seconds_left)), 3), guard_margin=R.MARGIN,
                  decisions_left=1_000_000 - used['decisions'], seconds_left=round(seconds_left, 3),
                  phase_used=dict(segments=used['segments'], decisions=used['decisions'],
                                  seconds=round(used['seconds'], 3)),
                  study_seconds_left=round(study_left, 3), total_wall_seconds=total_wall, cap_seconds=cap,
                  raise_needed_seconds=round(max(0., cap - study_left), 1),
                  raise_in='experiments/v16_benchmark.STUDY_RAISE_S, with the user\'s approval (15 s)',
                  estimate_source=dict(
                      per_row='expert v11\'s decisions and episode seconds in study-01; expert v3\'s in Phase 2 run 3 '
                              'for the parity row',
                      worker_seconds=round(sum(durations) + durations[canary], 1),
                      schedule_seconds=round(schedule, 1), overheads=measured,
                      likely='the schedule of these episodes in the pool\'s order plus the largest overhead measured',
                      cap=f'likely x {CAP_MARGIN}, rounded up to 10 s',
                      canary=dict(task=canary, row=batch[canary]['row'], driver=batch[canary]['driver'])))
    return dict(schema=SCHEMA, step=STEP, phase=PHASE, row_set=ROW_SET, round_index=B.ROUND_INDEX,
                backend='libsumo', workers=B.WORKERS, priority=B.PRIORITY, mode='validate',
                allowance=dict(decisions=1_000_000, seconds=cap),
                backgrounds=dict(runs=BACKGROUND, parity_row='idm'),
                background_settings=dict(model=BACKGROUND, sumo_option=list(P.SUMO_OPTIONS[BACKGROUND]),
                                         routes='as recorded (IDM background profiles)', ours='unchanged (Krauss)'),
                failing_rows=dict(rows=list(ROWS), source='study-01 under option 1 (experiments/v17_ceiling.grade)',
                                  cases={r: built[r]['case']['id'] for r in ROWS}),
                sources={p: Fc.file_digest(ROOT / p) for p in SOURCES},
                rows=[dict(row=t['row'], driver=t['driver'], case=(dev if t['row_set'] == B.DEV else built)[t['row']]
                           ['case']['id']) for t in batch],
                batches=[dict(tasks=batch, expected_decisions=expected)],
                parity=dict(driver=B.EXPERT_V3, row=B.PARITY_ROW, report_sha=baseline_v3[B.PARITY_ROW]['report_sha'],
                            trace_sha=baseline_v3[B.PARITY_ROW]['trace_sha'], source=B.BASELINE, background='idm'),
                charge=charge, authorization=AUTHORIZATION, simulator='SUMO (libsumo); no physics',
                grading='option 1 (decision v16-7), as experiments/v16_benchmark.grade_records applies it',
                held_out='none: study rows only (v16-study), never a held-out row',
                scoring='report only: no pass rule; a variant, scored apart from every recorded result')


def run():
    resolved = json.loads(json.dumps(resolve()))
    sha = R.pin(CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    if (OUT / 'results.jsonl').exists():
        raise ValueError(f'{OUT} already holds results: the step runs once')
    R.write_resolved(OUT, resolved)
    log = R.Log(OUT / 'failing-rows-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The learner does not run at {B.PRIORITY} priority')
    with R.session(resolved, sha, OUT, phase=PHASE, decision_allowance=resolved['allowance']['decisions']) as session:
        session.segment['v17_step'] = STEP
        with P.WorkerPool(B.WORKERS, OUT, backend='libsumo', round_index=B.ROUND_INDEX, priority=B.PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {PHASE} step {STEP}'
            result, _ = R.dispatch(session, pool, batch['tasks'], index=0, run='v17-failing-rows',
                                   background=BACKGROUND, projected=R.projected(batch['expected_decisions']))
            log(dict(step=STEP, clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            parity = next(r for r, t in zip(result.records, batch['tasks']) if t.get('parity'))
            want = resolved['parity']
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise B.ParityMismatch(f'Expert v3 on row {B.PARITY_ROW} differs from {B.BASELINE}')
            if parity['fields']['background'] != 'idm':
                raise ValueError('The parity row did not run on the recorded background')
    R.write_charge(OUT, session)
    return report()


def report():
    records = C._first(OUT)
    option = C.grade(OUT)
    base = C.grade(C.STUDY_RUN)
    study = C.study_records()
    per_row = {}
    for row in ROWS:
        g, b = option[(V.V11, row)], base[(V.V11, row)]
        record = records[(V.V11, row)]
        gates = C.gate_detail(Path(record['directory']))
        per_row[str(row)] = dict(
            case=g['case'], passed=dict(default=b['passed'], overtake_right=g['passed']),
            failures=dict(default=b['failures'], overtake_right=g['failures']),
            cars=dict(default=b['cars'], overtake_right=g['cars']),
            events=dict(default=O.VA._events(study[row]), overtake_right=g['events']),
            native_emergencies=gates['native_emergencies'], failed_gates=gates['per_car'],
            decisions=dict(default=study[row]['decisions'], overtake_right=record['decisions']),
            trace_differs_from_default=record['trace_sha'] != study[row]['trace_sha'])
    passed = {k: sum(v['passed'][k] for v in per_row.values()) for k in ('default', 'overtake_right')}

    def count(key):
        return {k: sum(v['events'][k].get(key, 0) for v in per_row.values()) for k in ('default', 'overtake_right')}
    result = dict(schema=SCHEMA, step=STEP, phase=PHASE, background=BACKGROUND, simulator='SUMO (libsumo); no physics',
                  charge=json.loads((OUT / 'charge.json').read_text()) if (OUT / 'charge.json').exists() else None,
                  rows=per_row, passed=passed, row_count=len(per_row),
                  fixed_by_the_option=sorted(int(r) for r, v in per_row.items() if v['passed']['overtake_right']),
                  collisions=count('collisions'), emergencies=count('emergencies'),
                  new_emergency_rows=sorted(int(r) for r, v in per_row.items() if v['events']['overtake_right'].get(
                      'emergencies') and not v['events']['default'].get('emergencies')),
                  rows_with_sumo_emergency_braking=sorted(int(r) for r, v in per_row.items() if v['native_emergencies']),
                  traces_differing_from_default=sum(v['trace_differs_from_default'] for v in per_row.values()),
                  reading='report only: no row is adopted, and nothing recorded changes')
    (OUT / 'report.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('resolve', 'run', 'report'))
    args = parser.parse_args(argv)
    if args.command == 'resolve':
        resolved = resolve()
        R.check_limits(resolved)
        form = R.write_slim(CONFIG, resolved)
        print(json.dumps(dict(config=CONFIG.relative_to(ROOT).as_posix(), resolved_sha256=form['resolved_sha256'],
                              tasks=len(resolved['batches'][0]['tasks']), failing_rows=resolved['failing_rows'],
                              charge=resolved['charge']), indent=1))
    else:
        result = run() if args.command == 'run' else report()
        print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, indent=1))


if __name__ == '__main__':
    main()
