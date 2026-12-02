"""Decision v17-3 ("Test traffic variant", December 2, 2026): plan v17's Phase B rows, and a sample of study merge
rows that pass today, with the background cars driven by the 'eidm-cah' variant (experiments/v15_pool.EIDM_CAH: SUMO's
EIDM reduced to the Improved IDM plus Treiber and Kesting's constant-acceleration heuristic, a driver that doesn't
over-brake when a car cuts in at a speed it can follow). Charged to the shared study ledger as phase v17-3, capped at
CAP_S of the 225.2 s of study time left; no raise.

One step, 'variant' (its own committed slim configuration, ledger segment, lock and output folder under
outputs/highway-merge-v17/variant/, run once):
- expert v12 on the 13 Phase B rows (their IDM runs are b-checks' v12 base runs);
- Phase B's candidates on the 9 rows of causes 1 and 2 (I-110 rows 70, 84, 266, 294, 392 and 406; yield rows 106, 276
  and 304): candidates 1-5, and candidate 7 on row 106, with Phase B's driver ids (experiments/v17_branch.py);
- expert v11 on 25 LA merge rows that pass under option 1 today (5 per LA case, drawn with SAMPLE_SEED): v11's
  study-01 runs are their IDM record;
- expert v3's parity row on the recorded 'idm' background (experiments/v16_benchmark's), so a recorded run still
  reproduces with this code.
Every run is graded by the benchmark's option-1 pipeline (experiments/v16_benchmark.grade_records). The variant's
scores are kept apart: nothing here changes a recorded result, the gate or the expert. The test-road check that came
first, uncharged, is experiments/v17_cut_in_check.py. The rule for reading the result is fixed in plan v17 ("Decision
v17-3: the traffic variant") before the run.

usage: python experiments/v17_variant.py resolve|run|report
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_runner as R                 # noqa: E402
from experiments import v16_benchmark as B              # noqa: E402
from experiments import v16_pool as V                   # noqa: E402
from experiments import v17_branch as BR                # noqa: E402
from experiments import v17_ceiling as C                # noqa: E402

P = V.P
SCHEMA = 'highway_merge_v17_variant_v01'
PHASE = 'v17-3'
STEP = 'variant'
CAP_S = 120.
ALLOWANCE = dict(decisions=1_000_000, seconds=CAP_S)
BACKGROUND = 'eidm-cah'
ROW_SET = C.ROW_SET
OUT_ROOT = ROOT / 'outputs/highway-merge-v17/variant'
EVIDENCE = ROOT / 'documentation/evidence/v17-merge/variant'
CONFIG = B.CONFIG_DIR / 'v17-variant.json'
TARGET_ROWS = (70, 84, 266, 294, 392, 406, 106, 276, 304)       # causes 1 and 2 (the ceiling evidence's README)
CAUSES = {70: 'I-110: nearby braking only', 84: 'I-110: nearby braking only', 266: 'I-110: nearby braking only',
          294: 'I-110: nearby braking only', 392: 'I-110: nearby braking only', 406: 'I-110: nearby braking only',
          106: 'yield: SUMO emergency braking when going early',
          276: 'yield: SUMO emergency braking when going early; headway under 1.5 s',
          304: 'yield: SUMO emergency braking when going early',
          112: 'the car ahead sets the speed', 176: 'the car ahead sets the speed',
          220: 'headway under 1.5 s after the merge', 302: 'the fix moves to our next car'}
LA_CASES = ('v05-validation-i110-merge', 'v12-val-la-nb-pasadena-model-merge-8of16-medium',
            'v12-val-la-nb-pasadena-model-merge-focused-1of16-medium', 'v12-val-la-sb-adams-model-merge-8of16-medium',
            'v12-val-la-sb-adams-model-merge-focused-1of16-medium')
SAMPLE_PER_CASE, SAMPLE_SEED = 5, 20261202
RATE_STEPS = ('b-checks', 'b-search', 'b-fix')    # measured decisions per charged second; the slowest is used
AUTHORIZATION = ('The user\'s answer to decision v17-3, "Test traffic variant" (December 2, 2026), to the option put '
                 'as "a SUMO background driver that doesn\'t brake hard for cut-ins ... scored separately, so it never '
                 'mixes with today\'s numbers" (plan v17: Treiber and Kesting\'s ACC model). Standing direction "stop '
                 'fucking pinging just do what you think": the cap, 120 s of the 225.2 s of study time left, is the '
                 'main session\'s choice; no raise. No held-out row is run; the gate, the expert and every recorded '
                 'verdict are unchanged (decision v16-16).')
SOURCES = C.SOURCES + ('experiments/v17_variant.py', 'experiments/v17_cut_in_check.py', 'experiments/v15_pool.py',
                       'experiments/v15_runner.py')


def out_dir():
    return OUT_ROOT / STEP


def sample_rows():
    """5 rows per LA merge case that pass under option 1 in step A2's baseline (expert v11, study-01), drawn with
    SAMPLE_SEED; none of them is a Phase B row."""
    import numpy as np
    data = json.loads((C.BASELINE / 'baseline.json').read_text(encoding='utf-8'))
    rng = np.random.default_rng(SAMPLE_SEED)
    chosen = []
    for case in LA_CASES:
        passing = sorted(int(r) for r, v in data['per_row'].items() if v['case'] == case and v['option_1'])
        chosen += sorted(int(x) for x in rng.choice(passing, SAMPLE_PER_CASE, replace=False))
    if set(chosen) & set(data['phase_b_rows']):
        raise ValueError('A sampled row is a Phase B row')
    return chosen


def tasks():
    _, cars = C.baseline()
    out = [dict(row_set=ROW_SET, row=r, driver=V.V12, part='v12_phase_b') for r in sorted(cars)]
    out += [dict(t, part='candidate') for t in C.search_tasks() if t['row'] in TARGET_ROWS]
    out += [dict(row_set=ROW_SET, row=r, driver=V.V11, part='sample') for r in sample_rows()]
    out.append(dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3', background='idm'))
    return out


def measured_rate():
    """The slowest decisions-per-charged-second of Phase B's three runs (16 workers, the same pool and rows)."""
    rates = {}
    for step in RATE_STEPS:
        charge = json.loads((C.out_dir(step) / 'charge.json').read_text(encoding='utf-8'))
        rates[step] = charge['decisions'] / charge['charged_seconds']
    return min(rates.values()), {k: round(v, 1) for k, v in rates.items()}


def resolve():
    from traffic import highway_flow_contract as Fc
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    from experiments import v15_ledger as L
    cfg = contract.build_config(B.ROUND_INDEX)
    built = V.study_rows(cfg)
    dev = v15_benchmark.development_rows(cfg)
    data, cars = C.baseline()
    batch = tasks()
    study = C.study_records()
    baseline_v3 = B._baseline_records()
    decisions = [baseline_v3[B.PARITY_ROW]['decisions'] if t.get('parity') else study[t['row']]['decisions']
                 for t in batch]
    horizons = [(dev if t['row_set'] == B.DEV else built)[t['row']]['horizon_steps'] for t in batch]
    canary = min(range(len(batch)), key=lambda i: (horizons[i], i))
    if batch[canary].get('parity'):
        raise ValueError('The canary would be the parity row; it must be a variant run')
    expected = sum(decisions) + decisions[canary]
    rate, rates = measured_rate()
    longest = B.START_S + max(decisions) * C.BRANCH_COST / B.PER_WORKER_RATE + B.SETTLE_S
    clock = max(expected / rate, longest)
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + B.STUDY_RAISE_S + hivemind
    used = totals['v15'].get(PHASE, dict(segments=0, decisions=0, seconds=0.))
    study_left = total_wall - totals['total']
    seconds_left = min(study_left, ALLOWANCE['seconds'] - used['seconds'])
    charge = dict(expected_decisions=expected, projected_decisions=round(R.projected(expected)),
                  expected_episodes=len(batch) + 1, expected_clock_seconds=round(clock, 1),
                  reserve_seconds=round(max(0., min(clock * 1.6 + 30., seconds_left)), 3), guard_margin=R.MARGIN,
                  decisions_left=ALLOWANCE['decisions'] - used['decisions'], seconds_left=round(seconds_left, 3),
                  phase_used=dict(segments=used['segments'], decisions=used['decisions'],
                                  seconds=round(used['seconds'], 3)),
                  study_seconds_left=round(study_left, 3), total_wall_seconds=total_wall, raise_needed=False,
                  estimate_source=dict(per_row='expert v11\'s decisions in study-01 (expert v3\'s in Phase 2 run 3 '
                                               'for the parity row)',
                                       rate=dict(used_decisions_per_charged_second=round(rate, 1), measured=rates,
                                                 note='the slowest of Phase B\'s three runs on this pool'),
                                       longest_episode_seconds=round(longest, 1),
                                       canary=dict(task=canary, row=batch[canary]['row'],
                                                   driver=batch[canary]['driver'])))
    parts = {}
    for t in batch:
        parts[t.get('part', 'parity')] = parts.get(t.get('part', 'parity'), 0) + 1
    return dict(schema=SCHEMA, step=STEP, phase=PHASE, row_set=ROW_SET, round_index=B.ROUND_INDEX,
                backend='libsumo', workers=B.WORKERS, priority=B.PRIORITY, mode='validate', allowance=ALLOWANCE,
                backgrounds=dict(runs=BACKGROUND, parity_row='idm'),
                background_settings=dict(model=BACKGROUND, vtype_attributes=P.EIDM_CAH,
                                         profiles=list(P.BACKGROUND_PROFILES), ours='unchanged (Krauss)'),
                phase_b_rows=sorted(cars), target_rows=list(TARGET_ROWS),
                causes={str(r): CAUSES[r] for r in sorted(cars)},
                subjects={str(r): a for r, a in sorted(cars.items())},
                sample=dict(rows=sample_rows(), per_case=SAMPLE_PER_CASE, seed=SAMPLE_SEED, cases=list(LA_CASES),
                            source='documentation/evidence/v17-merge/baseline/baseline.json (option_1 true)'),
                parts=parts,
                sources={p: Fc.file_digest(ROOT / p) for p in SOURCES},
                rows=[dict(row=t['row'], driver=t['driver'], case=(dev if t['row_set'] == B.DEV else built)[t['row']]
                           ['case']['id']) for t in batch],
                batches=[dict(tasks=batch, expected_decisions=expected)],
                parity=dict(driver=B.EXPERT_V3, row=B.PARITY_ROW, report_sha=baseline_v3[B.PARITY_ROW]['report_sha'],
                            trace_sha=baseline_v3[B.PARITY_ROW]['trace_sha'], source=B.BASELINE, background='idm'),
                charge=charge, authorization=AUTHORIZATION, simulator='SUMO (libsumo); no physics',
                grading='option 1 (decision v16-7), as experiments/v16_benchmark.grade_records applies it',
                held_out='none: study rows only (v16-study), never a held-out row',
                scoring='a variant: scored apart, never mixed with a recorded result')


def run():
    resolved = json.loads(json.dumps(resolve()))
    sha = R.pin(CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    out = out_dir()
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: the step runs once')
    R.write_resolved(out, resolved)
    log = R.Log(out / 'variant-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The learner does not run at {B.PRIORITY} priority')
    with R.session(resolved, sha, out, phase=PHASE, decision_allowance=ALLOWANCE['decisions']) as session:
        session.segment['v17_step'] = STEP
        with P.WorkerPool(B.WORKERS, out, backend='libsumo', round_index=B.ROUND_INDEX, priority=B.PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {PHASE} step {STEP}'
            result, _ = R.dispatch(session, pool, batch['tasks'], index=0, run=f'v17-{STEP}', background=BACKGROUND,
                                   projected=R.projected(batch['expected_decisions']))
            log(dict(step=STEP, clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            parity = next(r for r, t in zip(result.records, batch['tasks']) if t.get('parity'))
            want = resolved['parity']
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise B.ParityMismatch(f'Expert v3 on row {B.PARITY_ROW} differs from {B.BASELINE}')
            if parity['fields']['background'] != 'idm':
                raise ValueError('The parity row did not run on the recorded background')
    R.write_charge(out, session)
    return report()


# --------------------------------------------------------------------------- the report

def rule(found):
    """The reading of the result, fixed in plan v17 before the run: rows found among the 9 of causes 1 and 2."""
    if found >= 5:
        return 'at least 5 of the 9 found: the IDM background\'s over-braking on cut-ins explains most of causes 1 and 2'
    if found >= 1:
        return '1 to 4 of the 9 found: it explains some of causes 1 and 2; the other rows\' causes are written up'
    return 'none of the 9 found: it explains none of causes 1 and 2'


def _run_entry(graded, records, driver, row, subject, case):
    g = graded[(driver, row)]
    directory = Path(records[(driver, row)]['directory'])
    reasons, detail = (['passed'], None) if g['passed'] else C.why(directory, subject, g, case)
    car = g['cars'].get(subject)
    return dict(driver=driver, passed=g['passed'], failures=g['failures'], events=g['events'], reasons=reasons,
                speed_match=None if car is None else car['speed_match'],
                neighbor_min=None if car is None else car['neighbor_min'], anatomy=detail,
                braking=C.braking_summary(directory, subject), gates=C.gate_detail(directory),
                binding=C.binding(directory, subject) if driver.startswith(BR.PREFIX) else None,
                trace_sha=records[(driver, row)]['trace_sha'])


def report():
    out = out_dir()
    resolved = json.loads((out / 'resolved-config.json').read_text(encoding='utf-8'))
    records = C._first(out)
    graded = C.grade(out)
    data, cars = C.baseline()
    idm_v12 = C.grade(C.out_dir('b-checks'))
    idm_records = C._first(C.out_dir('b-checks'), V.V12)
    idm_search, _ = C.search_graded()
    rows, found = {}, {}
    for row, subject in sorted(cars.items()):
        case = data['per_row'][str(row)]['case']
        entry = dict(case=case, subject=subject, cause=CAUSES[row], target=row in TARGET_ROWS,
                     v12=_run_entry(graded, records, V.V12, row, subject, case),
                     v12_idm=dict(passed=idm_v12[(V.V12, row)]['passed'], failures=idm_v12[(V.V12, row)]['failures'],
                                  gates=C.gate_detail(Path(idm_records[(V.V12, row)]['directory'])),
                                  braking=C.braking_summary(Path(idm_records[(V.V12, row)]['directory']), subject)))
        order = [(V.V12, 'v12')]
        if row in TARGET_ROWS:
            entry['candidates'] = {}
            for t in sorted((t for t in C.search_tasks() if t['row'] == row),
                            key=lambda t: t['candidate'] if t['candidate'] != 7 else 99):
                entry['candidates'][str(t['candidate'])] = dict(
                    _run_entry(graded, records, t['driver'], row, subject, case),
                    idm=dict(passed=idm_search[(t['driver'], row)]['passed'],
                             failures=idm_search[(t['driver'], row)]['failures']))
                order.append((t['driver'], f"c{t['candidate']}"))
        entry['found_by'] = next((name for driver, name in order if graded[(driver, row)]['passed']), None)
        if entry['found_by']:
            found[row] = entry['found_by']
        rows[str(row)] = entry
    study = C.study_records()
    sample = {}
    for row in resolved['sample']['rows']:
        g = graded[(V.V11, row)]
        sample[str(row)] = dict(case=g['case'], passed=g['passed'], failures=g['failures'], events=g['events'],
                                cars={a: dict(speed_match=c['speed_match'], neighbor_min=c['neighbor_min'],
                                              neighbor_below_3=c['neighbor_below_3'], stop_s=c['stop_s'])
                                      for a, c in g['cars'].items()},
                                gates=C.gate_detail(Path(records[(V.V11, row)]['directory'])),
                                trace_differs_from_idm=records[(V.V11, row)]['trace_sha'] != study[row]['trace_sha'])
    target_found = sorted(r for r in found if r in TARGET_ROWS)
    result = dict(schema=SCHEMA, step=STEP, phase=PHASE, background=BACKGROUND, simulator='SUMO (libsumo); no physics',
                  charge=json.loads((out / 'charge.json').read_text()) if (out / 'charge.json').exists() else None,
                  rows=rows, found={str(r): k for r, k in sorted(found.items())},
                  target_found=target_found, target_found_count=len(target_found), target_rows=len(TARGET_ROWS),
                  other_found=sorted(r for r in found if r not in TARGET_ROWS),
                  rule=rule(len(target_found)), sample=sample,
                  sample_failing=sorted(int(r) for r, v in sample.items() if not v['passed']),
                  sample_rows=len(sample),
                  v12_emergencies=dict(  # SUMO's emergency brakings in v12's runs of the 13 rows, by background
                      variant=sum(len(v['v12']['gates']['native_emergencies']) for v in rows.values()),
                      idm=sum(len(v['v12_idm']['gates']['native_emergencies']) for v in rows.values())))
    (out / 'report.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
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
                              tasks=len(resolved['batches'][0]['tasks']), parts=resolved['parts'],
                              sample=resolved['sample']['rows'], charge=resolved['charge']), indent=1))
    else:
        result = run() if args.command == 'run' else report()
        print(json.dumps({k: v for k, v in result.items() if k not in ('rows', 'sample')}, indent=1))


if __name__ == '__main__':
    main()
