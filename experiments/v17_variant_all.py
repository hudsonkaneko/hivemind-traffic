"""Decision v17-7 ("Score all merges", December 2, 2026): expert v11 on all 240 study merge rows with the background
cars driven by the 'eidm-cah' variant (decision v17-3; experiments/v15_pool.EIDM_CAH), scored apart as a second
background. Charged to the shared study ledger as phase v17-7, capped at CAP_S. The study total rises by RAISE_S
(experiments/v16_benchmark.STUDY_RAISE_S), the raise the option came with.

One step, 'all-merges' (its own committed slim configuration, ledger segment, lock and output folder under
outputs/highway-merge-v17/variant/, run once):
- expert v11 on the 240 study merge rows (documentation/evidence/v17-merge/baseline/baseline.json: 8 cases of 30
  rows); their IDM runs are study-01's, and that file holds their option-1 verdicts;
- expert v3's parity row on the recorded 'idm' background (experiments/v16_benchmark's), so a recorded run still
  reproduces with this code.
The 25 rows that step 'variant' ran with v11 run again: their traces must equal that step's (the variant's repeat
check). Every run is graded by the benchmark's option-1 pipeline (experiments/v16_benchmark.grade_records). Nothing
here changes a recorded result, the gate, the expert or the recorded background. The rule for reading the result is
fixed in plan v17 ("Decision v17-7: all merges under the variant") before the run; `reading` applies it.

usage: python experiments/v17_variant_all.py resolve|run|report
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
from experiments import v17_ceiling as C                # noqa: E402
from experiments import v17_variant as VV               # noqa: E402

P = V.P
SCHEMA = 'highway_merge_v17_variant_all_v01'
PHASE = 'v17-7'
STEP = 'all-merges'
CAP_S = 200.
RAISE_S = 50.                     # added to experiments/v16_benchmark.STUDY_RAISE_S with this step
ALLOWANCE = dict(decisions=1_000_000, seconds=CAP_S)
BACKGROUND = VV.BACKGROUND
ROW_SET = C.ROW_SET
CONFIG = B.CONFIG_DIR / 'v17-variant-all-merges.json'
EVIDENCE = ROOT / 'documentation/evidence/v17-merge/variant-all'
CASES, ROWS_PER_CASE = 8, 30
CHANGE_LINE = 12                  # 5% of the 240 rows: the rule's line (plan v17, decision v17-7)
AUTHORIZATION = ('The user\'s answer to decision v17-7, "Score all merges" (December 2, 2026), to the option put as '
                 '"expert v11 on all 240 study merge rows, scored apart as a second background. That\'s about 204 s at '
                 'this run\'s rate, so it needs a raise of at least about 50 s." The 50 s raise is taken with it '
                 '(experiments/v16_benchmark.STUDY_RAISE_S); the phase cap, 200 s, stays under the 204 s quoted. '
                 'Standing direction "stop fucking pinging just do what you think". No held-out row is run; the gate, '
                 'the expert, the recorded background and every recorded verdict are unchanged (decision v16-16).')
SOURCES = VV.SOURCES + ('experiments/v17_variant_all.py',)


def out_dir():
    return VV.OUT_ROOT / STEP


def baseline():
    return json.loads((C.BASELINE / 'baseline.json').read_text(encoding='utf-8'))


def merge_rows():
    """The 240 study merge rows (step A2's baseline of study-01: 8 cases of 30)."""
    data = baseline()
    rows = sorted(int(r) for r in data['per_row'])
    cases = {}
    for r in rows:
        cases.setdefault(data['per_row'][str(r)]['case'], []).append(r)
    if len(rows) != data['merge_rows'] or len(cases) != CASES or {len(v) for v in cases.values()} != {ROWS_PER_CASE}:
        raise ValueError(f'The baseline is not {CASES} merge cases of {ROWS_PER_CASE} rows')
    return rows


def tasks():
    out = [dict(row_set=ROW_SET, row=r, driver=V.V11, part='merge') for r in merge_rows()]
    out.append(dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3', background='idm'))
    return out


def repeat_traces():
    """{row: trace hash} of v11's runs in step 'variant' (its 25 sampled rows): this step runs them again."""
    return {row: r['trace_sha'] for (driver, row), r in C._first(VV.out_dir(), V.V11).items()}


def pace():
    """The two measured paces these episodes are estimated with:
    - study: study-01's charged clock seconds per worker second (the same rows and driver, on IDM);
    - variant: step 'variant''s charged clock seconds per worker second, and its v11 episodes' worker seconds over
      study-01's for the same rows (this pool and background, measured today)."""
    def clock_per_worker(directory):
        charge = json.loads((Path(directory) / 'charge.json').read_text(encoding='utf-8'))
        return charge['charged_seconds'] / charge['worker_seconds']
    study = C.study_records()
    pairs = [(study[row]['seconds'], r['seconds']) for (driver, row), r in C._first(VV.out_dir(), V.V11).items()]
    return dict(study_clock_per_worker_s=clock_per_worker(C.STUDY_RUN),
                variant_clock_per_worker_s=clock_per_worker(VV.out_dir()),
                variant_episode_time_ratio=sum(b for _, b in pairs) / sum(a for a, _ in pairs), ratio_rows=len(pairs))


def resolve():
    from traffic import highway_flow_contract as Fc
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    from experiments import v15_ledger as L
    cfg = contract.build_config(B.ROUND_INDEX)
    built = V.study_rows(cfg)
    dev = v15_benchmark.development_rows(cfg)
    batch = tasks()
    study = C.study_records()
    baseline_v3 = B._baseline_records()

    def recorded(t):
        return baseline_v3[B.PARITY_ROW] if t.get('parity') else study[t['row']]
    decisions = [recorded(t)['decisions'] for t in batch]
    horizons = [(dev if t['row_set'] == B.DEV else built)[t['row']]['horizon_steps'] for t in batch]
    canary = min(range(len(batch)), key=lambda i: (horizons[i], i))
    if batch[canary].get('parity'):
        raise ValueError('The canary would be the parity row; it must be a variant run')
    expected = sum(decisions) + decisions[canary]
    worker = sum(recorded(t)['seconds'] for t in batch) + recorded(batch[canary])['seconds']
    rates = pace()
    longest = B.START_S + max(recorded(t)['seconds'] for t in batch) + B.SETTLE_S
    cautious = worker * rates['study_clock_per_worker_s']
    likely = worker * rates['variant_episode_time_ratio'] * rates['variant_clock_per_worker_s']
    clock = max(cautious, longest)
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + B.STUDY_RAISE_S + hivemind
    used = totals['v15'].get(PHASE, dict(segments=0, decisions=0, seconds=0.))
    study_left = total_wall - totals['total']
    seconds_left = min(study_left, ALLOWANCE['seconds'] - used['seconds'])
    charge = dict(expected_decisions=expected, projected_decisions=round(R.projected(expected)),
                  expected_episodes=len(batch) + 1, expected_clock_seconds=round(clock, 1),
                  likely_clock_seconds=round(likely, 1),
                  reserve_seconds=round(max(0., min(clock * 1.6 + 30., seconds_left)), 3), guard_margin=R.MARGIN,
                  decisions_left=ALLOWANCE['decisions'] - used['decisions'], seconds_left=round(seconds_left, 3),
                  phase_used=dict(segments=used['segments'], decisions=used['decisions'],
                                  seconds=round(used['seconds'], 3)),
                  study_seconds_left=round(study_left, 3), total_wall_seconds=total_wall, raise_seconds=RAISE_S,
                  raise_in='experiments/v16_benchmark.STUDY_RAISE_S (decision v17-7)',
                  estimate_source=dict(
                      per_row='expert v11\'s decisions and worker seconds in study-01 (expert v3\'s in Phase 2 run 3 '
                              'for the parity row)',
                      worker_seconds=round(worker, 1),
                      expected=('the worker seconds at study-01\'s charged clock per worker second (the cautious '
                                'pace); the quoted 204 s counted episodes at step variant\'s cost per episode, and '
                                'these rows average fewer decisions'),
                      likely='the same at step variant\'s pace, measured today on the 25 rows both runs share',
                      pace={k: round(v, 4) for k, v in rates.items()},
                      longest_episode_seconds=round(longest, 1),
                      canary=dict(task=canary, row=batch[canary]['row'], driver=batch[canary]['driver'])))
    data = baseline()
    per_case = {}
    for t in batch:
        if not t.get('parity'):
            case = data['per_row'][str(t['row'])]['case']
            per_case.setdefault(case, dict(rows=0, idm_passed=0))
            per_case[case]['rows'] += 1
            per_case[case]['idm_passed'] += bool(data['per_row'][str(t['row'])]['option_1'])
    return dict(schema=SCHEMA, step=STEP, phase=PHASE, row_set=ROW_SET, round_index=B.ROUND_INDEX,
                backend='libsumo', workers=B.WORKERS, priority=B.PRIORITY, mode='validate', allowance=ALLOWANCE,
                backgrounds=dict(runs=BACKGROUND, parity_row='idm'),
                background_settings=dict(model=BACKGROUND, vtype_attributes=P.EIDM_CAH,
                                         profiles=list(P.BACKGROUND_PROFILES), ours='unchanged (Krauss)'),
                merge_rows=dict(count=len(batch) - 1, source='documentation/evidence/v17-merge/baseline/baseline.json',
                                idm_passed=data['merge_rows_passed'], per_case=per_case),
                repeat=dict(rows=sorted(repeat_traces()), source='outputs/highway-merge-v17/variant/variant'),
                rule=dict(change_line=CHANGE_LINE, reading='plan v17, decision v17-7'),
                sources={p: Fc.file_digest(ROOT / p) for p in SOURCES},
                rows=[dict(row=t['row'], driver=t['driver'], case=(dev if t['row_set'] == B.DEV else built)[t['row']]
                           ['case']['id']) for t in batch],
                batches=[dict(tasks=batch, expected_decisions=expected)],
                parity=dict(driver=B.EXPERT_V3, row=B.PARITY_ROW, report_sha=baseline_v3[B.PARITY_ROW]['report_sha'],
                            trace_sha=baseline_v3[B.PARITY_ROW]['trace_sha'], source=B.BASELINE, background='idm'),
                charge=charge, authorization=AUTHORIZATION, simulator='SUMO (libsumo); no physics',
                grading='option 1 (decision v16-7), as experiments/v16_benchmark.grade_records applies it',
                held_out='none: study rows only (v16-study), never a held-out row',
                scoring='a second background: scored apart, never mixed with a recorded result')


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

def reading(changed, net):
    """The reading fixed in plan v17 before the run (decision v17-7): `changed` rows have another verdict under the
    variant than under IDM, and `net` is the variant's passes minus IDM's."""
    if changed <= CHANGE_LINE:
        return ('holds: at most 12 of the 240 rows change verdict; the IDM score stands, with the variant\'s beside it '
                'as a robustness check')
    if abs(net) <= CHANGE_LINE:
        return ('the total holds, the rows don\'t: more than 12 rows change verdict but the totals differ by at most '
                '12; both totals are quoted, and which rows fail depends on the background')
    return ('depends on the background: the totals differ by more than 12 rows; both scores are quoted as equals, '
            'never one alone')


def _events(record):
    return {k: v for k, v in record['events'].items() if v}


def report():
    out = out_dir()
    data = baseline()
    records = C._first(out)
    graded = C.grade(out)
    study = C.study_records()
    repeat = repeat_traces()
    rows, per_case = {}, {}
    for row in merge_rows():
        g, record, idm = graded[(V.V11, row)], records[(V.V11, row)], data['per_row'][str(row)]
        if g['case'] != idm['case']:
            raise ValueError(f'Row {row}: case {g["case"]} here, {idm["case"]} in the baseline')
        gates = C.gate_detail(Path(record['directory']))
        rows[str(row)] = dict(
            case=g['case'], passed=dict(idm=idm['option_1'], variant=g['passed']),
            failures=dict(idm=idm['failures'], variant=g['failures']),
            cars=dict(idm=idm['cars'], variant=g['cars']), events=dict(idm=_events(study[row]), variant=g['events']),
            native_emergencies=gates['native_emergencies'], failed_gates=gates['per_car'],
            decisions=dict(idm=study[row]['decisions'], variant=record['decisions']),
            trace_differs_from_idm=record['trace_sha'] != study[row]['trace_sha'],
            repeat_matches=None if row not in repeat else record['trace_sha'] == repeat[row])
        c = per_case.setdefault(g['case'], dict(rows=0, idm=0, variant=0))
        c['rows'] += 1
        c['idm'] += bool(idm['option_1'])
        c['variant'] += bool(g['passed'])
    passed = {k: sum(v['passed'][k] for v in rows.values()) for k in ('idm', 'variant')}
    broken = sorted(int(r) for r, v in rows.items() if v['passed']['idm'] and not v['passed']['variant'])
    fixed = sorted(int(r) for r, v in rows.items() if v['passed']['variant'] and not v['passed']['idm'])
    net = passed['variant'] - passed['idm']
    repeated = {r: rows[str(r)]['repeat_matches'] for r in sorted(repeat)}

    def safety(key):
        return {k: sum(v['events'][k].get(key, 0) for v in rows.values()) for k in ('idm', 'variant')}
    result = dict(schema=SCHEMA, step=STEP, phase=PHASE, background=BACKGROUND, simulator='SUMO (libsumo); no physics',
                  charge=json.loads((out / 'charge.json').read_text()) if (out / 'charge.json').exists() else None,
                  rows=rows, per_case=per_case, passed=passed, merge_rows=len(rows), net=net,
                  changed=len(broken) + len(fixed), broken_by_the_variant=broken, passing_only_under_the_variant=fixed,
                  reading=reading(len(broken) + len(fixed), net),
                  repeat=dict(rows=len(repeated), matched=sum(bool(v) for v in repeated.values()),
                              differing=sorted(r for r, v in repeated.items() if not v)),
                  collisions=safety('collisions'), emergencies=safety('emergencies'),
                  rows_with_sumo_emergency_braking=sorted(int(r) for r, v in rows.items() if v['native_emergencies']),
                  traces_differing_from_idm=sum(v['trace_differs_from_idm'] for v in rows.values()))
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
                              tasks=len(resolved['batches'][0]['tasks']), merge_rows=resolved['merge_rows'],
                              repeat=len(resolved['repeat']['rows']), charge=resolved['charge']), indent=1))
    else:
        result = run() if args.command == 'run' else report()
        print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, indent=1))


if __name__ == '__main__':
    main()
