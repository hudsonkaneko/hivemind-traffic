"""Decision v17-10 (the user's "allow passing on the right", December 2, 2026): expert v11 on the study merge rows with
SUMO started with --lanechange.overtake-right true (background 'idm-overtake-right', experiments/v15_pool.SUMO_OPTIONS),
scored apart from the recorded results. The routes, background drivers and our cars are as recorded; only SUMO's
rule against passing a slower car on its right above 60 km/h is off, for every car.

Two steps, each its own committed slim configuration, ledger segment, lock and output folder under
outputs/highway-merge-v17/overtake-right/, run once, phase v17-10:
- 'all-merges': expert v11 on the 240 study merge rows (documentation/evidence/v17-merge/baseline/baseline.json),
  plus expert v3's parity row on the recorded background;
- 'i110': the same on the 30 I-110 merge rows only (the cheaper option).
Neither fits the 19.0 s of study time left: a step runs only once the user approves its raise, which then goes into
experiments/v16_benchmark.STUDY_RAISE_S; until then check_fit refuses it. The code checks that came first, uncharged,
are experiments/v17_overtake_right_check.py ('a' failed its band check on a row without hard braking; 'b' passed).

Every run is graded by the benchmark's option-1 pipeline (experiments/v16_benchmark.grade_records). The reading is fixed
in plan v17 ("Decision v17-10") before any run; `reading` applies it. Nothing here changes a recorded result, the gate,
the expert or the recorded background.

usage: python experiments/v17_overtake_right.py resolve|run|report all-merges|i110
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
from experiments import v17_variant_all as VA           # noqa: E402

P = V.P
SCHEMA = 'highway_merge_v17_overtake_right_v01'
PHASE = 'v17-10'                # step i110 (decision v17-11)
PHASES = {'i110': PHASE, 'all-merges': 'v17-12'}   # all-merges is decision v17-12's, its own phase and cap
BACKGROUND = 'idm-overtake-right'
ROW_SET = C.ROW_SET
OUT_ROOT = ROOT / 'outputs/highway-merge-v17/overtake-right'
EVIDENCE = ROOT / 'documentation/evidence/v17-merge/overtake-right'
I110_CASE = 'v05-validation-i110-merge'
# The five I-110 rows decision v17-9 found failing only on SUMO's braking (the what-if: they pass every other check
# without those samples), and the sixth, row 266, which failed on its own as well.
TARGET_ROWS = (70, 84, 294, 392, 406)
OTHER_I110_FAILING = (266,)
CAP_MARGIN = 1.2                # a step's cap: its likely clock time times this, rounded up to 10 s
STEPS = ('all-merges', 'i110')
# Runs on this pool on December 2 (16 workers, below-normal priority, libsumo), each with its log holding the canary:
# their charged clock time beyond the schedule of their own episodes (schedule_seconds) is the start, stop and
# hand-off time a run adds. The estimate uses the largest.
CALIBRATION = (('outputs/highway-merge-v17/variant/all-merges', 'variant-log.jsonl'),
               ('outputs/highway-merge-v17/variant/variant', 'variant-log.jsonl'),
               ('outputs/highway-merge-v17/strong/s-search', 'strong-log.jsonl'),
               ('outputs/highway-merge-v17/ceiling/b-checks', 'ceiling-log.jsonl'))
AUTHORIZATION = ('The user\'s answer to decision v17-10, "allow passing on the right" (December 2, 2026), after decision '
                 'v17-9 found SUMO\'s rule against passing on the right behind 4 of the 6 I-110 braking rows. Standing '
                 'direction "stop fucking pinging just do what you think". A step runs only with the raise the user '
                 'approves for it. For step i110 the user answered "ok run the 110 test" (December 2, 2026); the '
                 'physics plan\'s unused study time leaves 186.1 s, so no further raise is made. For step '
                 'all-merges the user answered "Yes, run all 240" (December 2, 2026), a raise of 5.5 s. '
                 'No held-out row is run; the gate, the expert, the recorded background and every '
                 'recorded verdict are unchanged (decision v16-16).')
SOURCES = VA.SOURCES + ('experiments/v17_overtake_right.py', 'experiments/v17_overtake_right_check.py')


def out_dir(step):
    return OUT_ROOT / step


def config_path(step):
    return B.CONFIG_DIR / f'v17-overtake-right-{step}.json'


def rows(step):
    data = VA.baseline()
    merge = VA.merge_rows()
    if step == 'all-merges':
        return merge
    if step == 'i110':
        chosen = [r for r in merge if data['per_row'][str(r)]['case'] == I110_CASE]
        if len(chosen) != VA.ROWS_PER_CASE or not set(TARGET_ROWS + OTHER_I110_FAILING) <= set(chosen):
            raise ValueError('The I-110 merge rows are not the 30 expected')
        return chosen
    raise ValueError(f'Unknown step {step!r}')


def tasks(step):
    out = [dict(row_set=ROW_SET, row=r, driver=V.V11, part='merge') for r in rows(step)]
    out.append(dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3', background='idm'))
    return out


def row_seconds():
    """Each merge row's episode seconds in step 'all-merges' of decision v17-7 (outputs/highway-merge-v17/variant/
    all-merges): the same 240 rows, driver and pool, measured December 2."""
    return {row: r['seconds'] for (driver, row), r in C._first(VA.out_dir(), V.V11).items()}


def schedule_seconds(durations, canary, workers):
    """How long `durations` take in the pool's order (experiments/v15_pool.WorkerPool.run): the canary first, the
    others longest first, and the canary's re-run at the front of the queue once the canary is done, never on the
    canary's own worker (unless there is only one)."""
    import heapq
    pending = sorted((i for i in range(len(durations)) if i != canary), key=lambda i: (-durations[i], i))
    free = [(0., w) for w in range(workers)]
    heapq.heapify(free)
    t, canary_worker = heapq.heappop(free)
    canary_end = t + durations[canary]
    heapq.heappush(free, (canary_end, canary_worker))
    rerun, end = False, canary_end
    while pending or not rerun:
        t, w = heapq.heappop(free)
        if not rerun and (w != canary_worker or workers == 1) and (t >= canary_end or not pending):
            start, d, rerun = max(t, canary_end), durations[canary], True
        elif pending:
            start, d = t, durations[pending.pop(0)]
        else:
            continue            # the canary's own worker, with nothing left it may take
        heapq.heappush(free, (start + d, w))
        end = max(end, start + d)
    return end


def overheads():
    """{run: its charged clock seconds minus the schedule of its first attempts} for the CALIBRATION runs."""
    out = {}
    for folder, log in CALIBRATION:
        directory = ROOT / folder
        first = [r for r in C._jsonl(directory / 'results.jsonl') if r['attempt'] == 'first']
        keys = [x['canary']['key'] for x in C._jsonl(directory / log) if x.get('canary')]
        if len(keys) != 1:
            raise ValueError(f'{folder}: expected one logged canary, found {len(keys)}')
        canary = next(i for i, r in enumerate(first) if r['key'] == keys[0])
        charge = json.loads((directory / 'charge.json').read_text(encoding='utf-8'))
        out[folder] = round(charge['charged_seconds'] - schedule_seconds([r['seconds'] for r in first], canary,
                                                                         B.WORKERS), 1)
    return out


def resolve(step):
    from traffic import highway_flow_contract as Fc
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    from experiments import v15_ledger as L
    cfg = contract.build_config(B.ROUND_INDEX)
    built = V.study_rows(cfg)
    dev = v15_benchmark.development_rows(cfg)
    batch = tasks(step)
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
    seconds = row_seconds()
    durations = [recorded(t)['seconds'] if t.get('parity') else seconds[t['row']] for t in batch]
    schedule = schedule_seconds(durations, canary, B.WORKERS)
    measured = overheads()
    likely = schedule + max(measured.values())
    cap = math.ceil(likely * CAP_MARGIN / 10.) * 10.
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + B.STUDY_RAISE_S + hivemind
    used = totals['v15'].get(PHASES[step], dict(segments=0, decisions=0, seconds=0.))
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
                  raise_in='experiments/v16_benchmark.STUDY_RAISE_S, only with the user\'s approval',
                  estimate_source=dict(
                      per_row='expert v11\'s decisions in study-01, and its episode seconds in decision v17-7\'s step '
                              'all-merges (the same rows, driver and pool, measured December 2); expert v3\'s in '
                              'Phase 2 run 3 for the parity row',
                      worker_seconds=round(sum(durations) + durations[canary], 1),
                      schedule_seconds=round(schedule, 1), overheads=measured,
                      likely='the schedule of these episodes in the pool\'s order plus the largest overhead measured',
                      cap=f'likely x {CAP_MARGIN}, rounded up to 10 s',
                      canary=dict(task=canary, row=batch[canary]['row'], driver=batch[canary]['driver'])))
    data = VA.baseline()
    per_case = {}
    for t in batch:
        if not t.get('parity'):
            case = data['per_row'][str(t['row'])]['case']
            per_case.setdefault(case, dict(rows=0, idm_passed=0))
            per_case[case]['rows'] += 1
            per_case[case]['idm_passed'] += bool(data['per_row'][str(t['row'])]['option_1'])
    return dict(schema=SCHEMA, step=step, phase=PHASES[step], row_set=ROW_SET, round_index=B.ROUND_INDEX,
                backend='libsumo', workers=B.WORKERS, priority=B.PRIORITY, mode='validate',
                allowance=dict(decisions=1_000_000, seconds=cap),
                backgrounds=dict(runs=BACKGROUND, parity_row='idm'),
                background_settings=dict(model=BACKGROUND, sumo_option=list(P.SUMO_OPTIONS[BACKGROUND]),
                                         routes='as recorded (IDM background profiles)', ours='unchanged (Krauss)'),
                merge_rows=dict(count=len(batch) - 1, source='documentation/evidence/v17-merge/baseline/baseline.json',
                                idm_passed=sum(v['idm_passed'] for v in per_case.values()), per_case=per_case),
                target_rows=list(TARGET_ROWS), other_i110_failing=list(OTHER_I110_FAILING),
                rule=dict(reading='plan v17, decision v17-10', change_line=VA.CHANGE_LINE),
                code_checks=['documentation/evidence/v17-merge/overtake-right/code-check.json',
                             'documentation/evidence/v17-merge/overtake-right/code-check-b.json'],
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


def run(step):
    resolved = json.loads(json.dumps(resolve(step)))
    sha = R.pin(config_path(step), resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    out = out_dir(step)
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: the step runs once')
    R.write_resolved(out, resolved)
    log = R.Log(out / 'overtake-right-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The learner does not run at {B.PRIORITY} priority')
    with R.session(resolved, sha, out, phase=PHASES[step], decision_allowance=resolved['allowance']['decisions']) as session:
        session.segment['v17_step'] = step
        with P.WorkerPool(B.WORKERS, out, backend='libsumo', round_index=B.ROUND_INDEX, priority=B.PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {PHASES[step]} step {step}'
            result, _ = R.dispatch(session, pool, batch['tasks'], index=0, run=f'v17-overtake-right-{step}',
                                   background=BACKGROUND, projected=R.projected(batch['expected_decisions']))
            log(dict(step=step, clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            parity = next(r for r, t in zip(result.records, batch['tasks']) if t.get('parity'))
            want = resolved['parity']
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise B.ParityMismatch(f'Expert v3 on row {B.PARITY_ROW} differs from {B.BASELINE}')
            if parity['fields']['background'] != 'idm':
                raise ValueError('The parity row did not run on the recorded background')
    R.write_charge(out, session)
    return report(step)


# --------------------------------------------------------------------------- the report

def reading(step, target_passed, new_collisions, new_emergency_rows, changed, net):
    """The reading fixed in plan v17 before any run (decision v17-10)."""
    out = dict(target=f'{target_passed} of the {len(TARGET_ROWS)} rows decision v17-9 named pass with passing on the '
                      'right allowed')
    if new_collisions or new_emergency_rows:
        out['adopt'] = ('no: the setting adds a collision or SUMO emergency braking on a row that had none; nothing is '
                        'adopted and those rows are written up')
    elif step == 'all-merges':
        out['adopt'] = ('yes: no new collision or SUMO emergency braking; passing on the right becomes the background '
                        'for this track\'s later merge runs, and both totals are quoted (SUMO\'s default and passing on '
                        'the right allowed)')
    else:
        out['adopt'] = ('not yet: no new collision or SUMO emergency braking at I-110, but adoption needs all 240 merge '
                        'rows scored with it')
    if step == 'all-merges':
        out['rows'] = VA.reading(changed, net)
    return out


def report(step):
    out = out_dir(step)
    data = VA.baseline()
    records = C._first(out)
    graded = C.grade(out)
    study = C.study_records()
    per_row, per_case = {}, {}
    for row in rows(step):
        g, record, idm = graded[(V.V11, row)], records[(V.V11, row)], data['per_row'][str(row)]
        if g['case'] != idm['case']:
            raise ValueError(f'Row {row}: case {g["case"]} here, {idm["case"]} in the baseline')
        gates = C.gate_detail(Path(record['directory']))
        per_row[str(row)] = dict(
            case=g['case'], passed=dict(idm=idm['option_1'], overtake_right=g['passed']),
            failures=dict(idm=idm['failures'], overtake_right=g['failures']),
            cars=dict(idm=idm['cars'], overtake_right=g['cars']),
            events=dict(idm=VA._events(study[row]), overtake_right=g['events']),
            native_emergencies=gates['native_emergencies'], failed_gates=gates['per_car'],
            decisions=dict(idm=study[row]['decisions'], overtake_right=record['decisions']),
            trace_differs_from_idm=record['trace_sha'] != study[row]['trace_sha'])
        c = per_case.setdefault(g['case'], dict(rows=0, idm=0, overtake_right=0))
        c['rows'] += 1
        c['idm'] += bool(idm['option_1'])
        c['overtake_right'] += bool(g['passed'])
    passed = {k: sum(v['passed'][k] for v in per_row.values()) for k in ('idm', 'overtake_right')}
    broken = sorted(int(r) for r, v in per_row.items() if v['passed']['idm'] and not v['passed']['overtake_right'])
    fixed = sorted(int(r) for r, v in per_row.items() if v['passed']['overtake_right'] and not v['passed']['idm'])
    net = passed['overtake_right'] - passed['idm']

    def safety(key):
        return {k: sum(v['events'][k].get(key, 0) for v in per_row.values()) for k in ('idm', 'overtake_right')}
    new_collisions = sorted(int(r) for r, v in per_row.items()
                            if v['events']['overtake_right'].get('collisions') and not v['events']['idm'].get('collisions'))
    new_emergency_rows = sorted(int(r) for r, v in per_row.items()
                                if v['events']['overtake_right'].get('emergencies')
                                and not v['events']['idm'].get('emergencies'))
    target_passed = sum(per_row[str(r)]['passed']['overtake_right'] for r in TARGET_ROWS)
    result = dict(schema=SCHEMA, step=step, phase=PHASES[step], background=BACKGROUND, simulator='SUMO (libsumo); no physics',
                  charge=json.loads((out / 'charge.json').read_text()) if (out / 'charge.json').exists() else None,
                  rows=per_row, per_case=per_case, passed=passed, merge_rows=len(per_row), net=net,
                  changed=len(broken) + len(fixed), broken_by_the_option=broken, passing_only_with_the_option=fixed,
                  target=dict(rows=list(TARGET_ROWS), passed=target_passed,
                              which=sorted(r for r in TARGET_ROWS if per_row[str(r)]['passed']['overtake_right'])),
                  row_266_passed=per_row['266']['passed']['overtake_right'],
                  collisions=safety('collisions'), emergencies=safety('emergencies'),
                  new_collision_rows=new_collisions, new_emergency_rows=new_emergency_rows,
                  rows_with_sumo_emergency_braking=sorted(int(r) for r, v in per_row.items()
                                                          if v['native_emergencies']),
                  traces_differing_from_idm=sum(v['trace_differs_from_idm'] for v in per_row.values()),
                  reading=reading(step, target_passed, new_collisions, new_emergency_rows, len(broken) + len(fixed),
                                  net))
    (out / 'report.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('resolve', 'run', 'report'))
    parser.add_argument('step', choices=STEPS)
    args = parser.parse_args(argv)
    if args.command == 'resolve':
        resolved = resolve(args.step)
        R.check_limits(resolved)
        form = R.write_slim(config_path(args.step), resolved)
        print(json.dumps(dict(config=config_path(args.step).relative_to(ROOT).as_posix(),
                              resolved_sha256=form['resolved_sha256'], tasks=len(resolved['batches'][0]['tasks']),
                              merge_rows=resolved['merge_rows'], charge=resolved['charge']), indent=1))
    else:
        result = run(args.step) if args.command == 'run' else report(args.step)
        print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, indent=1))


if __name__ == '__main__':
    main()
