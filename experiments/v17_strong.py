"""Plan v17, decision v17-8 ("Yes, quick test", December 2, 2026): Phase B's search again with the stronger car
(traffic/v17_strong_car.py), scored separately, nothing adopted. Charged to the shared study ledger as phase v17-8,
capped at CAP_S, inside the 80.9 s of study time left; no raise.

The option as it was put to the user: "Quick test (my pick): rerun the search on those 13 rows with the car at
3 m/s², scored separately, nothing adopted. It takes about 60 s, which fits in the 80.9 s of study time left; I'll
size it before running and stop if it doesn't fit. If a faster timed entry fixes 5 or more rows, the bar plan v17
already set, I build the planner with the stronger car next."

One step, 's-search' (its own committed slim configuration, ledger segment, lock and output folder under
outputs/highway-merge-v17/strong/, run once):
- every Phase B search run (experiments/v17_ceiling.search_tasks: candidates 1-5 for each of the 13 failing cars and
  candidate 7 on the three 8-of-16 rows, 68 runs), with the subject made the stronger car at its branch time (driver
  ids ending ':strong', experiments/v17_branch.py);
- expert v3's parity row (experiments/v16_benchmark's), which no stronger car drives, so a recorded run still
  reproduces with this code.

Estimate: each run's worker seconds in Phase B (the same candidate and row with today's car: b-fix's for the 8-of-16
rows, which replaced b-search's, and b-checks' for its five SMOKE runs), at b-search's measured charged clock per worker
second (71 episodes in 61.4 s), times MARGIN. The run stops before dispatch if that doesn't fit in what is left.

The reading is fixed before the run (plan v17, "Decision v17-8: the stronger car") and applied by `rule`. Each run is
graded by the benchmark's option-1 pipeline (experiments/v16_benchmark.grade_records) and set beside Phase B's run of
the same candidate and row: verdict, failure reasons, the subject's requests and accelerations above 2.0 m/s^2, SUMO's
emergency brakings and collisions. The prefix check: every trace line and expert record before the branch time must
equal Phase B's, since the car is the same until then. Nothing here changes a recorded result, the gate, the expert or
the physics car.

usage: python experiments/v17_strong.py resolve|run|report
"""
from __future__ import annotations

import argparse
import gzip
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
from traffic import v17_strong_car as S                 # noqa: E402

P = V.P
SCHEMA = 'highway_merge_v17_strong_v01'
PHASE = 'v17-8'
STEP = 's-search'
CAP_S = 80.                       # under the 80.9 s of study time left (decision v17-7's report); no raise
MARGIN = 1.15                     # on the estimate at b-search's measured pace
ALLOWANCE = dict(decisions=1_000_000, seconds=CAP_S)
ROW_SET = C.ROW_SET
OUT_ROOT = ROOT / 'outputs/highway-merge-v17/strong'
CONFIG = B.CONFIG_DIR / 'v17-strong-s-search.json'
EVIDENCE = ROOT / 'documentation/evidence/v17-merge/strong'
PACE_STEP = 'b-search'
TRACKING_M_S2 = .05               # environments/highway_environment_v05.py: |realized - applied| above this is native
AUTHORIZATION = ('The user\'s answer to decision v17-8, "Yes, quick test" (December 2, 2026), to the option put as '
                 '"Quick test (my pick): rerun the search on those 13 rows with the car at 3 m/s², scored separately, '
                 'nothing adopted. It takes about 60 s, which fits in the 80.9 s of study time left; I\'ll size it before '
                 'running and stop if it doesn\'t fit. If a faster timed entry fixes 5 or more rows, the bar plan v17 '
                 'already set, I build the planner with the stronger car next." Asked before: "are we able to just have '
                 'it speed up faster? then calculate projected merge paths and find one that is between the cars so '
                 'that i tcan maintain speed while merging safely?" No raise; standing direction "stop fucking pinging '
                 'just do what you think". No held-out row is run; the gate, the expert, the physics car and every '
                 'recorded verdict are unchanged (decision v16-16).')
SOURCES = C.SOURCES + ('experiments/v17_strong.py', 'experiments/v17_strong_check.py', 'traffic/v17_strong_car.py',
                       'environments/highway_flow_rl_v14_env.py', 'environments/highway_environment_v05.py',
                       'traffic/highway_flow_rl_v05_rewards.py', 'traffic/road_grade.py')


def out_dir():
    return OUT_ROOT / STEP


def plain_id(task):
    """Phase B's driver id of a stronger-car task."""
    spec = BR.parse(task['driver'])
    return BR.driver_id(spec['subject'], spec['candidate'], spec['t0'])


def tasks():
    """The 68 Phase B search runs with the stronger car, then the parity row."""
    out = []
    for t in C.search_tasks():
        spec = BR.parse(t['driver'])
        out.append(dict(row_set=ROW_SET, row=t['row'], subject=t['subject'], candidate=t['candidate'],
                        driver=BR.driver_id(spec['subject'], spec['candidate'], spec['t0'], strong=True),
                        phase_b=t['driver']))
    out.append(dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3'))
    return out


def phase_b():
    """{(driver, row): result record} of Phase B's search runs, later steps replacing earlier ones (b-checks' SMOKE
    runs, b-search, then b-fix on the 8-of-16 rows), as experiments/v17_ceiling.search_graded reads them."""
    found = {}
    for step in C.SEARCH_STEPS:
        if (C.out_dir(step) / 'results.jsonl').exists():
            found.update({k: r for k, r in C._first(C.out_dir(step)).items()
                          if k[0].startswith(BR.PREFIX) and k[0] != BR.NEVER})
    return found


def pace():
    """b-search's charged clock seconds per worker second: 71 episodes of the same rows and candidates."""
    charge = json.loads((C.out_dir(PACE_STEP) / 'charge.json').read_text(encoding='utf-8'))
    return charge['charged_seconds'] / charge['worker_seconds']


def resolve():
    from traffic import highway_flow_contract as Fc
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    from experiments import v15_ledger as L
    cfg = contract.build_config(B.ROUND_INDEX)
    built = V.study_rows(cfg)
    dev = v15_benchmark.development_rows(cfg)
    batch = tasks()
    plain = phase_b()
    baseline_v3 = B._baseline_records()
    missing = [t['phase_b'] for t in batch if not t.get('parity') and (t['phase_b'], t['row']) not in plain]
    if missing:
        raise ValueError(f'No Phase B run for {missing}')

    def recorded(t):
        return baseline_v3[B.PARITY_ROW] if t.get('parity') else plain[(t['phase_b'], t['row'])]
    decisions = [recorded(t)['decisions'] for t in batch]
    horizons = [(dev if t['row_set'] == B.DEV else built)[t['row']]['horizon_steps'] for t in batch]
    canary = min(range(len(batch)), key=lambda i: (horizons[i], i))
    if batch[canary].get('parity'):
        raise ValueError('The canary would be the parity row; it must be a stronger-car run')
    expected = sum(decisions) + decisions[canary]
    worker = sum(recorded(t)['seconds'] for t in batch) + recorded(batch[canary])['seconds']
    rate = pace()
    likely = worker * rate
    longest = B.START_S + max(recorded(t)['seconds'] for t in batch) + B.SETTLE_S
    clock = max(likely * MARGIN, longest)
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
                  study_seconds_left=round(study_left, 3), total_wall_seconds=total_wall, raise_seconds=0.,
                  estimate_source=dict(
                      per_run='the worker seconds and decisions of Phase B\'s run of the same candidate and row with '
                              'today\'s car (expert v3\'s in Phase 2 run 3 for the parity row)',
                      worker_seconds=round(worker, 1), pace_step=PACE_STEP,
                      clock_per_worker_s=round(rate, 4), margin=MARGIN,
                      expected='the worker seconds at that pace, times the margin',
                      likely='the same without the margin',
                      longest_episode_seconds=round(longest, 1),
                      canary=dict(task=canary, row=batch[canary]['row'], driver=batch[canary]['driver'])))
    data, cars = C.baseline()
    return dict(schema=SCHEMA, step=STEP, phase=PHASE, row_set=ROW_SET, round_index=B.ROUND_INDEX,
                backend='libsumo', workers=B.WORKERS, priority=B.PRIORITY, backgrounds=[B.BACKGROUND],
                mode='validate', allowance=ALLOWANCE, phase_b_rows=sorted(cars),
                subjects={str(r): a for r, a in sorted(cars.items())},
                stronger_car=dict(top_m_s2=S.TOP_M_S2, max_drive_nm_per_wheel=S.MAX_DRIVE_NM,
                                  vehicle=S.STRONG_CAR['vehicle'], from_time='each subject\'s branch time',
                                  driver_settings={k: BR._FULL_STRONG[k] for k in ('free_max_m_s2', 'idm_max_m_s2')}),
                rule=dict(bar=5, reading='plan v17, decision v17-8 (experiments/v17_strong.rule)'),
                sources={p: Fc.file_digest(ROOT / p) for p in SOURCES},
                rows=[dict(row=t['row'], driver=t['driver'], case=(dev if t['row_set'] == B.DEV else built)[t['row']]
                           ['case']['id']) for t in batch],
                batches=[dict(tasks=batch, expected_decisions=expected)],
                parity=dict(driver=B.EXPERT_V3, row=B.PARITY_ROW, report_sha=baseline_v3[B.PARITY_ROW]['report_sha'],
                            trace_sha=baseline_v3[B.PARITY_ROW]['trace_sha'], source=B.BASELINE),
                charge=charge, authorization=AUTHORIZATION, simulator='SUMO (libsumo); no physics',
                grading='option 1 (decision v16-7), as experiments/v16_benchmark.grade_records applies it',
                held_out='none: study rows only (v16-study), never a held-out row',
                scoring='a what-if car: scored apart from every recorded result, nothing adopted')


def run():
    resolved = json.loads(json.dumps(resolve()))
    sha = R.pin(CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    out = out_dir()
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: the step runs once')
    R.write_resolved(out, resolved)
    log = R.Log(out / 'strong-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The learner does not run at {B.PRIORITY} priority')
    with R.session(resolved, sha, out, phase=PHASE, decision_allowance=ALLOWANCE['decisions']) as session:
        session.segment['v17_step'] = STEP
        with P.WorkerPool(B.WORKERS, out, backend='libsumo', round_index=B.ROUND_INDEX, priority=B.PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {PHASE} step {STEP}'
            result, _ = R.dispatch(session, pool, batch['tasks'], index=0, run=f'v17-{STEP}', background=B.BACKGROUND,
                                   projected=R.projected(batch['expected_decisions']))
            log(dict(step=STEP, clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            parity = next(r for r, t in zip(result.records, batch['tasks']) if t.get('parity'))
            want = resolved['parity']
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise B.ParityMismatch(f'Expert v3 on row {B.PARITY_ROW} differs from {B.BASELINE}')
    R.write_charge(out, session)
    return report()


# --------------------------------------------------------------------------- traces

def episode(directory):
    return sorted(Path(directory).glob('episode-*'))[0]


def journal(directory):
    """The episode's trace (actions.jsonl.gz): one line per step, every car's info record."""
    with gzip.open(episode(directory) / 'actions.jsonl.gz', 'rt', encoding='utf-8') as handle:
        return [json.loads(x) for x in handle if x.strip()]


def expert_records(directory):
    path = episode(directory) / 'expert.jsonl'
    return [json.loads(x) for x in path.read_text(encoding='utf-8').splitlines() if x.strip()]


def strong_record(directory):
    """The report's v17_strong_car (None when no car was made stronger)."""
    return json.loads((Path(directory) / 'report.json').read_text(encoding='utf-8')).get('v17_strong_car')


def prefix(strong_dir, plain_dir, t0):
    """Before the branch time `t0` the stronger car is today's car: every trace line of a decision before t0 (its time,
    after the step, is at most t0) and every expert record before t0 must be the same in both runs."""
    a = [x for x in journal(strong_dir) if x['time'] <= t0 + 1e-6]
    b = [x for x in journal(plain_dir) if x['time'] <= t0 + 1e-6]
    ea = [x for x in expert_records(strong_dir) if x['t'] < t0 - 1e-6]
    eb = [x for x in expert_records(plain_dir) if x['t'] < t0 - 1e-6]
    first = next((x['time'] for x, y in zip(a, b) if x != y), None)
    if first is None and len(a) != len(b):
        first = (a if len(a) > len(b) else b)[min(len(a), len(b))]['time']
    return dict(equal=a == b and ea == eb, trace_lines=len(a), expert_records=len(ea), first_difference_s=first)


def drive(directory, agent):
    """What the stronger car did, from its trace: its decisions with the stronger ceiling, how often it asked for and
    got more than 2.0 m/s^2, how closely SUMO carried a command above 2.0 out, and the other cars' highest ceiling and
    request (they keep today's car)."""
    above, worst, native, others_ceiling, others_request = 0, 0., 0, None, None
    decisions = 0
    for line in journal(directory):
        for car, info in line['agents'].items():
            if car != agent:
                c, r = info['feasible_acceleration_ceiling'], info['requested_acceleration']
                others_ceiling = c if others_ceiling is None else max(others_ceiling, c)
                others_request = r if others_request is None else max(others_request, r)
                continue
            if 'v17_strong_car' not in info:
                continue
            decisions += 1
            if info['applied_acceleration'] > S.ACTION_TOP_M_S2 + 1e-9:
                above += 1
                if info['realized_acceleration'] is not None:
                    worst = max(worst, abs(info['realized_acceleration'] - info['applied_acceleration']))
                native += int('native_realization_unattributed' in (info.get('override_causes') or ()))
    return dict(decisions=decisions, applied_above_2=above, worst_tracking_above_2_m_s2=round(worst, 4),
                native_changes_above_2=native, others_max_ceiling_m_s2=others_ceiling,
                others_max_request_m_s2=others_request)


# --------------------------------------------------------------------------- the reading and the report

def rule(found, rows):
    """Decision v17-8's reading, fixed before the run: plan v17's bar for Phase C (Phase B's rule), with the stronger
    car. Either way nothing is adopted, and any run past the study time left needs the user's raise."""
    if found * 2 >= rows:
        return ('at least half found: the planner (Phase C) is built with the stronger car, as planned; its runs need '
                'a raise')
    if found >= 5:
        return ('at least 5 found but fewer than half: the planner is built with the stronger car, keeping only the '
                'moves that found drives; its runs need a raise')
    return 'fewer than 5 found: the stronger car does not clear plan v17\'s bar; nothing is built'


def report():
    out = out_dir()
    resolved = json.loads((out / 'resolved-config.json').read_text(encoding='utf-8'))
    records = C._first(out)
    graded = C.grade(out)
    earlier_graded, earlier = C.search_graded()
    rows, prefixes, safety = {}, {}, dict(collisions=dict(phase_b=0, strong=0), emergencies=dict(phase_b=0, strong=0))
    for t in resolved['batches'][0]['tasks']:
        if t.get('parity'):
            continue
        key, old = (t['driver'], t['row']), (t['phase_b'], t['row'])
        g, record = graded[key], records[key]
        directory, old_directory = Path(record['directory']), Path(earlier[old]['directory'])
        mine = strong_record(directory)
        t0 = None if mine is None else mine['from_s']
        branch = [x['branch'] for x in expert_records(directory) if x['agent'] == t['subject'] and 'branch' in x]
        if t0 is None:
            same = dict(equal=record['trace_sha'] == earlier[old]['trace_sha'], whole_trace=True)
        else:
            same = prefix(directory, old_directory, t0)
            same['t0_matches_branch'] = bool(branch) and abs(branch[0]['t0'] - t0) < 1e-6
        prefixes[f"{t['row']}:c{t['candidate']}"] = same
        reasons, detail = (['passed'], None) if g['passed'] else C.why(directory, t['subject'], g, g['case'])
        old_g = earlier_graded[old]
        car = g['cars'].get(t['subject'])
        for name in ('collisions', 'emergencies'):
            safety[name]['strong'] += int(g['events'].get(name) or 0)
            safety[name]['phase_b'] += int(old_g['events'].get(name) or 0)
        entry = rows.setdefault(str(t['row']), dict(case=g['case'], subject=t['subject'], candidates={}))
        entry['candidates'][str(t['candidate'])] = dict(
            driver=t['driver'], passed=g['passed'], failures=g['failures'], events=g['events'], reasons=reasons,
            speed_match=None if car is None else car['speed_match'],
            neighbor_min=None if car is None else car['neighbor_min'], anatomy=detail,
            phase_b=dict(passed=old_g['passed'], failures=old_g['failures'], events=old_g['events'],
                         speed_match=(old_g['cars'].get(t['subject']) or {}).get('speed_match')),
            strong=mine, drive=drive(directory, t['subject']), binding=C.binding(directory, t['subject']),
            braking=C.braking_summary(directory, t['subject']), gates=C.gate_detail(directory),
            trace_sha=record['trace_sha'])
    order = sorted(resolved['batches'][0]['tasks'][:-1], key=lambda t: (t['row'], t['candidate']
                                                                        if t['candidate'] != 7 else 99))
    found = {}
    for t in order:
        if graded[(t['driver'], t['row'])]['passed'] and t['row'] not in found:
            found[t['row']] = t['candidate']
    for row, entry in rows.items():
        entry['found'] = found.get(int(row))
        if entry['found'] is None:
            k = C.best(entry['candidates'])
            entry['best'] = dict(candidate=int(k), reasons=entry['candidates'][k]['reasons'])
    phase_b_found = sorted(r for r in C.found_drives())
    runs = [c for e in rows.values() for c in e['candidates'].values()]
    result = dict(schema=SCHEMA, step=STEP, phase=PHASE, simulator='SUMO (libsumo); no physics',
                  charge=json.loads((out / 'charge.json').read_text()) if (out / 'charge.json').exists() else None,
                  rows=rows, found={str(r): k for r, k in sorted(found.items())}, found_count=len(found),
                  phase_b_rows=len(rows), phase_b_found=phase_b_found, rule=rule(len(found), len(rows)),
                  passing_runs=dict(strong=sum(c['passed'] for c in runs),
                                    phase_b=sum(c['phase_b']['passed'] for c in runs), runs=len(runs)),
                  verdicts_changed=sorted(f"{r}:c{k}" for r, e in rows.items() for k, c in e['candidates'].items()
                                          if c['passed'] != c['phase_b']['passed']),
                  prefix=dict(runs=len(prefixes), equal=sum(bool(v['equal']) for v in prefixes.values()),
                              differing=sorted(k for k, v in prefixes.items() if not v['equal']),
                              t0_mismatch=sorted(k for k, v in prefixes.items() if v.get('t0_matches_branch') is False),
                              per_run=prefixes),
                  stronger=dict(runs_made_stronger=sum(c['strong'] is not None for c in runs),
                                runs_above_2=sum(bool(c['strong'] and c['strong']['applied_above_2']) for c in runs),
                                max_applied_m_s2=max((c['strong']['max_applied_m_s2'] or 0. for c in runs
                                                      if c['strong']), default=None),
                                worst_tracking_above_2_m_s2=max((c['drive']['worst_tracking_above_2_m_s2']
                                                                 for c in runs), default=None),
                                others_max_ceiling_m_s2=max((c['drive']['others_max_ceiling_m_s2'] for c in runs
                                                             if c['drive']['others_max_ceiling_m_s2'] is not None),
                                                            default=None)),
                  safety=safety)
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
                              tasks=len(resolved['batches'][0]['tasks']), charge=resolved['charge']), indent=1))
    else:
        result = run() if args.command == 'run' else report()
        print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, indent=1))


if __name__ == '__main__':
    main()
