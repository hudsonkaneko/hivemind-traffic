"""Plan v17 Phases A1 and B: the braking log's parity check and the ceiling search, on the SUMO pool, charged to the
shared study ledger as phase v17-1 (decision v17-1, "Yes, start A-C", December 2, 2026: at most 235 s of the 344.6 s
of study time left).

Steps (each its own committed slim configuration, ledger segment, lock and output folder under
outputs/highway-merge-v17/ceiling/, run once):
- **b-checks**: A1's parity (expert v11 on 6 failing study rows with the braking log on; trace hashes must equal
  study-01's, and rows 70 and 84 must log their brakes), expert v12 on every Phase B row (each is that row's base run
  and is compared with study-01's v11 trace), a branch driver that never branches on 2 rows (its trace must equal
  v12's), five search runs that take each candidate code path once (`SMOKE`: they count as search runs and are not
  run again), and expert v3's pool parity row (experiments/v16_benchmark's).
- **b-search**: the other candidate runs, 1-5 for each Phase B car and candidate 7 on the 8-of-16 rows
  (experiments/v17_branch.py), A1's six expert-v11 rows again, and the parity row. In b-checks the braking log sat in
  environments/highway_merge_v15_env.py, which the pool doesn't build, so it never ran there and b-checks' A1 parity
  says nothing about it. The log is now in traffic/v17_braking_log.py, called from
  environments/highway_flow_rl_v04_env.py where the gate's neighbour-braking sample is computed (the v14 environment
  the workers build inherits it); b-search repeats A1's parity and log checks with it.
- **b-fix**: every candidate again on the 8-of-16 rows (106, 176, 302), the only Phase B rows where other cars of
  ours meet the subject at its junction, after the branch driver's fix (experiments/v17_branch.py, "What our other
  cars see"): in b-checks and b-search our cars there ignored the subject, which no longer waited at its line. These
  runs replace the earlier ones of those rows; the earlier ones stay in their folders and reports.
- **b-repeat**: each car's first passing candidate (in the plan's order) run again from scratch in a fresh pool, plus
  the parity row. Same verdict and trace hash required.
Phase B's rows are the LA merge rows that still fail under option 1 in step A2's baseline
(documentation/evidence/v17-merge/baseline/baseline.json). Every run is graded with the benchmark's option-1 pipeline
(experiments/v16_benchmark.grade_records). `evidence` writes documentation/evidence/v17-merge/ceiling/.

usage: python experiments/v17_ceiling.py resolve|run|report STEP;  python experiments/v17_ceiling.py evidence
"""
from __future__ import annotations

import argparse
import importlib.util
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

P = V.P
SCHEMA = 'highway_merge_v17_ceiling_v01'
PHASE = 'v17-1'
CAP_S = 235.
ALLOWANCE = dict(decisions=2_000_000, seconds=CAP_S)
STEPS = ('b-checks', 'b-search', 'b-fix', 'b-repeat')
SEARCH_STEPS = ('b-checks', 'b-search', 'b-fix')       # later steps replace earlier runs of the same driver and row
ROW_SET, STUDY_STEP = V.STUDY_ROW_SET, 'study-01'
STUDY_RUN = ROOT / 'outputs/highway-merge-v16/benchmark' / STUDY_STEP
OUT_ROOT = ROOT / 'outputs/highway-merge-v17/ceiling'
CONFIG_DIR = B.CONFIG_DIR
BASELINE = ROOT / 'documentation/evidence/v17-merge/baseline'
EVIDENCE = ROOT / 'documentation/evidence/v17-merge/ceiling'
A1_ROWS = (70, 84, 106, 176, 220, 276)          # 2 failing rows of each failing case; 70 and 84 brake below -3
A1_LOG_ROWS = (70, 84)
NEVER_ROWS = (70, 106)
SEARCH = (1, 2, 3, 4, 5)
SMOKE = ((106, 1), (106, 3), (106, 7), (70, 2), (70, 3))   # (row, candidate): every candidate code path, run in b-checks
SEND_GAP_CASE = 'v12-val-la-nb-pasadena-model-merge-8of16-medium'
BRANCH_COST = 1.3                               # assumed extra worker time of a branch episode, for the estimate only
AUTHORIZATION = ('The user\'s decision v17-1, "Yes, start A-C" (December 2, 2026): plan v17 Phases A to C, charged '
                 'to ledger phase v17-1, capped at 235 s of the 344.6 s of study time left, no raise. Earlier: "using '
                 'both viewpoints, find compromise and compaare what the best way could be. then write a plan that '
                 'includes implementation and verification methods." (plan v17, commit ba9966f). No held-out row is '
                 'run; the gate and every recorded verdict are unchanged (decision v16-16).')
SOURCES = B.SOURCES + ('experiments/v17_branch.py', 'experiments/v17_ceiling.py', 'traffic/v17_profiles.py',
                       'traffic/v17_braking_log.py', 'environments/highway_flow_rl_v04_env.py')


def config_path(step):
    return CONFIG_DIR / f'v17-ceiling-{step}.json'


def out_dir(step):
    return OUT_ROOT / step


def _jsonl(path):
    return [json.loads(x) for x in Path(path).read_text(encoding='utf-8').splitlines() if x.strip()]


def _first(out, driver=None, row_set=ROW_SET):
    """{(driver, row): result record} of a run's first attempts, each with its episode folder as 'directory' (as
    experiments/v16_benchmark.grade_records finds it)."""
    found = {}
    for r in _jsonl(Path(out) / 'results.jsonl'):
        f = r['fields']
        if r['attempt'] == 'first' and f['row_set'] == row_set and (driver is None or f['driver'] == driver):
            found.setdefault((f['driver'], f['row']),
                             dict(r, directory=str(Path(out) / 'episodes' / r['key'][:16] / r['attempt'])))
    return found


def baseline():
    """Phase B's rows and failing cars from step A2's baseline."""
    data = json.loads((BASELINE / 'baseline.json').read_text(encoding='utf-8'))
    cars = {c['row']: c['agent'] for c in data['failing_cars'] if c['row'] in data['phase_b_rows']}
    if sorted(cars) != sorted(data['phase_b_rows']):
        raise ValueError('Every Phase B row needs exactly one failing car (a two-car row needs a joint run)')
    return data, cars


def study_records():
    return {row: r for (driver, row), r in _first(STUDY_RUN, 'rule:expert-v11').items()}


def branch_time(directory, agent):
    """The first decision time at which the base run's expert record for `agent` has an active yield entry."""
    trace = sorted(Path(directory).glob('episode-*'))[0]
    for raw in (trace / 'expert.jsonl').read_text(encoding='utf-8').splitlines():
        x = json.loads(raw)
        if x['agent'] == agent and x.get('junction') is not None:
            return x['t']
    return None


def search_tasks():
    """Every search run: candidates 1-5 for each Phase B car and 7 on the 8-of-16 rows, candidate 7's branch time
    from the car's first yield-entry decision in study-01 (expert v11; the branch driver records a mismatch with v12's)."""
    data, cars = baseline()
    study = study_records()
    tasks = []
    for row, agent in sorted(cars.items()):
        case = data['per_row'][str(row)]['case']
        for k in SEARCH:
            tasks.append(dict(row_set=ROW_SET, row=row, driver=BR.driver_id(agent, k), subject=agent, candidate=k))
        if case == SEND_GAP_CASE:
            t0 = branch_time(STUDY_RUN / 'episodes' / study[row]['key'][:16] / 'first', agent)
            if t0 is None:
                raise ValueError(f'Row {row}: no branch time in study-01')
            tasks.append(dict(row_set=ROW_SET, row=row, driver=BR.driver_id(agent, 7, t0), subject=agent, candidate=7))
    return tasks


def fix_rows():
    """The Phase B rows of the 8-of-16 case: the only ones where other cars of ours meet the subject's junction."""
    data, cars = baseline()
    return tuple(r for r in sorted(cars) if data['per_row'][str(r)]['case'] == SEND_GAP_CASE)


def search_graded():
    """({(driver, row): graded}, {(driver, row): record}) over every search run: the SMOKE runs in b-checks, the
    rest in b-search."""
    graded, records = {}, {}
    for step in SEARCH_STEPS:
        if (out_dir(step) / 'results.jsonl').exists():
            graded.update({k: v for k, v in grade(out_dir(step)).items() if k[0].startswith(BR.PREFIX)
                           and k[0] != BR.NEVER})
            records.update({k: r for k, r in _first(out_dir(step)).items() if k[0].startswith(BR.PREFIX)
                            and k[0] != BR.NEVER})
    return graded, records


def found_drives():
    """Each car's first passing candidate in the plan's order (1-5, then 7), from b-search: {row: task}."""
    graded, _ = search_graded()
    first = {}
    for t in sorted(search_tasks(), key=lambda t: (t['row'], t['candidate'] if t['candidate'] != 7 else 99)):
        g = graded.get((t['driver'], t['row']))
        if g is not None and g['passed'] and t['row'] not in first:
            first[t['row']] = t
    return first


def resolve(step):
    from traffic import highway_flow_contract as Fc
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    from experiments import v15_ledger as L
    if step not in STEPS:
        raise ValueError(f'Unknown step {step!r}; expected one of {STEPS}')
    cfg = contract.build_config(B.ROUND_INDEX)
    built = V.study_rows(cfg)
    dev = v15_benchmark.development_rows(cfg)
    data, cars = baseline()
    if step == 'b-checks':
        tasks = [dict(row_set=ROW_SET, row=r, driver=V.V11, check='a1_parity') for r in A1_ROWS]
        tasks += [dict(row_set=ROW_SET, row=r, driver=V.V12, check='v12_base') for r in sorted(cars)]
        tasks += [dict(row_set=ROW_SET, row=r, driver=BR.NEVER, check='never_branches') for r in NEVER_ROWS]
        tasks += [dict(t, check='smoke') for t in search_tasks() if (t['row'], t['candidate']) in SMOKE]
    elif step == 'b-search':
        tasks = [dict(row_set=ROW_SET, row=r, driver=V.V11, check='a1_parity') for r in A1_ROWS]
        tasks += [t for t in search_tasks() if (t['row'], t['candidate']) not in SMOKE]
    elif step == 'b-fix':
        tasks = [dict(t, check='fix') for t in search_tasks() if t['row'] in fix_rows()]
    else:
        tasks = [dict(t, repeat=True) for _, t in sorted(found_drives().items())]
    study = study_records()
    baseline_v3 = B._baseline_records()
    tasks.append(dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3'))
    decisions = [baseline_v3[B.PARITY_ROW]['decisions'] if t.get('parity') else study[t['row']]['decisions']
                 for t in tasks]
    horizons = [(dev if t['row_set'] == B.DEV else built)[t['row']]['horizon_steps'] for t in tasks]
    canary = min(range(len(tasks)), key=lambda i: (horizons[i], i))
    expected = sum(decisions) + decisions[canary]
    run3 = json.loads((ROOT / B.BASELINE / 'charge.json').read_text())
    rate = run3['decisions'] / run3['clock_seconds']
    factor = BRANCH_COST
    clock = B.START_S + max(expected * factor / rate, max(decisions) * factor / B.PER_WORKER_RATE) + B.SETTLE_S
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + B.STUDY_RAISE_S + hivemind
    used = totals['v15'].get(PHASE, dict(segments=0, decisions=0, seconds=0.))
    study_left = total_wall - totals['total']
    seconds_left = min(study_left, ALLOWANCE['seconds'] - used['seconds'])
    charge = dict(expected_decisions=expected, projected_decisions=round(R.projected(expected)),
                  expected_episodes=len(tasks) + 1, expected_clock_seconds=round(clock, 1),
                  reserve_seconds=round(max(0., min(clock * 1.6 + 30., seconds_left)), 3), guard_margin=R.MARGIN,
                  decisions_left=ALLOWANCE['decisions'] - used['decisions'], seconds_left=round(seconds_left, 3),
                  phase_used=dict(segments=used['segments'], decisions=used['decisions'],
                                  seconds=round(used['seconds'], 3)),
                  study_seconds_left=round(study_left, 3), total_wall_seconds=total_wall, raise_needed=False,
                  estimate_source=dict(per_row='expert v11\'s decisions in study-01 (expert v3\'s in Phase 2 run 3 '
                                               'for the parity row)', branch_cost_factor=factor,
                                       rate_decisions_per_clock_second=round(rate, 1),
                                       canary=dict(task=canary, row=tasks[canary]['row'])))
    return dict(schema=SCHEMA, step=step, phase=PHASE, row_set=ROW_SET, round_index=B.ROUND_INDEX,
                backend='libsumo', workers=B.WORKERS, priority=B.PRIORITY, backgrounds=[B.BACKGROUND],
                mode='validate', allowance=ALLOWANCE, phase_b_rows=sorted(cars),
                subjects={str(r): a for r, a in sorted(cars.items())},
                sources={p: Fc.file_digest(ROOT / p) for p in SOURCES},
                rows=[dict(row=t['row'], driver=t['driver'], case=(dev if t['row_set'] == B.DEV else built)[t['row']]
                           ['case']['id']) for t in tasks],
                batches=[dict(tasks=tasks, expected_decisions=expected)],
                parity=dict(driver=B.EXPERT_V3, row=B.PARITY_ROW, report_sha=baseline_v3[B.PARITY_ROW]['report_sha'],
                            trace_sha=baseline_v3[B.PARITY_ROW]['trace_sha'], source=B.BASELINE),
                charge=charge, authorization=AUTHORIZATION, simulator='SUMO (libsumo); no physics',
                grading='option 1 (decision v16-7), as experiments/v16_benchmark.grade_records applies it',
                held_out='none: study rows only (v16-study), never a held-out row')


def run(step):
    form = R.read_slim(config_path(step))
    resolved = json.loads(json.dumps(resolve(step)))
    if resolved['batches'][0]['tasks'][:-1] == [] and step == 'b-repeat':
        raise ValueError('No found drive to repeat')
    sha = R.pin(config_path(step), resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    out = out_dir(step)
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: a step runs once')
    R.write_resolved(out, resolved)
    log = R.Log(out / 'ceiling-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The learner does not run at {B.PRIORITY} priority')
    with R.session(resolved, sha, out, phase=PHASE, decision_allowance=ALLOWANCE['decisions']) as session:
        session.segment['v17_step'] = step
        with P.WorkerPool(B.WORKERS, out, backend='libsumo', round_index=B.ROUND_INDEX, priority=B.PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {PHASE} step {step}'
            result, _ = R.dispatch(session, pool, batch['tasks'], index=0, run=f'v17-{step}', background=B.BACKGROUND,
                                   projected=R.projected(batch['expected_decisions']))
            log(dict(step=step, clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            parity = next(r for r, t in zip(result.records, batch['tasks']) if t.get('parity'))
            want = resolved['parity']
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise B.ParityMismatch(f'Expert v3 on row {B.PARITY_ROW} differs from {B.BASELINE}')
    R.write_charge(out, session)
    return report(step)


# --------------------------------------------------------------------------- grading and reports

def grade(out):
    """{(driver, row): dict(passed, failures, events, subject car details)} under option 1, for every study-row driver."""
    drivers = sorted({d for d, _ in _first(out)})
    graded = {}
    for driver in drivers:
        for row, g in B.grade_records(out, driver, ROW_SET, added_rule=True, wide=True).items():
            graded[(driver, row)] = dict(passed=g['rebaselined'], failures=g['rebaselined_failures'],
                                         events=g['events'], cars=g['cars'], case=g['case'])
    return graded


def _anatomy():
    spec = importlib.util.spec_from_file_location('v17_baseline', BASELINE / 'baseline.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def why(directory, agent, g, case):
    """Why a run's subject car failed: the categories of plan v17's report."""
    from experiments import v15_regrade as G
    from experiments import v16_regrade as G16
    reasons = []
    car = g['cars'].get(agent)
    if g['events'].get('collisions'):
        reasons.append('collision')
    if car is None:
        reasons.append('other_car_or_gate' if not g['passed'] else 'passed')
        return reasons, None
    detail = None
    if car['neighbor_below_3']:
        reasons.append('nearby_car_braked_below_3')
    if car['stop_s'] > 1. or car['approach_stop_s'] > 1.:
        reasons.append('stop')
    if car['speed_match'] < .9:
        report = json.loads((Path(directory) / 'report.json').read_text(encoding='utf-8'))
        steps = G16.episode_steps(Path(directory), report, G16.WIDE_WAIT_M_S)
        quality = G.episode_quality(steps, report, G.RULES)
        detail = _anatomy().anatomy(Path(directory), agent, steps[agent], quality[agent])
        if detail['below_before_s'] > 0:
            reasons.append('too_slow_before_line')
        if detail['below_after_s'] > 0:
            reasons.append('too_slow_after_line')
        if detail['above_before_s'] + detail['above_after_s'] > 0:
            reasons.append('too_fast')
    for failure in g['failures']:
        if failure not in ('rolling_merge_quality',):
            reasons.append(f'gate:{failure}')
    return reasons or ['other'], detail


def report(step):
    out = out_dir(step)
    resolved = json.loads((out / 'resolved-config.json').read_text(encoding='utf-8'))
    records = _first(out)
    graded = grade(out)
    study = study_records()
    data, cars = baseline()
    result = dict(schema=SCHEMA, step=step, phase=PHASE, charge=json.loads((out / 'charge.json').read_text())
                  if (out / 'charge.json').exists() else None)
    if step in ('b-checks', 'b-search'):
        a1 = {r: dict(trace_equal=records[(V.V11, r)]['trace_sha'] == study[r]['trace_sha'],
                      report_equal=records[(V.V11, r)]['report_sha'] == study[r]['report_sha'])
              for r in A1_ROWS}
        logs = {}
        for r in A1_LOG_ROWS:
            directory = Path(records[(V.V11, r)]['directory'])
            path = sorted(directory.glob('episode-*'))[0] / 'neighbour-braking.jsonl'
            lines = _jsonl(path) if path.exists() else []
            logs[r] = dict(lines=len(lines), agents=sorted({x['agent'] for x in lines}),
                           braking=sorted({x['braking'] for x in lines}),
                           min=min((x['acceleration_m_s2'] for x in lines), default=None),
                           records=lines)
        result.update(a1_parity=a1, a1_parity_passed=all(v['trace_equal'] for v in a1.values()), a1_log=logs,
                      a1_log_passed=all(logs[r]['lines'] and logs[r]['min'] < -3. for r in A1_LOG_ROWS),
                      a1_log_where='environments/highway_flow_rl_v04_env.py' if step == 'b-search' else
                      'environments/highway_merge_v15_env.py (not built by the pool: the log never ran)')
    if step == 'b-checks':
        v12 = {r: dict(trace_equal_to_study_v11=records[(V.V12, r)]['trace_sha'] == study[r]['trace_sha'],
                       passed=graded[(V.V12, r)]['passed'], failures=graded[(V.V12, r)]['failures'])
               for r in sorted(cars)}
        never = {r: records[(BR.NEVER, r)]['trace_sha'] == records[(V.V12, r)]['trace_sha'] for r in NEVER_ROWS}
        smoke = {}
        for t in resolved['batches'][0]['tasks']:
            if t.get('check') != 'smoke':
                continue
            g, directory = graded[(t['driver'], t['row'])], Path(records[(t['driver'], t['row'])]['directory'])
            episode = sorted(directory.glob('episode-*'))[0]
            branch = [x for x in _jsonl(episode / 'expert.jsonl') if x['agent'] == t['subject'] and 'branch' in x]
            helper = [x for x in _jsonl(episode / 'expert.jsonl') if 'branch_helper' in x]
            smoke[f"{t['row']}:c{t['candidate']}"] = dict(
                driver=t['driver'], passed=g['passed'], failures=g['failures'], branch_records=len(branch),
                pieces=sorted({x['branch'].get('piece') for x in branch if x['branch'].get('piece')}),
                t0=branch[0]['branch']['t0'] if branch else None,
                t0_mismatch=any('t0_mismatch' in x['branch'] for x in branch), helper_records=len(helper),
                snapshot=(episode / 'branch-snapshot.json').exists())
        result.update(smoke=smoke, smoke_passed=all(v['branch_records'] and v['snapshot'] for v in smoke.values()),
                      v12_base=v12, never_branches=never, never_branches_passed=all(never.values()))
    elif step in ('b-search', 'b-fix'):
        rows = {}
        all_graded, all_records = search_graded()
        base = _first(out_dir('b-checks'), V.V12)
        for t in search_tasks():
            g = all_graded[(t['driver'], t['row'])]
            directory = Path(all_records[(t['driver'], t['row'])]['directory'])
            reasons, detail = (['passed'], None) if g['passed'] else why(directory, t['subject'], g, g['case'])
            car = g['cars'].get(t['subject'])
            extra = dict(binding=binding(directory, t['subject']), braking=braking_summary(directory, t['subject']),
                         gates=gate_detail(directory))
            if t['candidate'] == 7:
                extra['time_lost'] = time_lost(directory, Path(base[(V.V12, t['row'])]['directory']), t['subject'])
            rows.setdefault(str(t['row']), dict(case=g['case'], subject=t['subject'], candidates={}))
            rows[str(t['row'])]['candidates'][str(t['candidate'])] = dict(
                driver=t['driver'], passed=g['passed'], failures=g['failures'], events=g['events'], reasons=reasons,
                speed_match=None if car is None else car['speed_match'],
                neighbor_min=None if car is None else car['neighbor_min'], anatomy=detail,
                trace_sha=all_records[(t['driver'], t['row'])]['trace_sha'], **extra)
        found = found_drives()
        for row, entry in rows.items():
            entry['found'] = found[int(row)]['candidate'] if int(row) in found else None
            if entry['found'] is None:
                k = best(entry['candidates'])
                entry['best'] = dict(candidate=int(k), reasons=entry['candidates'][k]['reasons'])
        if step == 'b-fix':
            result['replaced_rows'] = list(fix_rows())
        result.update(rows=rows, found={str(r): t['candidate'] for r, t in found.items()}, found_count=len(found),
                      phase_b_rows=len(cars), rule=rule(len(found), len(cars)))
    else:
        repeats = {}
        earlier_graded, earlier = search_graded()
        for t in resolved['batches'][0]['tasks']:
            if t.get('parity'):
                continue
            first = earlier[(t['driver'], t['row'])]
            again = records[(t['driver'], t['row'])]
            repeats[str(t['row'])] = dict(driver=t['driver'], trace_equal=again['trace_sha'] == first['trace_sha'],
                                          verdict_equal=graded[(t['driver'], t['row'])]['passed']
                                          == earlier_graded[(t['driver'], t['row'])]['passed'],
                                          passed=graded[(t['driver'], t['row'])]['passed'])
        confirmed = [r for r, v in repeats.items() if v['trace_equal'] and v['verdict_equal'] and v['passed']]
        result.update(repeats=repeats, confirmed=sorted(int(r) for r in confirmed), found_count=len(confirmed),
                      phase_b_rows=len(cars), rule=rule(len(confirmed), len(cars)))
    (out / 'report.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    return result


def binding(directory, agent):
    """The subject's decisions in the branch phase: how many, which compose term asked for the least at each
    ('cand' the candidate, 'idm' or 'bound' the car ahead, 'free' the road, 'lane_end', ...), and on I-110 how many
    asked for the lane change while the environment's lane check was closed."""
    episode = sorted(Path(directory).glob('episode-*'))[0]
    lowest, decisions, closed, pieces = {}, 0, 0, {}
    for x in _jsonl(episode / 'expert.jsonl'):
        if x['agent'] != agent or (x.get('branch') or {}).get('phase') != 'branch':
            continue
        decisions += 1
        piece = x['branch'].get('piece')
        pieces[piece] = pieces.get(piece, 0) + 1
        terms = {k: v for k, v in (x.get('terms') or {}).items() if isinstance(v, (int, float))}
        if terms:
            low = min(sorted(terms), key=terms.get)
            lowest[low] = lowest.get(low, 0) + 1
        mandatory, mask = x.get('mandatory'), x.get('mask') or [0, 0, 0]
        if mandatory is not None and x.get('reason') != 'branch' and not mask[mandatory + 1]:
            closed += 1
    return dict(decisions=decisions, lowest_term=lowest, pieces=pieces, lane_check_closed=closed)


def braking_summary(directory, agent):
    """The subject's lines in the run's neighbour-braking.jsonl (A1's log; absent before b-search): the cars that
    braked below -3 m/s^2 next to it, whether each is ours, the rear car of the gap plan's gap, or behind it."""
    episode = sorted(Path(directory).glob('episode-*'))[0]
    path = episode / 'neighbour-braking.jsonl'
    if not path.exists():
        return None
    lines = [x for x in _jsonl(path) if x['agent'] == agent]
    cars = {}
    for x in lines:
        c = cars.setdefault(x['braking'], dict(ours=x['braking_ours'], min_m_s2=x['acceleration_m_s2'], samples=0,
                                               first_s=x['time_s'], last_s=x['time_s'], positions=set(),
                                               gap_rear=False, leader_is_subject=False))
        c['min_m_s2'] = min(c['min_m_s2'], x['acceleration_m_s2'])
        c['samples'] += 1
        c['last_s'] = x['time_s']
        c['positions'].add(f"{x['side']}-{x['position']}")
        c['gap_rear'] = c['gap_rear'] or x['braking_is_gap_rear']
        c['leader_is_subject'] = c['leader_is_subject'] or x['leader_is_agent']
    for c in cars.values():
        c['positions'] = sorted(c['positions'])
    return dict(samples=len(lines), cars=cars)


def gate_detail(directory):
    """The run's failing per-car checks (round 24's gates: route, peak jerk 5 m/s^3, interventions 5%, headway 1.5 s,
    time to collision 3 s) by car, and SUMO's emergency brakings (vehicle, time, whether it is ours)."""
    from experiments import v15_regrade as G
    report = json.loads((Path(directory) / 'report.json').read_text(encoding='utf-8'))
    gates = G.gates()(report)
    cars = {}
    for agent, car in sorted(gates['per_car'].items()):
        if car['passed']:
            continue
        cars[agent] = dict(failed=sorted(k for k, v in car['checks'].items() if not v),
                           peak_abs_jerk_m_s3=car['peak_abs_jerk_m_s3'], minimum_headway_s=car['minimum_headway_s'],
                           minimum_ttc_s=car['minimum_ttc_s'], intervention_fraction=car['intervention_fraction'])
    native = [dict(vehicle=e.get('vehicle_id'), time_s=e.get('time_s'), ours=e.get('controlled'),
                   decel=e.get('native_reported_decel')) for e in (report.get('native_emergencies') or {}).get('events') or []]
    return dict(per_car=cars, native_emergencies=native)


def trips(directory):
    """{vehicle: seconds on the road in the measured window} from the episode's trip accounting."""
    report = json.loads((Path(directory) / 'report.json').read_text(encoding='utf-8'))
    return {t['vehicle_id']: t['boundary_time_s'] for t in report['accounting']['trips']}


def time_lost(directory, base_directory, subject):
    """Candidate 7 against the row's v12 base run: seconds the helper, the subject and every other car gained (<0)
    or lost (>0) on the road."""
    episode = sorted(Path(directory).glob('episode-*'))[0]
    helpers = sorted({x['agent'] for x in _jsonl(episode / 'expert.jsonl') if 'branch_helper' in x})
    now, base = trips(directory), trips(base_directory)
    both = sorted(set(now) & set(base))
    delta = {v: round(now[v] - base[v], 1) for v in both}
    others = [v for v in both if v != subject and v not in helpers]
    return dict(helpers=helpers, helper_s={h: delta.get(h) for h in helpers}, subject_s=delta.get(subject),
                others_s=round(sum(delta[v] for v in others), 1), others_slower=sum(1 for v in others if delta[v] > .05),
                vehicles_compared=len(both))


def best(candidates):
    """The best candidate of a car not found: the row passing first, then the subject passing its own checks, then
    its speed match, then fewer failed checks."""
    return max(sorted(candidates), key=lambda k: (candidates[k]['passed'], candidates[k]['speed_match'] is None,
                                                  candidates[k]['speed_match'] or 0.,
                                                  -len(candidates[k]['failures'])))


def rule(found, rows):
    """Plan v17's rule for what follows Phase B, fixed before it ran."""
    if found * 2 >= rows:
        return 'at least half found: Phase C goes ahead as planned'
    if found >= 5:
        return 'at least 5 found but fewer than half: Phase C keeps only the moves that found drives (v17-3 written up)'
    return 'fewer than 5 found: Phase C is not built; the causes go to the user (v17-3)'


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
                              charge=resolved['charge']), indent=1))
    elif args.command == 'run':
        result = run(args.step)
        print(json.dumps({k: v for k, v in result.items() if k not in ('rows', 'a1_log')}, indent=1))
    else:
        result = report(args.step)
        print(json.dumps({k: v for k, v in result.items() if k not in ('rows', 'a1_log')}, indent=1))


if __name__ == '__main__':
    main()
