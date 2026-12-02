"""Decision v17-3 (the traffic variant): collect the evidence from the saved run, offline.

Reads outputs/highway-merge-v17/variant/variant (the variant run) and the recorded IDM runs it is compared with:
Phase B's b-checks (expert v12), b-search and b-fix (the candidates; a later step's run of a row replaces the earlier
one) and study-01 (expert v11 on the sampled rows). None of these are in Git. Writes, beside this file:
- report.json: the variant run's report as experiments/v17_variant.py wrote it;
- compare.json: for each run of the variant step, the same driver on the same row under both backgrounds, from the
  grade's own window (experiments/v15_regrade.window: 8 s before the merge completes up to the stable-merge
  decision):
  - the subject's (sampled rows: every graded car's) speed match, merge completion time, the window's nearby
    braking, stops, peak jerk and overrides;
  - A1's braking log inside that window, i.e. the cars below -3 m/s^2 that the gate counted. b-checks' runs have no
    log, so for v12 on A1's rows the log comes from v11's b-search run, whose trace is v12's (checked here);
  - SUMO's emergency brakings;
  - merge_shift_s: the subject's merge completion under the variant minus under IDM, same driver.

Self-checks, which raise on failure: every car's qualified flag here equals the grade's (experiments/v16_benchmark.
grade_records under option 1), and v11's log runs have v12's trace hash.

Nothing is simulated or charged and no gate or recorded verdict changes (decision v16-16).

usage, from the repository root: python documentation/evidence/v17-merge/variant/collect.py
"""
import json
import shutil
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))
from experiments import v15_regrade as G          # noqa: E402
from experiments import v16_regrade as G16        # noqa: E402
from experiments import v17_ceiling as C          # noqa: E402
from experiments import v17_variant as VV         # noqa: E402

V = VV.V
NEAR_S = 2.        # a found run "at the same moment": its merge completes within 2 s of the same driver's IDM run


def _jsonl(path):
    return [json.loads(x) for x in path.read_text(encoding='utf-8').splitlines() if x.strip()]


def window_metrics(directory, agent, graded):
    """One car's graded window in one run; `graded` is the grade's entry for that run (its 'cars' lists the cars
    that don't qualify)."""
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    steps = G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)
    quality = G.episode_quality(steps, report, G.RULES)
    episode = sorted(directory.glob('episode-*'))[0]
    out = dict(others_failing=sorted(a for a, q in quality.items() if a != agent and not q['qualified']),
               native_emergencies=[dict(vehicle=e['vehicle'], time_s=e['time_s'], ours=e['ours'])
                                   for e in C.gate_detail(directory)['native_emergencies']])
    if agent not in steps:
        if agent in graded['cars']:
            raise ValueError(f'{directory}: {agent} has no graded merge here but the grade lists it')
        return dict(out, graded=False)
    car = steps[agent]
    idx = G.window(car)
    q = quality[agent]
    if q['qualified'] == (agent in graded['cars']):
        raise ValueError(f'{directory}: {agent} qualified={q["qualified"]} disagrees with the grade')
    history = [car[i]['sample'] for i in idx]
    t0, t1 = car[idx[0]]['t'], car[idx[-1]]['t']
    braking = [s['neighbor_acceleration'] for s in history if s['neighbor_acceleration'] is not None]
    jerks = [abs(s['jerk']) for s in history if s['jerk'] is not None]
    out.update(graded=True, qualified=q['qualified'], speed_match=round(q['speed_match_fraction'], 3),
               window_s=[round(t0, 1), round(t1, 1)], merge_done_s=next((s['t'] for s in car if s['completed']), None),
               neighbor_min=round(min(braking), 2) if braking else None,
               neighbor_below_3=sum(1 for b in braking if b < -3.),
               stop_s=round(sum(s['stopped'] for s in history) * .1, 1),
               approach_stop_s=round(q['full_approach_stop_seconds'], 1),
               peak_jerk_m_s3=round(max(jerks), 1) if jerks else None,
               override_fraction=round(sum(s['override'] for s in history) / len(history), 3))
    log = episode / 'neighbour-braking.jsonl'
    if not log.exists():
        out['braking_in_window'] = None
        return out
    cars = {}
    for x in _jsonl(log):
        if x['agent'] != agent or not (t0 - 1e-6 <= x['time_s'] <= t1 + 1e-6):
            continue
        c = cars.setdefault(x['braking'], dict(ours=x['braking_ours'], min_m_s2=x['acceleration_m_s2'], samples=0,
                                               times_s=[], gap_m=[], places=set(), gap_rear=False,
                                               leader_is_subject=False, leader_gap_m=[]))
        c['min_m_s2'] = min(c['min_m_s2'], x['acceleration_m_s2'])
        c['samples'] += 1
        c['times_s'].append(x['time_s'])
        c['gap_m'].append(x['bumper_gap_m'])
        c['leader_gap_m'].append(x['leader_gap_m'])
        c['places'].add(f"{x['side']}-{x['position']}")
        c['gap_rear'] = c['gap_rear'] or bool(x['braking_is_gap_rear'])
        c['leader_is_subject'] = c['leader_is_subject'] or bool(x['leader_is_agent'])
    for c in cars.values():
        gaps = [g for g in c['gap_m'] if g is not None]
        leader = [g for g in c['leader_gap_m'] if g is not None]
        c.update(times_s=[min(c['times_s']), max(c['times_s'])], places=sorted(c['places']),
                 gap_m=[round(min(gaps), 1), round(max(gaps), 1)] if gaps else None,
                 leader_gap_m=[round(min(leader), 1), round(max(leader), 1)] if leader else None)
    out['braking_in_window'] = cars
    return out


def shift(idm, variant):
    if not (idm.get('graded') and variant.get('graded')):
        return None
    if idm['merge_done_s'] is None or variant['merge_done_s'] is None:
        return None
    return round(variant['merge_done_s'] - idm['merge_done_s'], 1)


def main():
    out = VV.out_dir()
    shutil.copyfile(out / 'report.json', HERE / 'report.json')
    report = json.loads((out / 'report.json').read_text(encoding='utf-8'))
    data, cars = C.baseline()
    variant_records, variant_graded = C._first(out), C.grade(out)
    v12_records = C._first(C.out_dir('b-checks'), V.V12)
    v12_graded = C.grade(C.out_dir('b-checks'))
    search_graded, search_records = C.search_graded()
    log_records = C._first(C.out_dir('b-search'), V.V11)
    log_graded = C.grade(C.out_dir('b-search'))
    rows, checked = {}, 0
    for row, subject in sorted(cars.items()):
        drivers = [(V.V12, 'v12')]
        if row in VV.TARGET_ROWS:
            drivers += [(t['driver'], f"c{t['candidate']}") for t in
                        sorted((t for t in C.search_tasks() if t['row'] == row),
                               key=lambda t: t['candidate'] if t['candidate'] != 7 else 99)]
        runs = {}
        for driver, name in drivers:
            records, graded = (v12_records, v12_graded) if driver == V.V12 else (search_records, search_graded)
            idm = window_metrics(records[(driver, row)]['directory'], subject, graded[(driver, row)])
            var = window_metrics(variant_records[(driver, row)]['directory'], subject, variant_graded[(driver, row)])
            checked += 2
            entry = dict(driver=driver, passed=dict(idm=graded[(driver, row)]['passed'],
                                                    variant=variant_graded[(driver, row)]['passed']),
                         failures=dict(idm=graded[(driver, row)]['failures'],
                                       variant=variant_graded[(driver, row)]['failures']),
                         idm=idm, variant=var, merge_shift_s=shift(idm, var))
            if driver == V.V12 and (V.V11, row) in log_records:
                if log_records[(V.V11, row)]['trace_sha'] != v12_records[(V.V12, row)]['trace_sha']:
                    raise ValueError(f'Row {row}: v11\'s b-search trace is not v12\'s')
                logged = window_metrics(log_records[(V.V11, row)]['directory'], subject, log_graded[(V.V11, row)])
                checked += 1
                entry['idm']['braking_in_window'] = logged['braking_in_window']
                entry['idm']['braking_log_from'] = 'b-search expert v11 (the same trace as v12)'
            runs[name] = entry
        found_by = report['rows'][str(row)]['found_by']
        near = sorted(name for name, e in runs.items() if e['passed']['variant'] and e['merge_shift_s'] is not None
                      and abs(e['merge_shift_s']) <= NEAR_S)
        rows[str(row)] = dict(subject=subject, cause=VV.CAUSES[row], target=row in VV.TARGET_ROWS, found_by=found_by,
                              passing_runs_at_the_same_moment=near, runs=runs)
    study = C.study_records()
    study_graded = {row: g for (driver, row), g in C.grade(C.STUDY_RUN).items() if driver == V.V11}
    sample, shifts = {}, []
    for row in report['sample'] and sorted(int(r) for r in report['sample']):
        g_idm, g_var = study_graded[row], variant_graded[(V.V11, row)]
        car_ids = sorted(json.loads((Path(study[row]['directory']) / 'report.json').read_text(encoding='utf-8'))
                         .get('quality_merges') or {})
        per_car = {}
        for agent in car_ids:
            idm = window_metrics(study[row]['directory'], agent, g_idm)
            var = window_metrics(variant_records[(V.V11, row)]['directory'], agent, g_var)
            checked += 2
            s = shift(idm, var)
            if s is not None:
                shifts.append(abs(s))
            per_car[agent] = dict(qualified=dict(idm=idm.get('qualified'), variant=var.get('qualified')),
                                  speed_match=dict(idm=idm.get('speed_match'), variant=var.get('speed_match')),
                                  merge_done_s=dict(idm=idm.get('merge_done_s'), variant=var.get('merge_done_s')),
                                  neighbor_min=dict(idm=idm.get('neighbor_min'), variant=var.get('neighbor_min')),
                                  merge_shift_s=s)
        sample[str(row)] = dict(case=g_idm['case'], passed=dict(idm=g_idm['passed'], variant=g_var['passed']),
                                failures=dict(idm=g_idm['failures'], variant=g_var['failures']), cars=per_car)
    summary = dict(
        found=report['found'], target_found=report['target_found'], rule=report['rule'],
        target_found_at_the_same_moment=sorted(int(r) for r, v in rows.items()
                                               if v['target'] and v['passing_runs_at_the_same_moment']),
        sample_passing=dict(idm=sum(v['passed']['idm'] for v in sample.values()),
                            variant=sum(v['passed']['variant'] for v in sample.values()), rows=len(sample)),
        sample_merge_shift_abs_s=dict(cars=len(shifts), median=round(statistics.median(shifts), 1),
                                      within_2_s=sum(1 for s in shifts if s <= NEAR_S), largest=max(shifts)),
        windows_checked_against_the_grade=checked)
    (HERE / 'compare.json').write_text(json.dumps(dict(summary=summary, rows=rows, sample=sample), indent=1,
                                                  sort_keys=True, default=sorted) + '\n', encoding='utf-8',
                                       newline='\n')
    print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    main()
