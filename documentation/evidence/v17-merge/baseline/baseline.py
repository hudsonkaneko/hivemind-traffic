"""Plan v17 step A2: the development baseline of the merges, offline.

Reads expert v11's saved study-01 episodes (outputs/highway-merge-v16/benchmark/study-01, not in Git) and writes
baseline.json beside this file. Nothing is simulated and no gate or recorded verdict changes (decision v16-16).

1. The recorded grading first: every study-01 row is regraded with v15's re-baselined rules, as study-01 was
   (experiments/v16_benchmark.grade_records with added_rule=False). It must give the recorded 385 of 420 and the
   recorded failing rows, row for row, or the script stops.
2. Then option 1, the grading used since held-out-6 (decision v16-7: v15's rules, the queued-rear rule at up to
   5 m/s, the Adams waiver), on the 240 merge rows: the 150 LA merge rows (I-110, Pasadena and Adams) and the 90
   test-road ramp rows. Rows and graded merging cars passing per case, with Wilson 95% intervals.
3. For each car that fails under option 1: its seconds below the speed band (more than 2 m/s under its lower edge)
   before and after the stop line (a sample the follow gate records as a yield entry is before it; I-110 has no
   yield line, so all its samples are 'after'), its seconds above the band, its commit flips (a decision at an
   active yield entry that is not committed right after one that was) and its seconds waiting (at an active yield
   entry, not committed), from its expert.jsonl.

Phase B's rows are the LA merge rows that still fail under option 1.

usage, from the repository root: python documentation/evidence/v17-merge/baseline/baseline.py
"""
import gzip
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))
from experiments import v15_regrade as G          # noqa: E402
from experiments import v16_benchmark as B        # noqa: E402
from experiments import v16_regrade as V          # noqa: E402

STEP = 'study-01'
RUN = ROOT / 'outputs/highway-merge-v16/benchmark' / STEP
DRIVER, ROW_SET = 'rule:expert-v11', 'v16-study'
DT = .1
LA = ('v05-validation-i110-merge', 'v12-val-la-nb-pasadena-model-merge-8of16-medium',
      'v12-val-la-sb-adams-model-merge-8of16-medium', 'v12-val-la-nb-pasadena-model-merge-focused-1of16-medium',
      'v12-val-la-sb-adams-model-merge-focused-1of16-medium')
RAMPS = ('ramp-eval-train-2-lane-ramp120-ramp-started', 'ramp-eval-validation-2-lane-ramp180-ramp-started',
         'ramp-eval-validation-4-lane-ramp180-ramp-started')


def wilson(k, n, z=1.959964):
    """The Wilson score interval for k of n, as (low, high)."""
    if not n:
        return None
    p = k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return round(centre - half, 3), round(centre + half, 3)


def first_records():
    found = {}
    for line in (RUN / 'results.jsonl').read_text(encoding='utf-8').splitlines():
        if line.strip():
            record = json.loads(line)
            f = record['fields']
            if record['attempt'] == 'first' and f['driver'] == DRIVER and f['row_set'] == ROW_SET:
                found.setdefault(f['row'], record)
    return found


def option_1(directory, report, case):
    """Option 1 as experiments/v16_benchmark.grade_records applies it: (steps, quality, verdict)."""
    steps = V.episode_steps(directory, report, V.WIDE_WAIT_M_S)
    quality = G.episode_quality(steps, report, G.RULES)
    verdict = G.verdict(report, quality)
    verdict, _ = V.waive_unreachable_pass(verdict, case, directory, report)
    return steps, quality, verdict


def expert_story(directory, agent):
    """(commit flips, seconds waiting uncommitted at an active yield entry, first decision time at one) from the
    car's own expert.jsonl records."""
    trace = sorted(directory.glob('episode-*'))[0]
    flips, waiting, first, committed = 0, 0, None, None
    for raw in (trace / 'expert.jsonl').read_text(encoding='utf-8').splitlines():
        x = json.loads(raw)
        if x['agent'] != agent:
            continue
        junction = x.get('junction')
        if junction is None:
            committed = None
            continue
        first = x['t'] if first is None else first
        if committed and not junction['committed']:
            flips += 1
        if not junction['committed']:
            waiting += 1
        committed = junction['committed']
    return flips, round(waiting * DT, 1), first


def anatomy(directory, agent, car, quality):
    """One failing car's time below and above the band, before and after the stop line, and its expert's story."""
    idx = G.window(car)
    band = G.bands(car, G.RULES, first=idx[0])
    counted = [i for i in idx if car[i]['eligible']]
    gaps = [round(car[j]['pre_time'] - car[i]['pre_time'], 3) for i, j in zip(idx, idx[1:])]
    if gaps and statistics.median(gaps) != DT:
        raise ValueError(f'{directory} {agent}: samples are not {DT} s apart')
    before = [i for i in counted if (car[i]['follow'] or {}).get('yield_entry')]
    after = [i for i in counted if i not in before]

    def below(ids):
        return round(sum(1 for i in ids if car[i]['speed'] < band[i][0] - G.TOLERANCE_M_S) * DT, 1)

    def above(ids):
        return round(sum(1 for i in ids if car[i]['speed'] > band[i][1] + G.TOLERANCE_M_S) * DT, 1)
    flips, waiting, first = expert_story(directory, agent)
    return dict(speed_match=round(quality['speed_match_fraction'], 3), counted_s=round(len(counted) * DT, 1),
                before_line_s=round(len(before) * DT, 1), below_before_s=below(before), above_before_s=above(before),
                after_line_s=round(len(after) * DT, 1), below_after_s=below(after), above_after_s=above(after),
                stop_s=round(quality['stop_seconds'], 1), commit_flips=flips, waiting_s=waiting,
                first_yield_entry_t=first)


def main():
    report = json.loads((RUN / 'report.json').read_text(encoding='utf-8'))
    recorded = B.grade_records(RUN, DRIVER, ROW_SET, added_rule=False)
    failing = sorted(int(r) for r in report['failing'])
    regraded_failing = sorted(r for r, v in recorded.items() if not v['rebaselined'])
    if len(recorded) != report['rows'] or sum(v['rebaselined'] for v in recorded.values()) != report['rebaselined'] \
            or regraded_failing != failing:
        raise SystemExit(f'study-01 does not reproduce: {sum(v["rebaselined"] for v in recorded.values())} of '
                         f'{len(recorded)} against {report["rebaselined"]} of {report["rows"]}')
    la_failing_recorded = [r for r in failing if recorded[r]['case'] in LA]
    records = first_records()
    rows, cars, per_case = {}, [], defaultdict(lambda: dict(rows=0, rows_passed=0, cars=0, cars_passed=0))
    for row, record in sorted(records.items()):
        case = record['fields']['case']
        if case not in LA + RAMPS:
            continue
        directory = RUN / 'episodes' / record['key'][:16] / 'first'
        saved = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
        steps, quality, verdict = option_1(directory, saved, case)
        passed = bool(verdict['passed'])
        rows[row] = dict(case=case, seed=record['fields']['seed'], recorded=recorded[row]['rebaselined'],
                         option_1=passed, failures=verdict['failures'],
                         cars={a: bool(q['qualified']) for a, q in quality.items()})
        c = per_case[case]
        c['rows'] += 1
        c['rows_passed'] += passed
        c['cars'] += len(quality)
        c['cars_passed'] += sum(1 for q in quality.values() if q['qualified'])
        for agent, q in quality.items():
            if not q['qualified']:
                cars.append(dict(row=row, agent=agent, case=case, **anatomy(directory, agent, steps[agent], q)))
    for c in per_case.values():
        c['rows_interval'], c['cars_interval'] = wilson(c['rows_passed'], c['rows']), wilson(c['cars_passed'], c['cars'])
    phase_b = sorted(r for r, v in rows.items() if v['case'] in LA and not v['option_1'])
    groups = dict(la=LA, ramps=RAMPS)
    totals = {}
    for name, members in groups.items():
        n = sum(per_case[c]['rows'] for c in members)
        k = sum(per_case[c]['rows_passed'] for c in members)
        totals[name] = dict(rows=n, rows_passed=k, rows_interval=wilson(k, n))
    result = dict(schema='highway_merge_v17_baseline_v01', step=STEP, driver=DRIVER, row_set=ROW_SET,
                  run='outputs/highway-merge-v16/benchmark/study-01',
                  reproduced=dict(rows=len(recorded), passed=report['rebaselined'], failing=failing,
                                  la_merge_failing=la_failing_recorded),
                  grading='option 1 (decision v16-7): v15 rules, queued-rear rule at up to 5 m/s, Adams waiver',
                  merge_rows=len(rows), merge_rows_passed=sum(v['option_1'] for v in rows.values()),
                  totals=totals, per_case=dict(sorted(per_case.items())),
                  flipped_by_option_1=dict(
                      gained=[r for r, v in rows.items() if v['option_1'] and not v['recorded']],
                      lost=[r for r, v in rows.items() if v['recorded'] and not v['option_1']]),
                  phase_b_rows=phase_b, failing_cars=cars,
                  per_row={str(r): v for r, v in rows.items()})
    (HERE / 'baseline.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    print(f"reproduced: {report['rebaselined']} of {len(recorded)}; recorded failing LA merge rows "
          f"{la_failing_recorded} ({len(la_failing_recorded)})")
    print(f"option 1: {result['merge_rows_passed']} of {len(rows)} merge rows; totals {totals}")
    for case, c in sorted(per_case.items()):
        print(f"  {c['rows_passed']:3d}/{c['rows']:3d} rows {c['rows_interval']}  {c['cars_passed']:3d}/{c['cars']:3d} "
              f"cars {c['cars_interval']}  {case}")
    print(f"flipped by option 1: {result['flipped_by_option_1']}")
    print(f"Phase B rows ({len(phase_b)}): {phase_b}")
    for c in cars:
        print('  ', {k: c[k] for k in ('row', 'agent', 'speed_match', 'below_before_s', 'below_after_s',
                                       'above_before_s', 'above_after_s', 'commit_flips', 'waiting_s',
                                       'first_yield_entry_t')}, c['case'][:40])


if __name__ == '__main__':
    main()
