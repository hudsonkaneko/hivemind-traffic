"""Plan v16 decision v16-16: how the merge gate grades a car's approach at a yield entry, read on held-out-7.

Offline and read-only: it reads expert v12's saved held-out-7 episodes (outputs/highway-merge-v16/benchmark/held-out-7,
not in Git) and writes approach-review.json beside this file. Nothing is simulated and no gate is changed.
- Option 1, the grading held-out-7 was recorded under (v15's rules, the queued-rear rule at 5 m/s, the Adams waiver),
  as experiments/v16_benchmark.grade_records applies it. Every row must reproduce rows.json.gz's verdict.
- 'From the stop line', a what-if only: the same grading with no sample before the stop line counted (a sample the
  follow gate records as a yield entry is made ineligible). Every other check is kept, the coverage guard included.
- For each car that fails the speed match with samples at a yield entry: its misses before and after the stop line,
  and each miss before the line against the environment's gap plan (pre_action.gap_plan) and what v12 was waiting
  for (its expert.jsonl record):
    plan_rear_waited  v12 yields to the car the plan would merge in front of (the plan's rear);
    same_front        v12 waits only for the plan's own front car, or for nothing (holding, running up, committed);
    other_car         v12 waits for a car that is neither the plan's front nor its rear.

usage, from the repository root: python documentation/evidence/v16-benchmark/held-out-7/approach-review.py
"""
import gzip
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))
from experiments import v15_regrade as G          # noqa: E402
from experiments import v16_regrade as V          # noqa: E402

RUN = ROOT / 'outputs/highway-merge-v16/benchmark/held-out-7'
DRIVER, ROW_SET = 'rule:expert-v12', 'v16-held-out-7'


def first_records():
    found = {}
    for line in (RUN / 'results.jsonl').read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        f = record['fields']
        if record['attempt'] == 'first' and f['driver'] == DRIVER and f['row_set'] == ROW_SET:
            found.setdefault(f['row'], record)
    return found


def from_the_stop_line(steps):
    """The what-if: every yield-entry sample made ineligible."""
    return {agent: [dict(s, eligible=s['eligible'] and not (s['follow'] or {}).get('yield_entry')) for s in car]
            for agent, car in steps.items()}


def verdict(steps, report, record, directory):
    quality = G.episode_quality(steps, report, G.RULES)
    result = G.verdict(report, quality)
    result, _ = V.waive_unreachable_pass(result, record['fields']['case'], directory, report)
    return quality, result


def classify(directory, agent, steps, misses):
    """Counts of each miss before the line against the gap plan and v12's own record at that decision."""
    times = {round(steps[i]['pre_time'], 1): i for i in misses}
    plans = {}
    trace = sorted(directory.glob('episode-*'))[0]
    with gzip.open(trace / 'actions.jsonl.gz', 'rt', encoding='utf-8') as handle:
        for raw in handle:
            line = json.loads(raw)
            pre = (((line.get('agents') or {}).get(agent) or {}).get('v04_reward_audit') or {}).get('pre_action') or {}
            if pre and round(pre['time_s'], 1) in times:
                plans[round(pre['time_s'], 1)] = pre.get('gap_plan') or {}
    own = {}
    for raw in (trace / 'expert.jsonl').read_text(encoding='utf-8').splitlines():
        x = json.loads(raw)
        if x['agent'] == agent:
            own[round(x['t'], 1)] = x
    kinds, phases, speeds, targets = Counter(), Counter(), [], []
    for t, i in sorted(times.items()):
        plan, rec = plans[t], own[t]
        junction = rec.get('junction') or {}
        waited = set(junction.get('waited_for') or ())
        if plan.get('rear_id') and plan['rear_id'] in waited:
            kinds['plan_rear_waited'] += 1
        elif waited <= {plan.get('front_id')}:
            kinds['same_front'] += 1
        else:
            kinds['other_car'] += 1
        phases[(rec.get('wait') or {}).get('phase') or ('committed' if junction.get('committed') else 'none')] += 1
        speeds.append(steps[i]['speed'])
        targets.append(plan.get('target_m_s') or 0.)
    return dict(kinds=dict(kinds), v12_phase=dict(phases), median_speed_m_s=round(statistics.median(speeds), 2),
                median_plan_target_m_s=round(statistics.median(targets), 2))


def main():
    saved = json.loads(gzip.open(HERE / 'rows.json.gz', 'rt', encoding='utf-8').read())
    rows, cars = {}, []
    for row, record in sorted(first_records().items()):
        directory = RUN / 'episodes' / record['key'][:16] / 'first'
        report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
        steps = V.episode_steps(directory, report, V.WIDE_WAIT_M_S)
        quality, today = verdict(steps, report, record, directory)
        assert bool(today['passed']) == saved[str(row)]['rebaselined'], f'row {row} does not reproduce'
        _, line_only = verdict(from_the_stop_line(steps), report, record, directory) if steps else (None, today)
        rows[row] = dict(case=record['fields']['case'], option_1=bool(today['passed']),
                         option_1_failures=today['failures'], from_the_stop_line=bool(line_only['passed']),
                         from_the_stop_line_failures=line_only['failures'])
        for agent, q in quality.items():
            car = steps[agent]
            idx = G.window(car)
            band = G.bands(car, G.RULES, first=idx[0])
            counted = [i for i in idx if car[i]['eligible']]
            before = [i for i in counted if (car[i]['follow'] or {}).get('yield_entry')]
            if q['speed_match_fraction'] >= .9 or not before:
                continue
            after = [i for i in counted if i not in before]
            miss_b = [i for i in before if not G.speed_match(car[i], band[i])]
            miss_a = [i for i in after if not G.speed_match(car[i], band[i])]
            cars.append(dict(row=row, agent=agent, case=record['fields']['case'],
                             speed_match=round(q['speed_match_fraction'], 3), counted=len(counted), window=len(idx),
                             before_line=len(before), missed_before=len(miss_b),
                             too_slow_before=sum(1 for i in miss_b if car[i]['speed'] < band[i][0] - G.TOLERANCE_M_S),
                             after_line=len(after), missed_after=len(miss_a),
                             **classify(directory, agent, car, miss_b)))
    totals = Counter()
    for c in cars:
        totals.update(c['kinds'])
        totals.update({f'phase_{k}': v for k, v in c['v12_phase'].items()})
    result = dict(
        schema='highway_merge_v16_approach_review_v01', driver=DRIVER, row_set=ROW_SET,
        run='outputs/highway-merge-v16/benchmark/held-out-7', rows=len(rows),
        option_1_passed=sum(r['option_1'] for r in rows.values()),
        from_the_stop_line_passed=sum(r['from_the_stop_line'] for r in rows.values()),
        flips=dict(gained=[r for r, v in rows.items() if v['from_the_stop_line'] and not v['option_1']],
                   lost=[r for r, v in rows.items() if v['option_1'] and not v['from_the_stop_line']]),
        failing_cars=cars, missed_before_line=sum(c['missed_before'] for c in cars),
        too_slow_before_line=sum(c['too_slow_before'] for c in cars),
        cars_matching_every_sample_after_line=sum(1 for c in cars if not c['missed_after']),
        totals=dict(sorted(totals.items())),
        per_row={str(r): v for r, v in rows.items()})
    (HERE / 'approach-review.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    print(f"option 1: {result['option_1_passed']} of {len(rows)}; from the stop line (what-if): "
          f"{result['from_the_stop_line_passed']}; gained {result['flips']['gained']}, lost {result['flips']['lost']}")
    print(f"failing cars with yield-entry samples: {len(cars)} on rows {sorted({c['row'] for c in cars})}; misses before "
          f"the line {result['missed_before_line']} ({result['too_slow_before_line']} too slow); cars matching every "
          f"sample after it: {result['cars_matching_every_sample_after_line']}")
    print('totals', result['totals'])


if __name__ == '__main__':
    main()
