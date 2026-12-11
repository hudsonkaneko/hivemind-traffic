"""Paired report of travel time to goal: hivemind on against hivemind off, run for run on the same seeds.

Reads the folders written by experiments/goal_legs_run.py (legs.csv, cars.csv, run.json; traffic/goal_legs.py says
what each column is). A leg is compared with itself: legs are matched by (car, leg number), and a leg is in the
comparison only if it counts in both runs (after the warm-up, started early enough to finish at 3x free flow). The
statistical unit is the seed: each seed gives one paired difference per figure, and the spread is across seeds.

Figures (each for on, off and on - off):
  delay_median_s, delay_p90_s, delay_mean_s      delay per leg (travel - free-flow), goal cars
  tti_median, tti_p90                            travel time index per leg
  missed_split_rate                              share of legs with at least one missed split
  unfinished_legs                                legs kept at their delay so far (a lower bound)
  goals_per_car_hour                             arrived counted legs per hour of goal-car time (faster cars start
                                                 more legs, so this stands beside the delay)
  total_lost_s_all_cars                          lost time of every car in the measured window, regular cars
                                                 included: did goal cars get faster by slowing everyone else?
  regular_delay_s_per_km                         lost time per km of the regular cars alone
  bins                                           delay median by route length (default under 2, 2-5, over 5 km)

    python experiments/goal_legs_report.py --on RUN_ON_SEED1 RUN_ON_SEED2 --off RUN_OFF_SEED1 RUN_OFF_SEED2 --out DIR
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path

BINS_M = (2000., 5000.)
SCHEMA = 'goal_legs_report_v01'
COVERAGE_MIN = .5      # a run should count at least half the legs that start after its warm-up
# two-sided 95% t quantiles by degrees of freedom (1..30); beyond, 1.96
T95 = [12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228, 2.201, 2.179, 2.160, 2.145, 2.131,
       2.120, 2.110, 2.101, 2.093, 2.086, 2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042]


def _rows(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def quantile(xs, q):
    xs = sorted(xs)
    if not xs:
        return float('nan')
    at = q * (len(xs) - 1)
    lo, hi = math.floor(at), math.ceil(at)
    return xs[lo] + (xs[hi] - xs[lo]) * (at - lo)


def load(folder):
    folder = Path(folder)
    run = json.loads((folder / 'run.json').read_text(encoding='utf-8'))
    legs = _rows(folder / 'legs.csv')
    for r in legs:
        for k in ('leg', 'counted', 'missed_splits', 'lane_changes', 'reroutes', 'teleports'):
            r[k] = int(r[k])
        for k in ('start_t', 'end_t', 'travel_s', 'freeflow_s', 'delay_s', 'tti', 'route_m', 'lost_s'):
            r[k] = float(r[k])
    cars = _rows(folder / 'cars.csv')
    for c in cars:
        for k in ('time_s', 'distance_m', 'lost_s'):
            c[k] = float(c[k])
    return dict(run=run, legs=legs, cars=cars, folder=str(folder))


def figures(legs, cars, bins=BINS_M):
    """The figures of one run over the given legs (and every car of the run)."""
    delays = [r['delay_s'] for r in legs]
    goal_time_h = sum(c['time_s'] for c in cars if c['kind'] == 'hivemind') / 3600.
    regular = [c for c in cars if c['kind'] == 'regular']
    reg_km = sum(c['distance_m'] for c in regular) / 1000.
    edges = (0.,) + tuple(bins) + (math.inf,)
    by_bin = {}
    for lo, hi in zip(edges, edges[1:]):
        name = f'{lo / 1000:g}-{hi / 1000:g}km' if hi < math.inf else f'over_{lo / 1000:g}km'
        part = [r['delay_s'] for r in legs if lo <= r['route_m'] < hi]
        by_bin[name] = dict(legs=len(part), delay_median_s=quantile(part, .5) if part else None)
    return dict(
        legs=len(legs),
        delay_median_s=quantile(delays, .5), delay_p90_s=quantile(delays, .9),
        delay_mean_s=statistics.fmean(delays) if delays else float('nan'),
        tti_median=quantile([r['tti'] for r in legs], .5), tti_p90=quantile([r['tti'] for r in legs], .9),
        missed_split_rate=(sum(r['missed_splits'] > 0 for r in legs) / len(legs)) if legs else float('nan'),
        unfinished_legs=sum(r['status'] == 'unfinished' for r in legs),
        goals_per_car_hour=(sum(r['status'] == 'arrived' for r in legs) / goal_time_h) if goal_time_h else None,
        total_lost_s_all_cars=sum(c['lost_s'] for c in cars),
        regular_delay_s_per_km=(sum(c['lost_s'] for c in regular) / reg_km) if reg_km else None,
        bins=by_bin)


NUMERIC = ('delay_median_s', 'delay_p90_s', 'delay_mean_s', 'tti_median', 'tti_p90', 'missed_split_rate',
           'unfinished_legs', 'goals_per_car_hour', 'total_lost_s_all_cars', 'regular_delay_s_per_km')


def pair(on, off, bins=BINS_M):
    """One seed: the legs counted in both runs, and the figures of each run on them."""
    if on['run'].get('seed') != off['run'].get('seed'):
        raise ValueError(f"Seeds differ: {on['folder']} has {on['run'].get('seed')}, "
                         f"{off['folder']} has {off['run'].get('seed')}")
    key = lambda r: (r['car'], r['leg'])                                     # noqa: E731
    a = {key(r): r for r in on['legs'] if r['counted'] and r['kind'] == 'hivemind'}
    b = {key(r): r for r in off['legs'] if r['counted'] and r['kind'] == 'hivemind'}
    both = sorted(set(a) & set(b))
    mismatch = [k for k in both if (a[k]['goal_edge'], a[k]['goal_pos']) != (b[k]['goal_edge'], b[k]['goal_pos'])]
    if mismatch:
        raise ValueError(f'{len(mismatch)} paired legs have different goals (first: {mismatch[0]}): not the same '
                         'goal sequence')
    fa = figures([a[k] for k in both], on['cars'], bins)
    fb = figures([b[k] for k in both], off['cars'], bins)
    diff = {k: (fa[k] - fb[k]) if fa[k] is not None and fb[k] is not None else None for k in NUMERIC}
    per_leg = [a[k]['delay_s'] - b[k]['delay_s'] for k in both]
    excluded = {}
    for name, run in (('on', on), ('off', off)):
        ex = {}
        for r in run['legs']:
            if r['kind'] != 'hivemind':
                continue
            why = r['excluded_by'] or ('counted' if r['counted'] else 'unknown')
            ex[why] = ex.get(why, 0) + 1
        ex['counted_in_this_run_only'] = sum(1 for k in (a if name == 'on' else b) if k not in set(both))
        after = ex.get('counted', 0) + ex.get('late_start', 0)
        ex['coverage'] = round(ex.get('counted', 0) / after, 3) if after else None
        excluded[name] = ex
    return dict(seed=on['run'].get('seed'), paired_legs=len(both), on=fa, off=fb, diff=diff,
                per_leg_delay_diff_median_s=quantile(per_leg, .5) if per_leg else None,
                legs_by_status=excluded, on_folder=on['folder'], off_folder=off['folder'])


def across(seeds):
    """Mean, standard deviation and 95% t interval of each paired difference over the seeds."""
    out = {}
    for k in NUMERIC:
        xs = [s['diff'][k] for s in seeds if s['diff'][k] is not None and not math.isnan(s['diff'][k])]
        if not xs:
            continue
        mean = statistics.fmean(xs)
        sd = statistics.stdev(xs) if len(xs) > 1 else None
        half = (T95[min(len(xs) - 2, 29)] if len(xs) <= 31 else 1.96) * sd / math.sqrt(len(xs)) if sd else None
        out[k] = dict(seeds=len(xs), mean=mean, sd=sd, ci95=None if half is None else [mean - half, mean + half])
    return out


def paired(on_dirs, off_dirs, bins=BINS_M):
    if len(on_dirs) != len(off_dirs):
        raise ValueError('Give one hivemind-off run for each hivemind-on run')
    seeds = [pair(load(a), load(b), bins) for a, b in zip(on_dirs, off_dirs)]
    return dict(schema=SCHEMA, seeds=seeds, across_seeds=across(seeds),
                note='on - off; the unit is the seed. A leg counts only if it counts in both runs.')


def _f(x, digits=2):
    if x is None:
        return '-'
    if isinstance(x, float) and math.isnan(x):
        return 'n/a'
    return f'{x:.{digits}f}' if isinstance(x, float) else str(x)


def markdown(report, labels=('on', 'off')):
    lines = ['# Travel time to goal: paired report', '',
             f'{len(report["seeds"])} seed(s). {labels[0]} vs {labels[1]}; differences are {labels[0]} - '
             f'{labels[1]}. Delays in seconds per goal leg.', '']
    head = '| seed | paired legs | figure | ' + f'{labels[0]} | {labels[1]} | diff |'
    lines += [head, '| --- | ---: | --- | ---: | ---: | ---: |']
    for s in report['seeds']:
        for k in NUMERIC:
            lines.append(f"| {s['seed']} | {s['paired_legs']} | {k} | {_f(s['on'][k])} | {_f(s['off'][k])} | "
                         f"{_f(s['diff'][k])} |")
    lines += ['', '## Across seeds', '', '| figure | seeds | mean diff | sd | 95% CI |', '| --- | ---: | ---: | ---: | --- |']
    for k, v in report['across_seeds'].items():
        ci = '-' if v['ci95'] is None else f"{_f(v['ci95'][0])} to {_f(v['ci95'][1])}"
        lines.append(f"| {k} | {v['seeds']} | {_f(v['mean'])} | {_f(v['sd'])} | {ci} |")
    lines += ['', '## Legs by status (goal cars, every leg logged)', '']
    for s in report['seeds']:
        lines.append(f"- seed {s['seed']}: {labels[0]} {s['legs_by_status']['on']}; "
                     f"{labels[1]} {s['legs_by_status']['off']}")
    low = [(s['seed'], n, s['legs_by_status'][n]['coverage']) for s in report['seeds'] for n in ('on', 'off')
           if (s['legs_by_status'][n]['coverage'] or 0.) < COVERAGE_MIN]
    if low:
        lines += ['', f'**Warning:** under {COVERAGE_MIN:.0%} of the legs started after the warm-up count in '
                  + ', '.join(f'seed {seed} {n} ({c})' for seed, n, c in low)
                  + '. The counted legs are the short ones; run longer (30 measured minutes or more).']
    lines += ['', '## Delay median by route length', '']
    for s in report['seeds']:
        parts = [f"{b}: {_f(s['on']['bins'][b]['delay_median_s'])} vs {_f(s['off']['bins'][b]['delay_median_s'])} "
                 f"({s['on']['bins'][b]['legs']} legs)" for b in s['on']['bins']]
        lines.append(f"- seed {s['seed']}: " + '; '.join(parts))
    return '\n'.join(lines) + '\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--on', nargs='+', required=True, help='run folders with hivemind on, one per seed')
    ap.add_argument('--off', nargs='+', required=True, help='run folders with hivemind off, same seeds, same order')
    ap.add_argument('--labels', nargs=2, default=('on', 'off'))
    ap.add_argument('--bins-km', nargs='*', type=float, default=[b / 1000. for b in BINS_M])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    report = paired(a.on, a.off, tuple(1000. * b for b in a.bins_km))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'report.json').write_text(json.dumps(report, indent=1) + '\n', encoding='utf-8')
    (out / 'report.md').write_text(markdown(report, a.labels), encoding='utf-8')
    print((out / 'report.md').read_text(encoding='utf-8'))


if __name__ == '__main__':
    main()
