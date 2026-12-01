"""Hive-mind MAPPO plan v01, Phase 1: uncharged code checks of the cooperative pieces in SUMO.

A code check is the v15 convention for plumbing: one or two rows, not a benchmark result, not charged to the study
time, and never a held-out row. This runner keeps to that: it refuses more than two rows, refuses any held-out row
set, refuses to start while a charged run holds the study's lock, and runs at below-normal priority with at most
two worker processes.

What a check answers:
- **Does the new code change nothing until asked?** Each row is run with every driver given. Drivers that must make
  the same decisions (expert v12, and rule:hivemind-v01-off, both in the new environment class) must give the same
  trace hash, and `--baseline` compares them with a saved results file from the benchmark's own environment.
- **Do the calls run at all?** For the cooperative driver, the episode's `hivemind` report is printed: calls asked
  and how each ended, messages delivered and lost, and what each call cost its helper.
- **What did the cars do?** For every driver, each of our cars' movement on the row: when it changed lanes and
  finished merging, its lowest speed and its seconds below 5 m/s before that, and when it made its last decision.
  The cooperative driver's are printed beside the first driver's, car by car. A result is judged by this, not by
  the counts.

Usage (with .venv-traffic's Python, from this worktree):
    python experiments/hivemind_check.py --row-set v15-development --rows 0 \
        --drivers rule:expert-v12 rule:hivemind-v01-off rule:hivemind-v01 --out outputs/hivemind-mappo/code-check-01
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_code_check_v01'
MAX_ROWS, MAX_WORKERS = 2, 2


def lock_path():
    """The shared study lock a charged benchmark step holds while it runs (experiments/v15_ledger.py)."""
    from experiments.run_highway_flow_rl_v09 import shared_study_directory
    return Path(shared_study_directory()) / 'active.lock'


def baseline_traces(path, row_set):
    """{row: (driver, trace hash)} of a saved results.jsonl for one row set."""
    out = {}
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        if line.strip():
            r = json.loads(line)
            if r['fields']['row_set'] == row_set and r['attempt'] == 'first':
                out.setdefault(r['fields']['row'], (r['fields']['driver'], r['trace_sha']))
    return out


def movement(directory):
    """{car: what it did} of one saved episode: when its lane change began and its merge completed, its lowest speed
    and its seconds below 5 m/s before the merge completed (over the whole episode if it never did), and the time
    of its last decision."""
    import gzip
    episode = next(Path(directory).glob('episode-*'))
    cars = {}
    with gzip.open(episode / 'actions.jsonl.gz', 'rt', encoding='utf-8') as handle:
        for line in handle:
            record = json.loads(line)
            for car, info in record['agents'].items():
                state = ((info.get('v04_reward_audit') or {}).get('pre_action') or {}).get('ego_state') or {}
                c = cars.setdefault(car, dict(speeds=[], lane_change_t=None, merge_completed_t=None, last_t=None))
                t = round(record['time'] - .1, 1)
                c['last_t'] = t
                if c['lane_change_t'] is None and (info.get('maneuver') or {}).get('in_progress'):
                    c['lane_change_t'] = t
                if c['merge_completed_t'] is None and info.get('merge_completed'):
                    c['merge_completed_t'] = t
                if c['merge_completed_t'] is None and state.get('speed') is not None:
                    c['speeds'].append(state['speed'])
    return {car: dict(lane_change_t=c['lane_change_t'], merge_completed_t=c['merge_completed_t'], last_t=c['last_t'],
                      lowest_m_s=round(min(c['speeds']), 2) if c['speeds'] else None,
                      below_5_s=round(sum(v < 5. for v in c['speeds']) * .1, 1))
            for car, c in sorted(cars.items())}


def matched(first, other):
    """Car by car, `other` less `first`: seconds later it made its last decision and finished merging, and the
    change in its seconds below 5 m/s. Positive is worse."""
    out = {}
    for car in sorted(set(first) & set(other)):
        a, b = first[car], other[car]
        merge = (None if a['merge_completed_t'] is None or b['merge_completed_t'] is None
                 else round(b['merge_completed_t'] - a['merge_completed_t'], 1))
        out[car] = dict(last_decision_s=round(b['last_t'] - a['last_t'], 1), merge_completed_s=merge,
                        below_5_s=round(b['below_5_s'] - a['below_5_s'], 1))
    return out


def run(row_set, rows, drivers, out, workers=1, baseline=None):
    from experiments import hivemind_pool                      # noqa: F401  (registers the drivers and row set)
    from experiments import v15_pool as P
    rows = [int(r) for r in rows]
    if not rows or len(set(rows)) > MAX_ROWS:
        raise SystemExit(f'A code check is one or two rows, not {len(set(rows))}')
    if 'held-out' in row_set:
        raise SystemExit('Held-out rows are run once, as benchmark steps, never as code checks')
    if row_set == 'hivemind-val2':
        raise SystemExit("hivemind-val2 is plan v02's fresh validation set: Phase 3's steps only, never a code check")
    if row_set == 'hivemind-confirm-i110':
        raise SystemExit("hivemind-confirm-i110 is plan v02's confirmation set: its own step only, never a code check")
    if not 1 <= workers <= MAX_WORKERS:
        raise SystemExit(f'workers: 1 to {MAX_WORKERS}')
    lock = lock_path()
    if lock.exists():
        raise SystemExit(f'A charged run holds {lock}: no code check starts while it runs')
    out = Path(out).resolve()
    if out.exists():
        raise SystemExit(f'{out} exists: a check writes into a new folder')
    tasks = [P.Task(row_set, r, d, run='hivemind-code-check') for r in rows for d in drivers]
    with P.WorkerPool(workers, out, backend='libsumo', round_index=24, priority='below_normal') as pool:
        result = pool.run(tasks, canary=False)
    known = baseline_traces(baseline, row_set) if baseline else {}
    checks = []
    for task, record in zip(tasks, result.records):
        report = json.loads((Path(record['directory']) / 'report.json').read_text(encoding='utf-8'))
        hive = report.get('hivemind')
        checks.append(dict(
            movement=movement(record['directory']),
            row=task.row, driver=task.driver, case=record['fields']['case'], seed=record['fields']['seed'],
            trace_sha=record['trace_sha'], report_sha=record['report_sha'], passed_recorded_gates=record['passed'],
            failures=record['failures'], events=record['events'], decisions=record['decisions'],
            seconds=round(record['seconds'], 1), simulated_seconds=record['simulated_seconds'],
            baseline=None if task.row not in known else dict(
                driver=known[task.row][0], same_trace=known[task.row][1] == record['trace_sha']),
            hivemind=None if hive is None else dict(tally=hive['tally'], who_pays=hive['who_pays'],
                                                    groups=hive['groups'], channel=hive['channel']['counts'],
                                                    calls=hive['calls'], events=hive.get('events'))))
    same = {}
    for row in sorted(set(rows)):
        mine = [c for c in checks if c['row'] == row]
        same[row] = {c['driver']: c['trace_sha'] == mine[0]['trace_sha'] for c in mine}
        for c in mine[1:]:
            c['against_first_driver'] = matched(mine[0]['movement'], c['movement'])
    summary = dict(schema=SCHEMA, charged=False, row_set=row_set, rows=rows, drivers=list(drivers), workers=workers,
                   clock_seconds=round(result.clock_seconds, 1), decisions=result.decisions,
                   same_trace_as_first_driver=same, checks=checks)
    (out / 'check.json').write_text(json.dumps(summary, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                    newline='\n')
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--row-set', required=True)
    parser.add_argument('--rows', nargs='+', type=int, required=True)
    parser.add_argument('--drivers', nargs='+', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--baseline', help='a saved results.jsonl to compare trace hashes with')
    args = parser.parse_args(argv)
    summary = run(args.row_set, args.rows, args.drivers, args.out, args.workers, args.baseline)
    for c in summary['checks']:
        line = (f'row {c["row"]} {c["driver"]}: trace {c["trace_sha"][:12]} decisions {c["decisions"]} '
                f'{c["seconds"]} s; recorded gates {"pass" if c["passed_recorded_gates"] else c["failures"]}; '
                f'events {c["events"]}')
        if c['baseline']:
            line += f'; same trace as saved {c["baseline"]["driver"]}: {c["baseline"]["same_trace"]}'
        print(line)
        if c['hivemind']:
            print('   calls', c['hivemind']['tally'])
            print('   who pays', c['hivemind']['who_pays'])
            print('   messages', c['hivemind']['channel'])
        merging = {car: m for car, m in c['movement'].items() if m['merge_completed_t'] is not None}
        for car, m in merging.items():
            line = (f'   {car}: lane change {m["lane_change_t"]} s, merged {m["merge_completed_t"]} s, lowest '
                    f'{m["lowest_m_s"]} m/s, below 5 m/s for {m["below_5_s"]} s, last decision {m["last_t"]} s')
            against = (c.get('against_first_driver') or {}).get(car)
            if against and c['trace_sha'] != summary['checks'][0]['trace_sha']:
                line += (f' | against the first driver: merged {against["merge_completed_s"]:+} s, below 5 m/s '
                         f'{against["below_5_s"]:+} s, last decision {against["last_decision_s"]:+} s')
            print(line)
        later = c.get('against_first_driver')
        if later and c['trace_sha'] != summary['checks'][0]['trace_sha']:
            total = round(sum(v['last_decision_s'] for v in later.values()), 1)
            print(f'   all {len(later)} of our cars together made their last decisions {total:+} s against the first '
                  'driver (positive is later)')
    print('same trace as the first driver:', summary['same_trace_as_first_driver'])
    return summary


if __name__ == '__main__':
    main()
