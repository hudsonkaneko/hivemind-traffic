"""Hive-mind end goal v01: a scoreboard of its marks for a finished run (documentation/hivemind-end-goal-v01.md).

The user, November 30, 2026: "ok lets continuie while continually looking at the tests and metrics". This reads a
finished code check or benchmark step (any folder a worker pool wrote: results.jsonl and its episodes) and prints,
for every driver in it, the marks the end goal names, so each change to a driver is looked at the same way. Nothing
is simulated.

It is a look, not the exam. A code check is two rows, and the exam's marks are fixed for the exam's own rows.

Per driver, over the rows it ran:
- gates: rows that pass as recorded, and with the grading the fresh rows are reported with (option 1);
- safety: collisions, emergency braking and cut-ins (marks M1 to M3);
- requests asked and completed;
- the ramp cars at yield entries: how many, how many stand behind another car when the row starts ("later"), their
  speed when they cross the stop line and how many cross under 10 m/s (mark C3), seconds under 2 m/s before it, and
  how many later cars merged through a gap a helper opened for them (a request of theirs that ended "done": mark C1);
- against a baseline driver on the same rows and cars: how much sooner each ramp car finished its merge (mark C2);
- for driver v06: the ramp cars that ran up on a helper's commitment, where and how fast they were when they began,
  and the hardest braking of a helper or of the car behind one.

`--beside` adds the drivers of other finished folders on the same rows, so a driver whose trace has not changed
(rule:hivemind-v05) need not be run again in every check.

Usage (with .venv-traffic's Python, from this worktree):
    python -m experiments.hivemind_marks outputs/hivemind-mappo/code-check-26 --baseline rule:hivemind-v05 \
        --beside outputs/hivemind-mappo/code-check-23
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SLOW_M_S, CRAWL_M_S, DT = 10., 2., .1


def ramp_cars(directory):
    """{car: what it did at its yield entry} of one saved episode, from its decision records and its report."""
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    events = (report.get('hivemind') or {}).get('events') or []
    asked = Counter(e['car'] for e in events if e['event'] == 'ask')
    done = Counter(e['car'] for e in events if e['event'] == 'done')
    by = {}
    with open(sorted(directory.glob('episode-*/expert.jsonl'))[0], encoding='utf-8') as handle:
        for line in handle:
            record = json.loads(line)
            if record.get('junction'):
                by.setdefault(record['agent'], []).append(record)
    out = {}
    for car, plan in by.items():
        first = plan[0]
        later = any(kind == 'own' and gap < first['junction']['stop_line'] for kind, _, gap in first.get('leaders') or [])
        out[car] = dict(later=later, start_m=first['junction']['stop_line'], entry_m_s=plan[-1]['v'],
                        crawl_s=round(sum(r['v'] < CRAWL_M_S for r in plan) * DT, 1),
                        plan_s=round(plan[-1]['t'] - first['t'], 1), asked=asked.get(car, 0), done=done.get(car, 0),
                        with_place_s=round(sum(bool(r['junction'].get('turn')) for r in plan) * DT, 1),
                        promised_s=round(sum(bool(r['junction'].get('promised')) for r in plan) * DT, 1),
                        # driver v06: decisions it ran up on its helper's commitment, and how far from its stop
                        # line and how fast it was at the first of them
                        bonded_s=round(sum(bool(r['junction'].get('bonded')) for r in plan) * DT, 1),
                        bonded_at=next(((r['junction']['stop_line'], round(r['v'], 2)) for r in plan
                                        if r['junction'].get('bonded')), None))
    return out


def cooperation(directory):
    """What one saved episode's report says of the calls: driver v06's count of run-ups on a commitment, and the
    hardest braking of a helper and of a car behind one."""
    report = json.loads((Path(directory) / 'report.json').read_text(encoding='utf-8'))
    hive = report.get('hivemind') or {}
    pays = hive.get('who_pays') or {}
    return dict(order=hive.get('order'), hardest_helper_m_s2=pays.get('hardest_helper_m_s2'),
                hardest_behind_m_s2=pays.get('hardest_behind_m_s2'), helper_lost_s=pays.get('helper_lost_s'))


def read(folder):
    """{(driver, row_set, row): what one episode shows} of a pool's folder."""
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_check as K
    from experiments import v16_benchmark as V16
    folder = Path(folder).resolve()
    records = B._records(folder)
    graded = {}
    for driver, row_set in sorted({(d, s) for d, s, _ in records}):
        try:
            for row, g in V16.grade_records(str(folder), driver, row_set, added_rule=True, wide=True).items():
                graded[(driver, row_set, row)] = bool(g['rebaselined'])
        except Exception as error:                        # a look still shows the recorded gates
            print(f'(option-1 grading not available for {driver} on {row_set}: {type(error).__name__}: {error})')
    out = {}
    for slot, record in records.items():
        directory = B._episode(folder, record)
        out[slot] = dict(case=record['fields']['case'], seed=record['fields']['seed'], recorded=bool(record['passed']),
                         option_1=graded.get(slot), events=record.get('events') or {},
                         trace_sha=record['trace_sha'], ramp=ramp_cars(directory),
                         movement=K.movement(directory), cooperation=cooperation(directory))
    return out


def summary(episodes, driver, baseline=None):
    """One driver's marks over its rows; `baseline` names the driver its ramp cars' merge times are set against."""
    mine = {slot: e for slot, e in episodes.items() if slot[0] == driver}
    # the ramp-car marks are for the two yield ramps: I-110's merging cars pass a yield entry too, before their lane ends
    cars = [dict(c, slot=slot, car=car) for slot, e in mine.items() if 'i110' not in e['case']
            for car, c in e['ramp'].items()]
    later = [c for c in cars if c['later']]
    events = Counter()
    for e in mine.values():
        events.update({k: v for k, v in e['events'].items() if v})
    sooner = []
    for slot, e in mine.items():
        other = episodes.get((baseline,) + slot[1:]) if baseline else None
        if other is None or baseline == driver:
            continue
        if 'i110' in e['case']:
            continue
        for car in e['ramp']:
            a, b = e['movement'].get(car, {}).get('merge_completed_t'), other['movement'].get(car, {}).get('merge_completed_t')
            if a is not None and b is not None:
                sooner.append(b - a)
    graded = [e['option_1'] for e in mine.values() if e['option_1'] is not None]
    order = Counter()
    for e in mine.values():
        order.update((e.get('cooperation') or {}).get('order') or {})
    hardest = [(e.get('cooperation') or {}).get(key) for e in mine.values()
               for key in ('hardest_helper_m_s2', 'hardest_behind_m_s2')]
    hardest = [h for h in hardest if h is not None]
    bonded = [c for c in cars if c.get('bonded_s')]
    return dict(driver=driver, rows=len(mine), recorded_gates=sum(e['recorded'] for e in mine.values()),
                bond=dict(order) or None, bonded_cars=len(bonded),
                bonded_entry_m_s=round(statistics.fmean(c['entry_m_s'] for c in bonded), 2) if bonded else None,
                bonded_at=[c['bonded_at'] for c in bonded],
                hardest_braking_for_a_call_m_s2=min(hardest) if hardest else None,
                option_1_gates=sum(graded) if graded else None, events=dict(events),
                asked=sum(c['asked'] for c in cars), done=sum(c['done'] for c in cars),
                ramp_cars=len(cars), later_cars=len(later),
                later_with_a_gap=sum(c['done'] > 0 for c in later),
                later_with_a_place=sum(c['with_place_s'] > 0 for c in later),
                later_promised=sum(c['promised_s'] > 0 for c in later),
                slow_entries=sum(c['entry_m_s'] < SLOW_M_S for c in cars),
                entry_m_s=round(statistics.fmean(c['entry_m_s'] for c in cars), 2) if cars else None,
                later_entry_m_s=round(statistics.fmean(c['entry_m_s'] for c in later), 2) if later else None,
                crawl_s=round(sum(c['crawl_s'] for c in cars), 1), plan_s=round(sum(c['plan_s'] for c in cars), 1),
                sooner_than_baseline_s=None if not sooner else round(statistics.fmean(sooner), 2),
                compared_cars=len(sooner))


def show(s, baseline=None):
    """One driver's marks as a few lines of text."""
    gates = f'{s["recorded_gates"]} of {s["rows"]} rows as recorded'
    if s['option_1_gates'] is not None:
        gates = f'{s["option_1_gates"]} of {s["rows"]} rows (option 1), {gates}'
    lines = [f'{s["driver"]}', f'   gates: {gates} | safety events: {s["events"] or "none"}',
             f'   requests: {s["asked"]} asked, {s["done"]} completed',
             f'   ramp cars: {s["ramp_cars"]}, of them later in their line: {s["later_cars"]} '
             f'(with a place {s["later_with_a_place"]}, with a helper holding {s["later_promised"]}, '
             f'merged through a gap a helper opened {s["later_with_a_gap"]})  [mark C1]',
             f'   crossing the stop line: mean {s["entry_m_s"]} m/s (later cars {s["later_entry_m_s"]}), under '
             f'{SLOW_M_S:.0f} m/s: {s["slow_entries"]} of {s["ramp_cars"]}  [mark C3] | under {CRAWL_M_S:.0f} m/s for '
             f'{s["crawl_s"]} s in all | from first plan to crossing {s["plan_s"]} s in all']
    if s.get('bond') is not None:
        lines.append(f'   ran up on a helper\'s commitment: {s["bonded_cars"]} ramp cars (crossing at mean '
                     f'{s["bonded_entry_m_s"]} m/s; first run-up at (m from the line, m/s) {s["bonded_at"]}) | '
                     f'the driver\'s own count {s["bond"]}')
    if s.get('hardest_braking_for_a_call_m_s2') is not None:
        lines.append(f'   hardest braking of a helper or the car behind one: {s["hardest_braking_for_a_call_m_s2"]} m/s^2')
    if s['sooner_than_baseline_s'] is not None:
        lines.append(f'   against {baseline}: each ramp car finished its merge {s["sooner_than_baseline_s"]:+} s sooner '
                     f'on average over {s["compared_cars"]} cars (positive is sooner)  [mark C2]')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('folder')
    parser.add_argument('--baseline', help='the driver the ramp cars\' merge times are set against')
    parser.add_argument('--beside', nargs='*', default=[],
                        help='other finished folders whose drivers are shown beside this one\'s (same rows): a '
                             'driver whose trace has not changed need not be run again in every check')
    args = parser.parse_args(argv)
    episodes = read(args.folder)
    for other in args.beside:
        for slot, episode in read(other).items():
            episodes.setdefault(slot, episode)
    result = [summary(episodes, driver, args.baseline) for driver in sorted({slot[0] for slot in episodes})]
    for s in result:
        print(show(s, args.baseline))
    same = {}
    for (driver, row_set, row), e in episodes.items():
        same.setdefault((row_set, row), {})[driver] = e['trace_sha'][:12]
    for slot, traces in sorted(same.items()):
        print(f'   {slot[0]} row {slot[1]} traces: {traces}')
    return result


if __name__ == '__main__':
    main()
