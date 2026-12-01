"""Hive-mind plan v02, Phase 2: driver v06 and its variants against driver v05 on development rows.

The user, December 1, 2026: "Yes, start Phase 2", in answer to "Start the charged Phase 2 (up to 1,300 s) to measure
v06 against v05 on 120 development rows?" (documentation/hivemind-mappo-plan-v02.md, decision H-16 for Phase 2).

The steps are ordinary charged steps of experiments/hivemind_benchmark.py on their own ledger phase, `hivemind-6`
(step prefix `d2`). That module's report sets a driver against expert v12. This plan's comparison is with driver
v05, so this module names the phase's rows and writes that comparison:

    python -m experiments.hivemind_phase2 rows                      # the 120 development rows, as a block's rows
    python -m experiments.hivemind_phase2 traces d2-01              # v05's rows of a step against its saved traces
    python -m experiments.hivemind_phase2 report d2-02 [d2-03 ...]  # every driver in those steps against v05

Everything below was fixed before any step of the phase was run.

**The rows.** `hivemind-train`'s ten fault-free scenarios at its first 12 seeds: 120 rows. A traffic pattern is a
road and a seed, so they are 36 patterns: 12 on the Pasadena ramp and 12 on the Adams ramp with four rows each (4,
8, 12 and 16 of the 16 cars ours), and 12 at the I-110 lane end with two (8 and 16). Rows of one pattern are not
independent, so drivers are compared pattern by pattern.

**The grading.** A row passes under the grading the fresh rows are reported with (decision v16-7 option 1); the
gates as recorded are shown beside it. A pattern passes when every one of its rows passes.

**The rule for going on to Phase 3** (plan v02, "Phase 2 to 3", with the line added after Phase 1). A v06 driver
passes it when, against v05 on the same rows:
1. the later ramp cars move better: the ramp cars of ours that are not first in their line when the row starts
   finish their merges sooner on average, car by car, and spend no more seconds under 2 m/s before their stop line;
2. it has no collision;
3. it has no more emergency braking and no more cut-ins;
4. no fewer patterns pass the gates;
5. all 16 vehicles together, the human drivers among them, spend no more seconds on the road, summed over the rows
   (the environment's own count of vehicles on the road at every sample).

The fifth is the plan's "all 16 cars make their last decisions no later", measured so that it also counts the human
drivers, who make no decisions. On Phase 1's two code-check rows, where every car is ours, the two measures can be
set side by side.

**What the report cannot show.** Nothing here is run under expert v12, and these rows are development rows: the
driver was shaped on two rows of the sister set `hivemind-val`.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_phase2_v01'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-phase2'
BASELINE = 'rule:hivemind-v05'
TRAIN, VAL = 'hivemind-train', 'hivemind-val'
SAVED_TRACES = 'p2-06'                 # the step whose saved rows hold v05's traces on hivemind-val
SCENARIOS, SEEDS_PER_SCENARIO, SEEDS = 10, 20, 12
GRADING, DT, CRAWL_M_S, SLOW_M_S = 'option_1', .1, 2., 10.
EVENTS = ('collisions', 'emergencies', 'controlled_emergencies', 'cut_ins', 'stops', 'free_road_stops',
          'override_episodes')


def development_rows(seeds=SEEDS):
    """The phase's 120 rows of `hivemind-train`, as a block's rows: each of the ten fault-free scenarios (the row
    set's first ten blocks of 20 seeds) at its first 12 seeds. With fewer `seeds`, the same scenarios at the first
    of those seeds: whole patterns, for a step that has to fit what the phase has left."""
    if not 1 <= seeds <= SEEDS:
        raise ValueError(f'seeds: 1 to {SEEDS}')
    return ','.join(f'{SEEDS_PER_SCENARIO * s}-{SEEDS_PER_SCENARIO * s + seeds - 1}' for s in range(SCENARIOS))


def first_seeds(rows, seeds):
    """`read`'s rows at the phase's first `seeds` seeds only (rows of other row sets are kept)."""
    return {k: r for k, r in rows.items() if k[1] != TRAIN or k[2] % SEEDS_PER_SCENARIO < seeds}


def road(case):
    return 'pasadena' if 'pasadena' in case else 'adams' if 'adams' in case else 'i110'


def pattern(row):
    """A row's traffic pattern: its road and its seed."""
    return road(row['case']), row['seed']


def sign_test(better, worse):
    """The exact two-sided sign test's p for `better` wins and `worse` losses (ties left out); 1 with neither."""
    n, k = better + worse, min(better, worse)
    if n == 0:
        return 1.
    tail = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1., 2. * tail)


# --------------------------------------------------------------------------- reading the steps

def _extra_job(job):
    """What the benchmark's own reader leaves out of a row (a job for a report process): its ramp cars, the
    cooperative driver's counts, and the environment's count of vehicles on the road."""
    from experiments import hivemind_marks as M
    slot, directory = job
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    population = report.get('population_metrics') or {}
    return slot, dict(ramp=M.ramp_cars(directory), cooperation=M.cooperation(directory),
                      on_road_all_s=round(population.get('total_on_road_sum', 0) * DT, 1),
                      on_road_ours_s=round(population.get('controlled_on_road_sum', 0) * DT, 1),
                      trips=[report.get('completed_trips'), report.get('requested_trips')])


def read(steps, processes=None):
    """{(driver, row_set, row): the row} of finished steps: the benchmark's own reading (gates, events, movement,
    calls) with the ramp cars and the road counts, and the row's scenario, road, seed and share of our cars. A slot
    may be in one step only. Nothing is simulated."""
    from concurrent.futures import ProcessPoolExecutor
    from experiments import hivemind_benchmark as B
    built = B._built_rows()
    processes = B.REPORT_PROCESSES if processes is None else processes
    rows = {}
    for step in steps:
        out = B.out_dir(step)
        found = B.read_step(step, processes)
        jobs = [(slot, str(B._episode(out, record))) for slot, record in B._records(out).items()]
        if processes <= 1:
            extras = dict(map(_extra_job, jobs))
        else:
            with ProcessPoolExecutor(max_workers=processes, initializer=B._report_start,
                                     initargs=(B.PRIORITY,)) as pool:
                extras = dict(pool.map(_extra_job, jobs, chunksize=4))
        for slot, item in found.items():
            driver, row_set, row = slot
            if not row_set.startswith('hivemind-'):
                continue                                 # the step's parity row
            if slot in rows:
                raise ValueError(f'{slot} is in two of the steps {list(steps)}')
            info = built[row_set][row]
            rows[slot] = dict(item, step=step, driver=driver, row_set=row_set, row=row,
                              scenario=info.get('scenario'), share=info['controlled_count'],
                              road=road(info['case']['id']), **extras[slot])
    return rows


def traces(step, saved=SAVED_TRACES):
    """v05's rows of a step that an earlier step also ran: how many give the trace saved then, and which do not."""
    from experiments import hivemind_benchmark as B
    from experiments import v15_runner as R
    old = R.read_results(B.EVIDENCE / saved / 'rows.summary.json')
    out = dict(step=step, saved=saved, driver=BASELINE, compared=0, same=0, different=[])
    for (driver, row_set, row), record in sorted(B._records(B.out_dir(step)).items()):
        before = old.get(f'{driver}|{row_set}|{row}')
        if driver != BASELINE or before is None:
            continue
        out['compared'] += 1
        if record['trace_sha'] == before['trace_sha']:
            out['same'] += 1
        else:
            out['different'].append([row_set, row])
    return out


# --------------------------------------------------------------------------- the comparison

def _events(rows):
    return {k: sum(r['events'].get(k, 0) for r in rows) for k in EVENTS}


def _later(rows):
    """[(row slot, car, its record)] of the later ramp cars at the two yield ramps."""
    return [(key, car, c) for key, r in rows.items() if r['road'] != 'i110'
            for car, c in sorted(r['ramp'].items()) if c['later']]


def movement(mine, base):
    """The later ramp cars of the rows both drivers ran: how much sooner each finished its merge (matched car by
    car, positive is sooner), their seconds under 2 m/s before the stop line, and the rest of the scoreboard."""
    keys = sorted(set(mine) & set(base))
    cars = _later({k: mine[k] for k in keys})
    theirs = {(key, car): c for key, car, c in _later({k: base[k] for k in keys})}
    sooner, never = [], 0
    for key, car, _ in cars:
        a = (mine[key]['movement'].get(car) or {}).get('merge_completed_t')
        b = (base[key]['movement'].get(car) or {}).get('merge_completed_t')
        if a is None or b is None:
            never += a is None and b is not None
            continue
        sooner.append(b - a)
    everyone = [c for k in keys if mine[k]['road'] != 'i110' for c in mine[k]['ramp'].values()]
    return dict(later_cars=len(cars), compared=len(sooner), merged_under_baseline_only=never,
                merge_sooner_s=round(statistics.fmean(sooner), 2) if sooner else None,
                merge_sooner_sum_s=round(sum(sooner), 1),
                crawl_s=round(sum(c['crawl_s'] for _, _, c in cars), 1),
                baseline_crawl_s=round(sum(c['crawl_s'] for c in theirs.values()), 1),
                through_a_helpers_gap=sum(c['done'] > 0 for _, _, c in cars),
                baseline_through_a_helpers_gap=sum(c['done'] > 0 for c in theirs.values()),
                ran_up_on_a_commitment=sum(bool(c.get('bonded_s')) for _, _, c in cars),
                ramp_cars=len(everyone),
                slow_entries=sum(c['entry_m_s'] < SLOW_M_S for c in everyone),
                entry_m_s=round(statistics.fmean(c['entry_m_s'] for c in everyone), 2) if everyone else None)


def patterns(mine, base):
    """Pattern by pattern (a road and a seed): the rows that pass under each driver. A pattern passes when all its
    rows pass; the sign test is on the patterns where the two drivers' counts of passing rows differ."""
    keys = sorted(set(mine) & set(base))
    count = {}
    for k in keys:
        entry = count.setdefault(pattern(mine[k]), dict(rows=0, mine=0, base=0))
        entry['rows'] += 1
        entry['mine'] += bool(mine[k]['gates'][GRADING])
        entry['base'] += bool(base[k]['gates'][GRADING])
    better = sorted(p for p, c in count.items() if c['mine'] > c['base'])
    worse = sorted(p for p, c in count.items() if c['mine'] < c['base'])
    return dict(patterns=len(count), passing=sum(c['mine'] == c['rows'] for c in count.values()),
                baseline_passing=sum(c['base'] == c['rows'] for c in count.values()),
                better=[list(p) for p in better], worse=[list(p) for p in worse],
                sign_test_p=round(sign_test(len(better), len(worse)), 4))


def on_road(mine, base):
    """Seconds on the road, this driver less the baseline, summed over the rows both ran (negative is less time):
    all 16 vehicles, our cars, and the human drivers. A row where a trip was not finished under either driver is
    counted apart, since its count stops at the horizon."""
    keys = [k for k in sorted(set(mine) & set(base))]
    whole = [k for k in keys if mine[k]['trips'][0] == mine[k]['trips'][1] and base[k]['trips'][0] == base[k]['trips'][1]]
    everyone = sum(mine[k]['on_road_all_s'] - base[k]['on_road_all_s'] for k in whole)
    ours = sum(mine[k]['on_road_ours_s'] - base[k]['on_road_ours_s'] for k in whole)
    return dict(rows=len(whole), unfinished_rows=len(keys) - len(whole), all_s=round(everyone, 1), ours_s=round(ours, 1),
                humans_s=round(everyone - ours, 1),
                worst_row_s=round(max((mine[k]['on_road_all_s'] - base[k]['on_road_all_s'] for k in whole), default=0.), 1))


def last_decisions(mine, base):
    """Our cars' last decisions, this driver less the baseline, summed (negative is sooner): the ramp cars at the
    yield ramps, and our other cars."""
    ramp = rest = 0.
    for k in sorted(set(mine) & set(base)):
        mark = set(mine[k]['ramp']) if mine[k]['road'] != 'i110' else set()
        for car, m in mine[k]['movement'].items():
            other = base[k]['movement'].get(car)
            if other is None:
                continue
            if car in mark:
                ramp += m['last_t'] - other['last_t']
            else:
                rest += m['last_t'] - other['last_t']
    return dict(ramp_cars_s=round(ramp, 1), other_cars_s=round(rest, 1), all_s=round(ramp + rest, 1))


def rule(found):
    """The rule for going on to Phase 3 (this module's text), from one driver's comparison."""
    m, e, b = found['movement'], found['events'], found['baseline_events']
    checks = dict(
        later_ramp_cars_move_better=bool(m['merge_sooner_s'] is not None and m['merge_sooner_s'] > 0.
                                         and m['crawl_s'] <= m['baseline_crawl_s']),
        no_collision=e['collisions'] == 0,
        no_more_emergency_braking_or_cut_ins=(e['emergencies'] <= b['emergencies']
                                              and e['controlled_emergencies'] <= b['controlled_emergencies']
                                              and e['cut_ins'] <= b['cut_ins']),
        no_fewer_patterns_pass=found['patterns']['passing'] >= found['patterns']['baseline_passing'],
        no_more_seconds_on_the_road=found['on_road']['all_s'] <= 0.)
    return dict(checks, passed=all(checks.values()))


def _gates(rows):
    return dict(rows=len(rows), option_1=sum(bool(r['gates'][GRADING]) for r in rows.values()),
                recorded=sum(bool(r['gates']['recorded']) for r in rows.values()))


def _calls(rows):
    hive = [r['hivemind'] for r in rows.values() if r.get('hivemind')]
    order = {}
    for r in rows.values():
        for k, v in ((r.get('cooperation') or {}).get('order') or {}).items():
            order[k] = order.get(k, 0) + v
    hardest = [h for r in rows.values() for h in ((r.get('cooperation') or {}).get('hardest_helper_m_s2'),
                                                  (r.get('cooperation') or {}).get('hardest_behind_m_s2'))
               if h is not None]
    pays = [h['who_pays'] for h in hive]
    return dict(tally={k: sum(h['tally'][k] for h in hive) for k in (hive[0]['tally'] if hive else {})},
                order=order or None, hardest_braking_m_s2=min(hardest) if hardest else None,
                helper_lost_s=round(sum(p['helper_lost_s'] for p in pays), 1),
                behind_lost_s=round(sum(p['behind_lost_s'] for p in pays), 1),
                background_lost_s=round(sum(p['background_lost_s'] for p in pays), 1))


def compare(rows, driver, baseline=BASELINE):
    """One driver against the baseline on the rows both ran, with the rule. `rows` is `read`'s."""
    mine = {k[1:]: r for k, r in rows.items() if k[0] == driver}
    base = {k[1:]: r for k, r in rows.items() if k[0] == baseline}
    keys = sorted(set(mine) & set(base))
    mine, base = {k: mine[k] for k in keys}, {k: base[k] for k in keys}

    def part(select):
        a = {k: r for k, r in mine.items() if select(r)}
        b = {k: base[k] for k in a}
        return dict(gates=_gates(a), baseline_gates=_gates(b), events=_events(a.values()),
                    baseline_events=_events(b.values()), movement=movement(a, b), on_road=on_road(a, b),
                    last_decisions=last_decisions(a, b))
    found = dict(driver=driver, baseline=baseline, rows=len(keys), gates=_gates(mine), baseline_gates=_gates(base),
                 events=_events(mine.values()), baseline_events=_events(base.values()),
                 patterns=patterns(mine, base), movement=movement(mine, base), on_road=on_road(mine, base),
                 last_decisions=last_decisions(mine, base), calls=_calls(mine), baseline_calls=_calls(base),
                 different_traces=sum(mine[k]['trace_sha'] != base[k]['trace_sha'] for k in keys),
                 by_share={str(share): part(lambda r, share=share: r['share'] == share)
                           for share in sorted({r['share'] for r in mine.values()})},
                 by_road={name: part(lambda r, name=name: r['road'] == name)
                          for name in sorted({r['road'] for r in mine.values()})})
    found['rule'] = rule(found)
    return found


# --------------------------------------------------------------------------- the report

def _line(found):
    g, b, p, m, o, d = (found['gates'], found['baseline_gates'], found.get('patterns'), found['movement'],
                        found['on_road'], found['last_decisions'])
    events = ', '.join(f'{k} {v}' for k, v in found['events'].items() if v) or 'none'
    theirs = ', '.join(f'{k} {v}' for k, v in found['baseline_events'].items() if v) or 'none'
    lines = [f'- Rows passing: {g["option_1"]} of {g["rows"]} (v05 {b["option_1"]}); as recorded {g["recorded"]} '
             f'(v05 {b["recorded"]}).']
    if p is not None:
        lines.append(f'- Patterns passing: {p["passing"]} of {p["patterns"]} (v05 {p["baseline_passing"]}); better '
                     f'in {len(p["better"])} patterns and worse in {len(p["worse"])}, sign test p = {p["sign_test_p"]}.')
    lines += [f'- Safety events: {events} (v05: {theirs}).',
              f'- Later ramp cars ({m["later_cars"]}): merges finished {m["merge_sooner_s"]} s sooner each over '
              f'{m["compared"]} cars; under 2 m/s for {m["crawl_s"]} s (v05 {m["baseline_crawl_s"]} s); through a '
              f'helper\'s gap {m["through_a_helpers_gap"]} (v05 {m["baseline_through_a_helpers_gap"]}); ran up on a '
              f'commitment {m["ran_up_on_a_commitment"]}.',
              f'- All ramp cars ({m["ramp_cars"]}): mean speed at the stop line {m["entry_m_s"]} m/s, under 10 m/s '
              f'{m["slow_entries"]}.',
              f'- Seconds on the road against v05, over {o["rows"]} rows: all 16 vehicles {o["all_s"]:+}, our cars '
              f'{o["ours_s"]:+}, human drivers {o["humans_s"]:+} (worst row {o["worst_row_s"]:+}; '
              f'{o["unfinished_rows"]} rows with an unfinished trip left out).',
              f'- Our cars\' last decisions against v05: ramp cars {d["ramp_cars_s"]:+} s, our other cars '
              f'{d["other_cars_s"]:+} s, all {d["all_s"]:+} s.']
    return lines


def _markdown(result):
    lines = [f'# Hive-mind plan v02, {result.get("phase", "Phase 2")}: steps {", ".join(result["steps"])}'
             + (f' (the first {result["seeds"]} seeds only)' if result.get('seeds') else ''), '',
             f'{result.get("rows_are", "Development rows")}, SUMO only, no physics. Every driver is set against '
             '`rule:hivemind-v05` on the same rows and seeds. Rows pass under the grading the fresh rows are reported '
             'with (option 1). Negative seconds on the road, and negative last decisions, are less time than v05.', '']
    if result.get('charges'):
        for step, c in result['charges'].items():
            lines.append(f'- **{step} charged:** {c["charged_seconds"]:.1f} s and {c["decisions"]:,} decisions, '
                         f'{c["evaluation_episodes"]} episodes on {c["workers"]} workers ({c["status"]}).')
        lines.append('')
    for driver, found in result['drivers'].items():
        r = found['rule']
        lines += [f'## {driver}', '', f'**All {found["rows"]} rows** ({found["different_traces"]} driven differently '
                  f'from v05)', ''] + _line(found)
        c, t = found['calls'], found['calls']['tally']
        if t:
            lines.append(f'- Calls: {t.get("calls")} asked, {t.get("confirmed")} agreed, {t.get("done")} done, '
                         f'{t.get("declined")} declined, {t.get("cancelled")} cancelled; the driver\'s own count '
                         f'{c["order"]}; hardest braking for a call {c["hardest_braking_m_s2"]} m/s²; while calls were '
                         f'live the helpers lost {c["helper_lost_s"]} s, the cars behind them {c["behind_lost_s"]} s '
                         f'({c["background_lost_s"]} s of it human drivers).')
        lines += ['', f'**{result.get("rule_is", "The rule for going on to Phase 3")}:** '
                  + ('met' if r['passed'] else 'not met') + '. '
                  + '; '.join(f'{k.replace("_", " ")}: {"yes" if v else "NO"}' for k, v in r.items() if k != 'passed')
                  + '.', '']
        for title, parts in (('By share of our cars', found['by_share']), ('By road', found['by_road'])):
            lines += [f'**{title}**', '']
            for name, part in parts.items():
                lines += [f'*{name}{" of 16" if title.startswith("By share") else ""}*', ''] + _line(part) + ['']
    return '\n'.join(lines) + '\n'


def report(steps, processes=None, seeds=None, evidence=None, words=None, rows=None):
    """Every driver in the steps against v05, written to documentation/evidence/hivemind-phase2. With `seeds`, on
    the rows of the phase's first `seeds` seeds only, so that a step run on fewer seeds is set beside the others on
    the same rows. A later phase gives its own `evidence` folder and the `words` of its heading (phase, rows_are,
    rule_is), and may pass the `rows` it has read and chosen."""
    from experiments import hivemind_benchmark as B
    from experiments import v15_runner as R
    EVIDENCE = Path(evidence) if evidence is not None else globals()['EVIDENCE']
    rows = read(steps, processes) if rows is None else rows
    if seeds is not None:
        rows = first_seeds(rows, seeds)
    drivers = sorted({k[0] for k in rows} - {BASELINE})
    result = dict(schema=SCHEMA, steps=list(steps), baseline=BASELINE, grading=GRADING, seeds=seeds,
                  drivers={d: compare(rows, d) for d in drivers}, charges={}, **(words or {}))
    for step in steps:
        path = B.out_dir(step) / 'charge.json'
        if path.exists():
            charge = json.loads(path.read_text())
            result['charges'][step] = {k: charge.get(k) for k in ('status', 'charged_seconds', 'decisions',
                                                                  'evaluation_episodes', 'workers')}
    name = '+'.join(steps) + ('' if seeds is None else f'.first-{seeds}-seeds')
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    flat = {'|'.join(str(part) for part in k): {key: v for key, v in r.items() if key != 'movement'}
            for k, r in rows.items()}
    R.write_results(EVIDENCE, f'{name}.rows', flat, summary=dict(steps=list(steps), drivers=drivers))
    (EVIDENCE / f'{name}.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                           newline='\n')
    (EVIDENCE / f'{name}.md').write_text(_markdown(result), encoding='utf-8', newline='\n')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('rows', 'traces', 'report'))
    parser.add_argument('steps', nargs='*')
    parser.add_argument('--seeds', type=int, help='the first so many of the phase\'s 12 seeds only')
    args = parser.parse_args(argv)
    if args.command == 'rows':
        print(development_rows(SEEDS if args.seeds is None else args.seeds))
    elif args.command == 'traces':
        for step in args.steps:
            print(json.dumps(traces(step)))
    else:
        result = report(args.steps, seeds=args.seeds)
        print(_markdown(result))


if __name__ == '__main__':
    main()
