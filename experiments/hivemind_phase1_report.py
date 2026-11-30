"""Hive-mind MAPPO plan v01, Phase 1: the evidence files for the SUMO code checks.

The code checks (experiments/hivemind_check.py) are uncharged one- and two-row runs on development rows. Their
outputs are in outputs/hivemind-mappo/code-check-0N, which Git ignores. This script reads them and writes the two
files that are kept: documentation/evidence/hivemind-phase1/code-checks.json and report.md.

For each check and row it takes, from the check's own summary (check.json): whether expert v12 and the driver with
calls off gave the trace the benchmark saved, the recorded gates and safety events, each merging car's movement, the
call tally and what each call cost its helper. From each episode's own records it adds:
- the merge gate's numbers car by car (report.json);
- every decision at which a background car braked past 3 m/s^2 behind one of our cars (the environment's cut-in
  record, in actions.jsonl.gz);
- the first decision at which each car was asked for something different from expert v12's run;
- the call events with their times.

These are plumbing checks on three development rows, not benchmark results. Nothing here simulates anything.

Run from the repository root with the traffic environment's Python:
    python -m experiments.hivemind_phase1_report
"""
import argparse
import gzip
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = 'hivemind_phase1_code_checks_v02'
LABEL = ('uncharged one- and two-row SUMO code checks on development rows (v15-development rows 0, 22 and 28); '
         'plumbing checks, not benchmark results; nothing charged; libsumo, below-normal priority')
V12, OFF, ON = 'rule:expert-v12', 'rule:hivemind-v01-off', 'rule:hivemind-v01'
BRAKING_M_S2 = 3.           # the cut-in record's and the merge gate's limit on a neighbour's braking
CHECKS = [                  # (check, the code it ran on, what was new in it)
    (1, 'cad6013', 'the first version: the helper follows the asker\'s ghost by the following formula at a lane '
                   'change too, with no floor, and does not withdraw'),
    (2, 'cad6013 plus the first two fixes, not yet committed (committed with the third in 1c60dd0)',
     'beside a lane change the helper matches the asker\'s speed and keeps the gap the lane-change check asks '
     'for; a floor 2 m/s under what it agreed to; it withdraws once the asker is no longer ahead'),
    (3, '1c60dd0', 'a car does not help while its own merge is being graded; a late confirm does not bring a '
                   'withdrawn helper back; rows 28 and 22, where a mainline car of ours is the natural helper'),
    (4, 'ab1068c', 'calls at a yield line switched off; cars beside a lane change placed by the lane map, not '
                   'by headings'),
    (5, 'c30cfa6', 'the asker names the first car behind the gap, not the cheapest offer; rows 28 and 0'),
]
NAMES = {0: 'row 0 (I-110 lane end, three ramp cars)', 22: 'row 22 (Pasadena yield ramp)',
         28: 'row 28 (I-110 lane end, one ramp car)'}


def merging(movement):
    """The cars that completed a merge, from a check's movement table."""
    return {car: m for car, m in movement.items() if m['merge_completed_t'] is not None}


def gate(folder):
    """{car: the merge gate's own numbers} from an episode's report."""
    report = json.loads((Path(folder) / 'report.json').read_text(encoding='utf-8'))
    graded = report.get('v09_graded_quality') or {}
    out = {}
    for car, q in sorted((report.get('quality_merges') or {}).items()):
        if not isinstance(q, dict):
            continue
        calm = (graded.get(car) or {}).get('neighbor_calm_fraction')
        out[car] = dict(qualified=q.get('qualified'), samples=q.get('samples'),
                        speed_match_fraction=round(q['speed_match_fraction'], 3),
                        neighbor_calm_fraction=None if calm is None else round(calm, 3))
    return out


def call_events(folder):
    """The call events an episode's own report recorded, each with its time."""
    report = json.loads((Path(folder) / 'report.json').read_text(encoding='utf-8'))
    return (report.get('hivemind') or {}).get('events') or []


def steps(folder):
    """{time: {car: that decision's record}} from an episode's action log."""
    episode = next(Path(folder).glob('episode-*'))
    with gzip.open(episode / 'actions.jsonl.gz', 'rt', encoding='utf-8') as f:
        return {round(e['time'], 1): e['agents'] for e in map(json.loads, f)}


def hard_braking_behind(rows):
    """Every decision at which a background car braked past 3 m/s^2 with one of our cars as its leader within 40 m:
    the environment's own cut-in record (traffic/highway_flow_rl_v14_cut_in.py), which keeps the excess."""
    out = []
    for t in sorted(rows):
        for car, record in sorted(rows[t].items()):
            cut_in = record.get('v14_cut_in') or {}
            if cut_in.get('followers'):
                out.append(dict(t=t, ahead=car, braking=list(cut_in['followers']),
                                braking_m_s2=round(BRAKING_M_S2 + cut_in['excess_m_s2'], 2)))
    return out


def first_difference(first, other):
    """{car: the first time it was asked for a different acceleration or lane than in the `first` run}."""
    out = {}
    for t in sorted(set(first) & set(other)):
        for car in set(first[t]) & set(other[t]):
            a, b = first[t][car], other[t][car]
            if car not in out and (abs(a['requested_acceleration'] - b['requested_acceleration']) > 1e-9
                                   or a.get('lane_request') != b.get('lane_request')):
                out[car] = t
    return dict(sorted(out.items()))


def brake_text(samples):
    return '; '.join(f'{", ".join(s["braking"])} behind {s["ahead"]} at {s["t"]} s ({s["braking_m_s2"]} m/s²)'
                     for s in samples) or 'none'


def _listed(counts):
    return ', '.join(f'{k} {v}' for k, v in counts.items() if v) or 'none'


def _passed(failures):
    return 'pass' if not failures else 'fail (' + ', '.join(failures) + ')'


def build(checks_root):
    """(the JSON document, the report's lines) for the five checks under `checks_root`."""
    from experiments import hivemind_check as K     # here, so the functions above import without the benchmark
    doc = dict(schema=SCHEMA, label=LABEL, checks=[])
    lines = ['# Hive-mind MAPPO plan v01, Phase 1: the SUMO code checks', '', f'Label: {LABEL}.', '',
             'Each check runs one or two development rows with three drivers: expert v12, `rule:hivemind-v01-off` '
             '(calls off) and `rule:hivemind-v01` (calls on). The first two must give the trace the benchmark saved '
             'for that row (expert v11\'s, which is v12\'s on a merge row). The third is judged by what the cars did.',
             '', '"Against v12" is the same row and seed under expert v12: seconds sooner (-) or later (+).', '',
             'The merge gate passes a merging car when its speed matches the target in at least 90% of the samples '
             'around its merge and no neighbour brakes past 3 m/s² in any of them.', '']
    total_clock, episodes = 0., 0
    for number, code, change in CHECKS:
        folder = Path(checks_root) / f'code-check-0{number}'
        check = json.loads((folder / 'check.json').read_text(encoding='utf-8'))
        where = {}
        for line in (folder / 'results.jsonl').read_text(encoding='utf-8').splitlines():
            r = json.loads(line)
            where[(r['fields']['row'], r['fields']['driver'])] = folder / 'episodes' / r['key'][:16] / r['attempt']
        episodes += len(where)
        for x in check['checks']:               # check 1 ran before the runner recorded movement: read it now
            if 'movement' not in x:
                x['movement'] = K.movement(where[(x['row'], x['driver'])])
        for row in check['rows']:
            first = next(x for x in check['checks'] if x['row'] == row)
            for x in check['checks']:
                if x['row'] == row and x is not first and 'against_first_driver' not in x:
                    x['against_first_driver'] = K.matched(first['movement'], x['movement'])
        total_clock += check['clock_seconds']
        entry = dict(check=number, code=code, change=change, rows=check['rows'], workers=check['workers'],
                     clock_seconds=check['clock_seconds'], decisions=check['decisions'], rows_detail=[])
        lines += [f'## Check {number}', '', f'- **Code:** {code}.', f'- **What was new:** {change}.',
                  f'- **Run:** rows {", ".join(map(str, check["rows"]))}; {check["workers"]} worker(s); '
                  f'{check["clock_seconds"]} s on the clock; {check["decisions"]:,} decisions; uncharged.', '']
        for row in check['rows']:
            mine = {x['driver']: x for x in check['checks'] if x['row'] == row}
            v12, off, on = mine[V12], mine[OFF], mine[ON]
            same = dict(v12_same_as_saved=v12['baseline']['same_trace'],
                        off_same_as_saved=off['baseline']['same_trace'],
                        on_same_as_v12=on['trace_sha'] == v12['trace_sha'])
            hive = on['hivemind']
            a, b = steps(where[(row, V12)]), steps(where[(row, ON)])
            gates = dict(v12=gate(where[(row, V12)]), on=gate(where[(row, ON)]))
            braking = dict(v12=hard_braking_behind(a), on=hard_braking_behind(b))
            differs = first_difference(a, b)
            entry['rows_detail'].append(dict(
                row=row, case=v12['case'], seed=v12['seed'],
                traces=dict(v12=v12['trace_sha'], off=off['trace_sha'], on=on['trace_sha']), **same,
                recorded_gates=dict(v12=v12['failures'], on=on['failures']),
                events=dict(v12=v12['events'], on=on['events']),
                merging_cars=dict(v12=merging(v12['movement']), on=merging(on['movement'])),
                against_v12=on.get('against_first_driver'), calls=hive['tally'], who_pays=hive['who_pays'],
                groups=hive['groups'], messages=hive['channel'], call_records=hive['calls'],
                call_events=call_events(where[(row, ON)]), merge_gate=gates, hard_braking_behind_ours=braking,
                first_request_different_from_v12_t=differs))
            tally = hive['tally']
            lines += [f'**{NAMES[row]}, seed {v12["seed"]}**', '',
                      f'- Same trace as the saved run: expert v12 {"yes" if same["v12_same_as_saved"] else "NO"}, '
                      f'calls off {"yes" if same["off_same_as_saved"] else "NO"}. Calls on: '
                      + ('the same trace as v12 (no call changed anything).' if same['on_same_as_v12']
                         else 'a different trace.'),
                      f'- Calls: {tally["calls"]} asked, {tally["confirmed"]} confirmed, {tally["done"]} done, '
                      f'{tally["declined"]} declined, {tally["helper_cannot"]} ended by the helper, '
                      f'{tally["timed_out"]} timed out.',
                      f'- Recorded gates: v12 {_passed(v12["failures"])}; calls on {_passed(on["failures"])}. Safety '
                      f'events with calls on: {_listed(on["events"])} (v12: {_listed(v12["events"])}).']
            if not same['on_same_as_v12']:
                for car, g in gates['v12'].items():
                    h = gates['on'].get(car) or {}
                    lines.append(f'- Merge gate, {car}: speed match {g["speed_match_fraction"]} under v12 and '
                                 f'{h.get("speed_match_fraction")} with calls on; share of samples with calm '
                                 f'neighbours {g["neighbor_calm_fraction"]} and {h.get("neighbor_calm_fraction")}; '
                                 f'passes {"yes" if g["qualified"] else "no"} and '
                                 f'{"yes" if h.get("qualified") else "no"}.')
                lines.append(f'- A background car braking past 3 m/s² behind one of ours: under v12, '
                             f'{brake_text(braking["v12"])}. With calls on, {brake_text(braking["on"])}.')
                lines.append('- First decision that differs from v12\'s run: '
                             + (', '.join(f'{car} at {t} s' for car, t in differs.items()) or 'none') + '.')
            lines.append('')
            if not same['on_same_as_v12']:
                lines += ['| Car | Lane change or merge under v12 | With calls on | Against v12 | Lowest speed before '
                          'the merge, v12 then calls on | Seconds below 5 m/s, v12 then calls on |',
                          '|---|---|---|---|---|---|']
                for car, m in merging(v12['movement']).items():
                    o, d = on['movement'][car], on['against_first_driver'][car]
                    lines.append(f'| {car} | merged {m["merge_completed_t"]} s | merged {o["merge_completed_t"]} s '
                                 f'| {d["merge_completed_s"]:+} s | {m["lowest_m_s"]} then {o["lowest_m_s"]} m/s '
                                 f'| {m["below_5_s"]} then {o["below_5_s"]} |')
                total = round(sum(v['last_decision_s'] for v in on['against_first_driver'].values()), 1)
                lines += ['', f'All {len(on["against_first_driver"])} of our cars together made their last decisions '
                          f'{total:+} s against v12 (positive is later).', '']
        doc['checks'].append(entry)
    doc['clock_seconds_total'] = round(total_clock, 1)
    doc['episodes'] = episodes
    lines += ['## Notes', '',
              f'- The five checks ran {episodes} episodes and took {total_clock:.1f} s on the clock in all. None was '
              'charged to the study time, and none used a held-out row.',
              '- Check 2 ran on code that was committed only together with the next fix. Every other check ran on '
              'the commit named.',
              '- **Why the merge gate fails on row 28 with calls on (checks 3 and 5).** One background car, `ramp_1`, '
              'is directly behind the ramp car on the ramp. It brakes at 4.5 m/s² for one decision at 5.2 s, as the '
              'ramp car slows. The same brake, at the same moment and of the same size, is in expert v12\'s run of '
              'that row, where the environment counts it as the row\'s one cut-in, as it does here. The ramp car\'s '
              'speed is the same in both runs up to 5.0 s. The helper had started easing off 0.4 s before the brake '
              '(4.8 s), in the next lane. Under v12 the merge ends at 40.5 s, so the gate\'s samples start long '
              'after 5.2 s. With calls on it ends at 10.5 s, and the sample at 5.2 s is one of the 161: that one '
              'sample fails the gate.',
              '- These are plumbing checks on three development rows. They show the code runs and what it did on '
              'those rows. They are not a result about the cooperative driver.', '']
    return doc, lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--checks', type=Path, default=ROOT / 'outputs' / 'hivemind-mappo',
                        help='the folder holding code-check-01 to code-check-05')
    parser.add_argument('--out', type=Path, default=ROOT / 'documentation' / 'evidence' / 'hivemind-phase1')
    args = parser.parse_args(argv)
    doc, lines = build(args.checks)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'code-checks.json').write_text(json.dumps(doc, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                               newline='\n')
    (args.out / 'report.md').write_text('\n'.join(lines), encoding='utf-8', newline='\n')
    print(f'wrote {args.out}: {doc["episodes"]} episodes, {doc["clock_seconds_total"]} s on the clock')


if __name__ == '__main__':
    main()
