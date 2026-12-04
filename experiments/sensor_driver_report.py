"""The sensor driver against driver v05: the report of step sd-01 (documentation/sensor-driver-v01.md).

The user, December 4, 2026: "Yes, run it", to "Should I run it with a 650 s cap? Yes, or not now."

Step sd-01 (experiments/hivemind_benchmark.py, ledger phase hivemind-14) ran rule:hivemind-v05-sensors and
rule:hivemind-v05 once each on hivemind-train rows 40-179. This reads the finished step and writes, nothing
simulated:

- the hive-mind Phase 2 comparison with v05 (experiments/hivemind_phase2.report): gates under option 1 and as
  recorded, patterns, safety events, movement, time on the road, by share of our cars and by road. Phase 2's rule
  for driver v06 is printed with it; here it is a reference, not a pass mark;
- what the sensor driver's cars knew (each episode's sensing.json, summed by share and by road);
- v05's traces here against its saved runs of step d2-02 on the rows both ran (seeds 0-11), to show whether the
  code changes since d2-02 changed v05's driving.

    python -m experiments.sensor_driver_report sd-01 [--d2 PATH-TO-d2-02]
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SENSORS, V05 = 'rule:hivemind-v05-sensors', 'rule:hivemind-v05'
EVIDENCE = ROOT / 'documentation/evidence/sensor-driver-v01'
COUNTS = ('car_steps', 'background_near', 'background_known', 'tracks', 'tracks_on_memory', 'tracks_on_no_car',
          'tracks_off_road', 'limit_checked', 'limit_above_true', 'limit_below_true', 'lane_changes_asked',
          'lane_changes_true_check_refuses')


def sensing(step, rows):
    """Each sensor-driver episode's sensing.json, summed by share of our cars and by road, with the shares."""
    from experiments import hivemind_benchmark as B
    out = B.out_dir(step)
    groups = defaultdict(lambda: defaultdict(int))
    for (driver, row_set, row), record in B._records(out).items():
        if driver != SENSORS:
            continue
        found = sorted(B._episode(out, record).glob('episode-*/sensing.json'))
        path = found[0] if len(found) == 1 else B._episode(out, record) / 'sensing.json'
        if not path.exists():
            groups['missing']['episodes'] += 1
            continue
        found = json.loads(path.read_text(encoding='utf-8'))
        info = rows[(driver, row_set, row)]
        for name in ('all', f'share {info["share"]}', f'road {info["road"]}'):
            groups[name]['episodes'] += 1
            for key in COUNTS:
                groups[name][key] += int(found.get(key, 0))
    result = {}
    for name, g in groups.items():
        g = dict(g)
        near, tracks = g.get('background_near', 0), g.get('tracks', 0)
        g['known_share'] = round(g.get('background_known', 0) / near, 4) if near else None
        g['on_memory_share'] = round(g.get('tracks_on_memory', 0) / tracks, 4) if tracks else None
        g['on_no_car_share'] = round(g.get('tracks_on_no_car', 0) / tracks, 4) if tracks else None
        result[name] = g
    return result


def saved_traces(step, d2):
    """v05 here against v05 in step d2-02, row by row on the rows both ran: same trace or not."""
    from experiments import hivemind_benchmark as B
    here = {k: r['trace_sha'] for k, r in B._records(B.out_dir(step)).items() if k[0] == V05}
    there = {k: r['trace_sha'] for k, r in B._records(Path(d2)).items() if k[0] == V05}
    both = sorted(set(here) & set(there))
    differ = [k[2] for k in both if here[k] != there[k]]
    return dict(rows=len(both), same=len(both) - len(differ), different_rows=differ, d2_02=str(d2))


def report(step, d2=None):
    from experiments import hivemind_phase2 as P2
    rows = P2.read([step])
    words = dict(phase=f'the sensor driver, step {step} (not part of plan v02)',
                 rows_are='hivemind-train rows 40-179 (Pasadena and Adams at 4, 8 and 12 of 16 cars ours, I-110 at 8 '
                          'of 16; 20 seeds each)',
                 rule_is='Phase 2\'s rule for driver v06, for reference only (not a pass mark for the sensor driver)')
    evidence = EVIDENCE / step
    result = P2.report([step], evidence=evidence, words=words, rows=rows)
    extra = dict(step=step, sensing=sensing(step, rows))
    if d2 is not None and (Path(d2) / 'results.jsonl').exists():
        extra['v05_against_d2_02'] = saved_traces(step, d2)
    (evidence / 'sensing.json').write_text(json.dumps(extra, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                           newline='\n')
    return result, extra


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('step')
    parser.add_argument('--d2', help='the folder of step d2-02 (the hive-mind worktree\'s outputs), read only')
    args = parser.parse_args(argv)
    _, extra = report(args.step, args.d2)
    print(json.dumps(extra, indent=1))


if __name__ == '__main__':
    main()
