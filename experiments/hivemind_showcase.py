"""Hive-mind showcase plan v01, Phases A and B: the first four scenes, their checks and their recordings.

The user, December 1, 2026: "Yes, start", in answer to "Start the first four scenes (record and render, Phases A to
C)?" (documentation/hivemind-showcase-plan-v01.md).

A scene is one row shown under two or three drivers. Every episode in it is a run the benchmark or a code check
already saved; nothing here is a new result. This module:
- names each scene's row and clips, and where each clip's saved run is (`SCENES`);
- reads what the saved runs say (`facts`) and applies the scene's check, written in the plan before any filming
  (`check`);
- picks scene S5's row by the plan's rule (`pick_s5`);
- records each clip for the renderer (`record`): experiments/hivemind_video.py runs the episode once more with
  positions recorded, uncharged, and stops unless it gives the saved trace exactly.

The films are kinematic replays: every car is placed where SUMO recorded it. Nothing is driven with physics.

    python -m experiments.hivemind_showcase check S1 S2 S4 S5      # the checks, from the saved runs
    python -m experiments.hivemind_showcase pick                    # scene S5's row, by the plan's rule
    python -m experiments.hivemind_showcase record S1 --out outputs/hivemind-mappo/showcase-01
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_showcase_v01'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-showcase'
CHECKS = ROOT / 'outputs/hivemind-mappo'                 # the code checks' folders: code-check-<n>
V05, V06, V12 = 'rule:hivemind-v05', 'rule:hivemind-v06', 'rule:expert-v12'
GAP = 'rule:hivemind-v04-gap06'
SAFETY = ('collisions', 'emergencies', 'controlled_emergencies', 'stops', 'cut_ins')

# A clip's source is ('step', a benchmark step) or ('check', a code check's number).
SCENES = {
    'S1': dict(title='Synchronized merge with communication', row_set='hivemind-train', row=31,
               clips=(dict(name='v05', driver=V05, source=('step', 'd2-02')),
                      dict(name='v06', driver=V06, source=('step', 'd2-02')))),
    'S2': dict(title='Close following, and the lead car braking hard', row_set='v15-development', row=61,
               clips=(dict(name='v12', driver=V12, source=('step', 'p2-02')),
                      dict(name='gap06-brake', driver=GAP + '-brake', source=('step', 'p2-05')),
                      dict(name='gap06-brake-loss', driver=GAP + '-brake-loss', source=('step', 'p2-05')))),
    'S4': dict(title='The radio fails', row_set='hivemind-val', row=1,
               clips=(dict(name='v06', driver=V06, source=('check', 26)),
                      dict(name='v06-loss30', driver=V06 + '-loss30', source=('check', 27)),
                      dict(name='v06-silent-late', driver=V06 + '-silent-late', source=('check', 28)))),
    # the row is the one `pick_s5` gives (tests/test_hivemind_showcase.py holds the rule to its saved answer)
    'S5': dict(title='A cooperative lane change where a lane ends', row_set='hivemind-val', row=56,
               clips=(dict(name='v12', driver=V12, source=('step', 'p3-04')),
                      dict(name='v05', driver=V05, source=('step', 'p2-06')))),
}
S5_ROWS = tuple(range(54, 60))                 # hivemind-val's I-110 rows with every car ours
LIMITS = dict(s1_through_gap=2, s1_slowest_m_s=2., s1_entry_m_s=8., s1_brake_m_s2=2.,
              s2_headway_s=.8, s2_car_seconds=100., s2_gap_m=10., s4_merge_s=.5, s5_slowest_m_s=5.)


# --------------------------------------------------------------------------- the saved runs

def saved(row_set, row, clip):
    """(the saved record, its episode folder) of a clip."""
    from experiments import hivemind_benchmark as B
    kind, which = clip['source']
    if kind == 'step':
        out = B.out_dir(which)
        record = B._records(out)[(clip['driver'], row_set, row)]
    else:
        out = CHECKS / f'code-check-{which}'
        record = None
        for line in (out / 'results.jsonl').read_text(encoding='utf-8').splitlines():
            found = json.loads(line) if line.strip() else None
            if found and found['attempt'] == 'first' and (found['fields']['driver'], found['fields']['row_set'],
                                                          found['fields']['row']) == (clip['driver'], row_set, row):
                record = found
        if record is None:
            raise KeyError(f'{clip["driver"]} on {row_set} row {row} is not in code check {which}')
    return record, out / 'episodes' / record['key'][:16] / 'first'


def episode_facts(driver, record, directory):
    """What one saved episode says: safety events, each car's movement, the ramp cars, the requests, the seconds
    all vehicles spend on the road, and (for a close-following driver) the following record."""
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_check as K
    from experiments import hivemind_marks as M
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    hive = report.get('hivemind') or {}
    population = report.get('population_metrics') or {}
    follow = B.following(driver, directory, report, {})
    try:
        ramp = M.ramp_cars(directory)
    except (IndexError, FileNotFoundError):
        ramp = {}
    return dict(driver=driver, trace_sha=record['trace_sha'], passed_as_recorded=bool(record['passed']),
                events={k: int(record['events'].get(k, 0)) for k in SAFETY}, movement=K.movement(directory), ramp=ramp,
                tally=hive.get('tally'), who_pays=hive.get('who_pays'),
                on_road_all_s=round(population.get('total_on_road_sum', 0) * .1, 1),
                follow=None if follow is None else follow['summary'])


def facts(scene):
    """{clip name: `episode_facts`} of a scene, from its saved runs."""
    s = SCENES[scene]
    out = {}
    for clip in s['clips']:
        record, directory = saved(s['row_set'], s['row'], clip)
        out[clip['name']] = episode_facts(clip['driver'], record, directory)
    return out


# --------------------------------------------------------------------------- the checks (the plan's, in code)

def _line(text, passed, value):
    return dict(line=text, passed=bool(passed), value=value)


def _quiet(f):
    return not any(f['events'].values())


def _merges(f):
    return {car: m['merge_completed_t'] for car, m in f['movement'].items() if m['merge_completed_t'] is not None}


def check_s1(found, o=LIMITS):
    f, b = found['v06'], found['v05']
    ramp = f['ramp']
    through = sum(c['done'] > 0 for c in ramp.values())
    slowest = min(f['movement'][car]['lowest_m_s'] for car in ramp)
    entry = min(c['entry_m_s'] for c in ramp.values())
    pays = f['who_pays'] or {}
    hardest = min([x for x in (pays.get('hardest_helper_m_s2'), pays.get('hardest_behind_m_s2')) if x is not None],
                  default=0.)
    return [_line('at least two ramp cars merge through a gap a helper opened', through >= o['s1_through_gap'], through),
            _line('no ramp car drops under 2 m/s', slowest >= o['s1_slowest_m_s'], slowest),
            _line('every ramp car crosses its line at 8 m/s or more', entry >= o['s1_entry_m_s'], round(entry, 1)),
            _line('no car brakes harder than 2 m/s2 for a request', hardest >= -o['s1_brake_m_s2'], round(hardest, 2)),
            _line('no collision, emergency braking, stop or cut-in', _quiet(f), f['events']),
            _line('all 16 vehicles spend less time on the road than under v05',
                  f['on_road_all_s'] < b['on_road_all_s'], round(f['on_road_all_s'] - b['on_road_all_s'], 1))]


def check_s2(found, o=LIMITS):
    brake, loss = found['gap06-brake']['follow'], found['gap06-brake-loss']['follow']
    return [_line('the pairs hold a mean headway of 0.8 s or less for at least 100 car-seconds',
                  brake['short_mean_headway_s'] <= o['s2_headway_s'] and brake['short_seconds'] >= o['s2_car_seconds'],
                  [brake['short_mean_headway_s'], brake['short_seconds']]),
            _line('no contact when the lead car brakes hard, and the smallest gap stays above 10 m',
                  found['gap06-brake']['events']['collisions'] == 0 and brake['gap_ours_m'] > o['s2_gap_m'],
                  brake['gap_ours_m']),
            _line('the same with 30% of status messages lost',
                  found['gap06-brake-loss']['events']['collisions'] == 0 and loss['gap_ours_m'] > o['s2_gap_m'],
                  loss['gap_ours_m'])]


def check_s4(found, o=LIMITS):
    plain, late = _merges(found['v06']), _merges(found['v06-silent-late'])
    worst = max((abs(late[car] - t) for car, t in plain.items() if car in late), default=None)
    faults = [found['v06-loss30'], found['v06-silent-late']]
    return [_line('no collision and no emergency braking in either clip',
                  all(f['events'][k] == 0 for f in faults for k in ('collisions', 'emergencies',
                                                                     'controlled_emergencies')),
                  [f['events'] for f in faults]),
            _line('with the helper silent mid-merge, every merge time is within 0.5 s of the run without the fault',
                  worst is not None and set(plain) == set(late) and worst <= o['s4_merge_s'] + 1e-9,
                  None if worst is None else round(worst, 2))]


def check_s5(found, o=LIMITS):
    f, b = found['v05'], found['v12']
    mine, theirs = _merges(f), _merges(b)
    slowest = min((f['movement'][car]['lowest_m_s'] for car in mine), default=None)
    sooner = {car: round(theirs[car] - t, 1) for car, t in mine.items() if car in theirs}
    done = (f['tally'] or {}).get('done', 0)
    return [_line('a request completes', done >= 1, done),
            _line('the merging cars never drop under 5 m/s', slowest is not None and slowest >= o['s5_slowest_m_s'],
                  slowest),
            _line('no safety event', _quiet(f), f['events']),
            _line('every merging car finishes sooner than under expert v12', bool(sooner) and min(sooner.values()) > 0.,
                  sooner)]


CHECK = dict(S1=check_s1, S2=check_s2, S4=check_s4, S5=check_s5)


def check(scene, found=None):
    """The scene's check on its saved runs: every line, and whether all hold."""
    found = facts(scene) if found is None else found
    lines = CHECK[scene](found)
    return dict(scene=scene, title=SCENES[scene]['title'], row_set=SCENES[scene]['row_set'], row=SCENES[scene]['row'],
                lines=lines, passed=all(line['passed'] for line in lines),
                clips={name: dict(driver=f['driver'], trace_sha=f['trace_sha']) for name, f in found.items()})


# --------------------------------------------------------------------------- scene S5's row

def s5_candidate(row, v05, v12):
    """One I-110 row against the plan's rule: v05 passes, a request of v05's completes, and every car that merges
    finishes sooner than under expert v12. Returns the seconds gained in all, or None if the rule is not met.
    `v05` and `v12` are the benchmark's saved rows (gates, hivemind tally, movement)."""
    if not v05['gates']['option_1'] or ((v05.get('hivemind') or {}).get('tally') or {}).get('done', 0) < 1:
        return None
    mine = {c: m['merge_completed_t'] for c, m in v05['movement'].items() if m['merge_completed_t'] is not None}
    theirs = {c: m['merge_completed_t'] for c, m in v12['movement'].items() if m['merge_completed_t'] is not None}
    if not mine or set(mine) != set(theirs) or any(theirs[c] - mine[c] <= 0. for c in mine):
        return None
    return round(sum(theirs[c] - mine[c] for c in mine), 1)


def pick_s5(rows=S5_ROWS):
    """Scene S5's row: among the rows that meet the rule, the one whose merging cars gain most in all."""
    from experiments import hivemind_benchmark as B
    from experiments import v15_runner as R
    v05 = R.read_results(B.EVIDENCE / 'p2-06' / 'rows.summary.json')
    v12 = R.read_results(B.EVIDENCE / 'p3-04' / 'rows.summary.json')
    gains = {row: s5_candidate(row, v05[f'{V05}|hivemind-val|{row}'], v12[f'{V12}|hivemind-val|{row}']) for row in rows}
    met = {row: gain for row, gain in gains.items() if gain is not None}
    if not met:
        raise ValueError('No I-110 row meets scene S5\'s rule')
    return dict(row=max(met, key=lambda row: (met[row], -row)), gains=gains)


# --------------------------------------------------------------------------- recording

def record(scene, out):
    """Record every clip of a scene for the renderer, one process a clip (experiments/hivemind_video.py). Each must
    give its saved trace, or that tool stops. Returns each clip's summary."""
    s, out = SCENES[scene], Path(out)
    done = {}
    for clip in s['clips']:
        saved_record, _ = saved(s['row_set'], s['row'], clip)
        name = f'{scene}-{clip["name"]}'
        subprocess.run([sys.executable, str(ROOT / 'experiments/hivemind_video.py'), '--row-set', s['row_set'],
                        '--row', str(s['row']), '--driver', clip['driver'], '--expect', saved_record['trace_sha'],
                        '--name', name, '--out', str(out)], check=True, cwd=ROOT)
        done[clip['name']] = json.loads((out / f'{name}.json').read_text(encoding='utf-8'))
    return done


def write(scene, result, recorded=None):
    """Keep a scene's check (and, once recorded, its clips' records) in the evidence folder."""
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    kept = dict(schema=SCHEMA, kind='Kinematic replay of saved SUMO episodes. Not a physics drive.', **result)
    if recorded is not None:
        kept['recorded'] = {name: {k: r[k] for k in ('driver', 'trace_sha', 'expected_trace_sha',
                                                     'same_trace_as_benchmark', 'decisions', 'simulated_seconds',
                                                     'clock_seconds', 'charged', 'frames')}
                            for name, r in recorded.items()}
    (EVIDENCE / f'{scene}.json').write_text(json.dumps(kept, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                            newline='\n')
    return kept


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('check', 'pick', 'record'))
    parser.add_argument('scenes', nargs='*')
    parser.add_argument('--out')
    args = parser.parse_args(argv)
    if args.command == 'pick':
        print(json.dumps(pick_s5(), indent=1))
        return
    for scene in args.scenes:
        result = check(scene)
        recorded = record(scene, args.out) if args.command == 'record' else None
        write(scene, result, recorded)
        print(f'{scene} {result["title"]} ({result["row_set"]} row {result["row"]}): '
              + ('all lines hold' if result['passed'] else 'A LINE FAILS'))
        for line in result['lines']:
            print(f'   {"ok " if line["passed"] else "NO "} {line["line"]}: {line["value"]}')
        if recorded:
            for name, r in recorded.items():
                print(f'   recorded {name}: same trace {r["same_trace_as_benchmark"]}, {r["frames"]} frames, '
                      f'{r["clock_seconds"]} s')


if __name__ == '__main__':
    main()
