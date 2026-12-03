"""Hive-mind showcase, the close line: its checks in SUMO, each measured from the run's own recording.

The user, December 2, 2026: "Yes, build it", in answer to "Build the close line first, about 8 m apart at 60 mph,
with up to 200 s of SUMO checks?" (documentation/hivemind-showcase-driving-v01.md, piece 1).

The line is eight of our cars staged in one lane of the benchmark's 60 mph cruise road (traffic/hivemind_stage.py,
traffic/hivemind_scenarios.STAGES), driven by `rule:hivemind-v05-close02`: 0.2 s behind a talking car of ours, with
0.1 s allowed for the radio and the brakes. **A staged run is a demonstration, not a benchmark result.** It fails
today's following gate by construction, as every gap under 1.5 s does.

A check is one episode of a staged row under one driver id (`CHECKS`). Each check's lines were written here before
it ran (`LIMITS`, `lines`): what the cars must do, in metres and car lengths, not what a log counts. The episode is
run with positions recorded (experiments/hivemind_video.py), so the same run is measured, held against the gap
module's line arithmetic (`expected`) and can be drawn afterwards without running it again.

The SUMO time is counted: every run's clock seconds go into documentation/evidence/hivemind-close-line/runs.json,
and no run starts once `ALLOWANCE_S` could be passed. The time is this piece's own allowance from the user. It is
not charged to the study's ledger, as a code check is not; no held-out row and no benchmark row is run.

    python -m experiments.hivemind_line expect                     # the arithmetic, no SUMO
    python -m experiments.hivemind_line run brake silent           # run checks, measure, keep the evidence
    python -m experiments.hivemind_line measure brake              # measure a run again from its recording
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_close_line_v01'
ROW_SET = 'hivemind-stage'
OUT = ROOT / 'outputs/hivemind-mappo/close-line-01'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-close-line'
ALLOWANCE_S = 200.            # the user's allowance for this piece's SUMO checks
RESERVE_S = 45.               # no run starts unless this much is left: more than one run has taken
# Whose SUMO seconds a run is counted against. `line` is the close line's own 200 s ("Yes, build it"). `merge` is the
# 600 s the user allowed for the merge into the line ("Yes, start it", December 3, 2026), which also pays for the
# three line checks that did not fit the first allowance. Each has its own file of runs.
MERGE_EVIDENCE = ROOT / 'documentation/evidence/hivemind-line-merge'
LEDGERS = dict(
    line=dict(path=EVIDENCE / 'runs.json', seconds=ALLOWANCE_S,
              note='Clock seconds of each SUMO run of the close line, counted against the user\'s allowance for this '
                   'piece ("Yes, build it", December 2, 2026). Not charged to the study\'s ledger. Staged rows only.'),
    merge=dict(path=MERGE_EVIDENCE / 'runs.json', seconds=600.,
               note='Clock seconds of each SUMO run of the merge into the close line, and of the three line checks '
                    'left over from the first allowance, counted against the 600 s the user allowed ("Yes, start '
                    'it", December 3, 2026). Not charged to the study\'s ledger. Staged rows only.'))
CLOSE = 'rule:hivemind-v05-close02'
LENGTH_M = 4.8
SAFETY = ('collisions', 'emergencies', 'controlled_emergencies', 'stops', 'cut_ins')
AT_S, BRAKE_S = 20., 3.       # when each check's event starts (the driver ids' own times), and the braking's length
SILENT_CAR = 'agent_3'        # the fourth car of the line: the one whose radio stops

# name -> the staged row, the driver id, and which lines apply (`lines`)
CHECKS = {
    'brake': dict(row=0, driver=CLOSE + '-brake', kind='brake',
                  what='the line by itself; its first car brakes as hard as it can for 3 s from 20 s'),
    'brake-late': dict(row=0, driver=CLOSE + '-brake-late', kind='brake',
                       what='the same with every status message one decision later than usual'),
    'brake-loss10': dict(row=0, driver=CLOSE + '-brakefirst-loss10', kind='brake',
                         what='the same with 10% of status messages lost, as on the cruise case\'s own rows'),
    'silent': dict(row=0, driver=CLOSE + '-silent', kind='silent',
                   what='the fourth car\'s radio stops at 20 s; the car behind it opens the gap'),
    'silent-hard': dict(row=0, driver=CLOSE + '-silent-hard', kind='contrast',
                        what='the same under the earlier rule, which brakes at once (for comparison; no lines)'),
    'silent-all': dict(row=0, driver=CLOSE + '-silent-all', kind='silent-all',
                       what='every radio stops at 20 s'),
    'beside': dict(row=1, driver=CLOSE, kind='steady',
                   what='the line with four of our cars in the lane on each side at the ordinary gap, 25 s with no '
                        'event. The picture\'s episode'),
}
# What the cars must do. Written before any run.
LIMITS = dict(
    steady=(10., 19.9),           # seconds in which the line is judged as a steady line
    gap_m=(7., 9.),               # every gap in the line, steady: 1.5 to 1.9 car lengths
    speed_m_s=26.,                # the line's slowest car, steady: 58 mph or more
    # If the car ahead braked as hard as it can from any moment and the car behind 0.1 s later, they would stop
    # 2.5 m apart plus this margin. The rule aims at 0; the line arithmetic itself dips to -0.02 m in the braking
    # (it acts one decision late), so the line asked of SUMO is 2 m apart or more: a margin of -0.5 m.
    margin_m=-.5,
    recover_s=15.,                # after the braking ends the line is steady again within this long
    beside_gap_s=1.5,             # the cars beside the line keep this much or more
    ease_m_s2=2.,                 # with a radio stopped, no car brakes harder than this (the rule asks 1.5)
    open_s=6.,                    # the gap behind the silent car is the sensors-only gap within this long
    block_gap_m=(6.5, 9.),        # the gaps that still have their radio, while the block behind slows and returns
    lowest_m_s=22.,               # with one radio stopped, no car drops under this (49 mph)
)


# --------------------------------------------------------------------------- the SUMO time

def runs(ledger='line'):
    """Every run counted against an allowance so far: [dict(name, attempt, driver, row, clock_seconds, ...)], oldest
    first."""
    path = LEDGERS[ledger]['path']
    return json.loads(path.read_text(encoding='utf-8'))['runs'] if path.is_file() else []


def used(found=None, ledger='line'):
    return round(sum(r['clock_seconds'] for r in (runs(ledger) if found is None else found)), 1)


def may_run(ledger='line'):
    """Whether one more run may start on this allowance."""
    return may_start(runs(ledger), LEDGERS[ledger]['seconds'])


def may_start(found=None, allowance=ALLOWANCE_S, reserve=RESERVE_S):
    """Whether one more run may start: only while `reserve` seconds of the allowance are left."""
    return used(found) + reserve <= allowance + 1e-9


def _keep_run(entry, ledger='line'):
    book = LEDGERS[ledger]
    book['path'].parent.mkdir(parents=True, exist_ok=True)
    found = runs(ledger) + [entry]
    book['path'].write_text(json.dumps(dict(
        schema=SCHEMA, allowance_s=book['seconds'], used_s=used(found), note=book['note'], runs=found),
        indent=1) + '\n', encoding='utf-8', newline='\n')


# --------------------------------------------------------------------------- measuring a recording

def line_cars(row):
    """The line's cars of a staged row, first car first, and the cars of each group beside it."""
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_pool                     # noqa: F401  (registers the row set)
    from experiments import v15_pool as P
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import hivemind_stage
    stage = P._row_set(contract.build_config(B.ROUND_INDEX), ROW_SET)[row]['stage']
    names = hivemind_stage.ids(stage)
    close = hivemind_stage.members(stage)
    return close, {group: cars for group, cars in names.items() if cars != close}


def _frames(recording):
    data = json.loads((Path(recording) / 'recording.json').read_text(encoding='utf-8'))
    return [(round(f['time'], 1), {v['id']: v for v in f['vehicles']}) for f in data['frames']]


def _gap(ahead, behind):
    """The gap between two cars in metres: between their front ends, less the length of the car ahead."""
    return math.hypot(ahead['x'] - behind['x'], ahead['y'] - behind['y']) - ahead.get('length', LENGTH_M)


def _floor(speed, leader_speed, settings):
    """The smallest gap the safety arithmetic allows at these speeds (traffic/hivemind_gaps.min_gap_m)."""
    from traffic import hivemind_gaps as G
    return G.min_gap_m(speed, leader_speed, settings)


def measure(recording, cars, settings, beside=None, silent=None, limits=LIMITS):
    """What the line did, from the recording: per pair of neighbours (car ahead, car behind), per car, and over
    the steady seconds. `silent` is the car whose radio stopped, for the gap behind it."""
    frames = _frames(recording)
    pairs = list(zip(cars, cars[1:]))
    steady = [(t, v) for t, v in frames if limits['steady'][0] - 1e-6 <= t <= limits['steady'][1] + 1e-6]
    if not steady or any(car not in v for _, v in steady for car in cars):
        raise ValueError('The line is not on the road through the steady seconds')
    steady_gaps = [_gap(v[a], v[b]) for _, v in steady for a, b in pairs]
    steady_speeds = [v[car]['speed'] for _, v in steady for car in cars]
    smallest, margin, series = None, None, []
    hardest, lowest = {car: 0. for car in cars}, {car: math.inf for car in cars}
    lanes, changing = {car: set() for car in cars}, set()
    for t, v in frames:
        if any(car not in v for car in cars):
            continue
        gaps = [_gap(v[a], v[b]) for a, b in pairs]
        series.append((t, gaps, [v[car]['speed'] for car in cars]))
        for car in cars:
            hardest[car] = min(hardest[car], v[car]['acceleration'])
            lowest[car] = min(lowest[car], v[car]['speed'])
            lanes[car].add(json.dumps(v[car].get('lane_identity'), sort_keys=True))
            if v[car].get('maneuver_in_progress'):
                changing.add(car)
        for (a, b), gap in zip(pairs, gaps):
            if smallest is None or gap < smallest['gap_m']:
                smallest = dict(gap_m=round(gap, 2), t=t, pair=[a, b], speed_m_s=round(v[b]['speed'], 2))
            room = gap - _floor(v[b]['speed'], v[a]['speed'], settings)
            if margin is None or room < margin['margin_m']:
                margin = dict(margin_m=round(room, 2), t=t, pair=[a, b], gap_m=round(gap, 2))
    out = dict(
        frames=len(series), last_t=series[-1][0],
        steady=dict(seconds=list(limits['steady']), gap_m=[round(min(steady_gaps), 2), round(max(steady_gaps), 2)],
                    mean_gap_m=round(sum(steady_gaps) / len(steady_gaps), 2),
                    car_lengths=round(sum(steady_gaps) / len(steady_gaps) / LENGTH_M, 2),
                    speed_m_s=[round(min(steady_speeds), 2), round(max(steady_speeds), 2)],
                    line_m=round(sum(_gap(steady[-1][1][a], steady[-1][1][b]) for a, b in pairs)
                                 + LENGTH_M * len(cars), 1)),
        smallest=smallest, margin=margin,
        hardest_m_s2=[round(hardest[car], 2) for car in cars],
        lowest_m_s=[round(lowest[car], 2) for car in cars],
        stayed_in_lane=not changing and all(len(seen) == 1 for seen in lanes.values()),
        series=series)
    if beside:
        out['beside'] = {}
        for group, others in beside.items():
            times = []
            for _, v in steady:
                for a, b in zip(others, others[1:]):
                    if a in v and b in v:
                        times.append(_gap(v[a], v[b]) / max(1., v[b]['speed']))
            gaps_m = [_gap(v[a], v[b]) for _, v in steady for a, b in zip(others, others[1:]) if a in v and b in v]
            out['beside'][group] = dict(gap_s=[round(min(times), 2), round(max(times), 2)],
                                        gap_m=[round(min(gaps_m), 1), round(max(gaps_m), 1)],
                                        changed_lane=any(v[car].get('maneuver_in_progress') for _, v in frames
                                                         for car in others if car in v))
    if silent:
        index = cars.index(silent)
        from traffic import hivemind_gaps as G
        s = dict(G.SETTINGS, **settings)
        opened = None
        for t, gaps, speeds in series:
            need = s['standstill_m'] + s['silent_delay_s'] * speeds[index + 1]
            if t >= AT_S and opened is None and gaps[index] >= need - 1e-6:
                opened = round(t - AT_S, 1)
        after = [(t, gaps, speeds) for t, gaps, speeds in series if t >= AT_S]
        others = [g for _, gaps, _ in after for i, g in enumerate(gaps) if i != index]
        out['silent'] = dict(car=silent, opened_after_s=opened, gap_end_m=round(series[-1][1][index], 1),
                             other_gaps_m=[round(min(others), 2), round(max(others), 2)])
    return out


def after_braking(series, limits=LIMITS):
    """Seconds after the braking ends until the line is steady again for good: every gap inside `gap_m` and every
    car at `speed_m_s` or more, from then to the end of the run. None if it never is."""
    end = AT_S + BRAKE_S
    back = None
    for t, gaps, speeds in series:
        if t < end:
            continue
        fine = limits['gap_m'][0] <= min(gaps) and max(gaps) <= limits['gap_m'][1] and \
            min(speeds) >= limits['speed_m_s']
        back = (t if back is None else back) if fine else None
    return None if back is None else round(back - end, 1)


# --------------------------------------------------------------------------- the lines, and the arithmetic

def _line(text, passed, value):
    return dict(line=text, passed=bool(passed), value=value)


def lines(kind, found, events, limits=LIMITS):
    """A check's lines on what was measured. `kind`: 'steady', 'brake', 'silent', 'silent-all' or 'contrast' (no
    lines)."""
    if kind == 'contrast':
        return []
    low, high = limits['gap_m']
    steady = found['steady']
    out = [_line('no collision, emergency braking or stop', not any(events.get(k, 0) for k in SAFETY),
                 {k: events.get(k, 0) for k in SAFETY}),
           _line('every car of the line stays in its lane', found['stayed_in_lane'], found['stayed_in_lane']),
           _line(f'from {limits["steady"][0]:g} to {limits["steady"][1]:g} s the eight cars are {low:g} to {high:g} m '
                 'apart (1.5 to 1.9 car lengths)', low <= steady['gap_m'][0] and steady['gap_m'][1] <= high,
                 steady['gap_m']),
           _line(f'and none is slower than {limits["speed_m_s"]:g} m/s (58 mph)',
                 steady['speed_m_s'][0] >= limits['speed_m_s'], steady['speed_m_s']),
           _line('at every moment, if the car ahead braked as hard as it can and the car behind 0.1 s later, they '
                 f'would stop {2.5 + limits["margin_m"]:g} m apart or more',
                 found['margin']['margin_m'] >= limits['margin_m'],
                 dict(found['margin'], stop_apart_m=round(2.5 + found['margin']['margin_m'], 2)))]
    if kind == 'brake':
        back = after_braking(found['series'], limits)
        out.append(_line(f'within {limits["recover_s"]:g} s of the braking the line is steady again',
                         back is not None and back <= limits['recover_s'], back))
    for group, beside in (found.get('beside') or {}).items():
        out.append(_line(f'the cars in the lane beside it ({group}) keep {limits["beside_gap_s"]:g} s or more and '
                         'stay in their lane',
                         beside['gap_s'][0] >= limits['beside_gap_s'] and not beside['changed_lane'],
                         beside['gap_s']))
    if kind in ('silent', 'silent-all'):
        out.append(_line(f'with a radio stopped, no car brakes harder than {limits["ease_m_s2"]:g} m/s2',
                         min(found['hardest_m_s2']) >= -limits['ease_m_s2'], min(found['hardest_m_s2'])))
    if kind == 'silent':
        quiet = found['silent']
        out += [_line(f'within {limits["open_s"]:g} s the gap behind the silent car is what sensors alone allow',
                      quiet['opened_after_s'] is not None and quiet['opened_after_s'] <= limits['open_s'],
                      quiet['opened_after_s']),
                _line(f'the other gaps stay {limits["block_gap_m"][0]:g} to {limits["block_gap_m"][1]:g} m',
                      limits['block_gap_m'][0] <= quiet['other_gaps_m'][0]
                      and quiet['other_gaps_m'][1] <= limits['block_gap_m'][1], quiet['other_gaps_m']),
                _line(f'no car drops under {limits["lowest_m_s"]:g} m/s (49 mph)',
                      min(found['lowest_m_s']) >= limits['lowest_m_s'], min(found['lowest_m_s']))]
    return out


def gap_settings(driver):
    """The gap table's settings of a close-line driver id."""
    from experiments import hivemind_pool as H
    from traffic import hivemind_gaps as G
    return dict(G.SETTINGS, **H.DRIVERS[driver]['gaps'])


def expected(name, speed=26.82, cars=8):
    """What the gap module's line arithmetic gives for a check: a line of points stepped at 0.1 s
    (traffic/hivemind_gaps.Line). It is not SUMO: it has no comfort limit and its cars answer within one step."""
    from traffic import hivemind_gaps as G
    check = CHECKS[name]
    s = gap_settings(check['driver'])
    own = {k: s[k] for k in ('delay_s', 'stale_ease_m_s2', 'stale_ramp_s', 'k_gap', 'k_speed')}
    late = 1 + int(s.get('status_delay_steps') or 0)
    quiet = s.get('status_silent')
    which = None if not quiet or len(quiet[0]) >= cars else {int(car.split('_')[1]) for car in quiet[0]}
    line = G.Line(cars, speed, s['short_gap_s'], own, delay_steps=late, silent_from=AT_S if quiet else None,
                  silent=which)
    lowest, margin, opened = [speed] * cars, math.inf, None
    line.run(lambda t: 0., AT_S)
    steady = min(line.x[i] - line.x[i + 1] for i in range(cars - 1))
    braking = check['kind'] == 'brake'
    for _ in range(int(round(25. / G.DT))):
        gaps = line.step(-s['brake_m_s2'] if braking and line.t < AT_S + BRAKE_S - 1e-9 else 0.)
        lowest = [min(a, b) for a, b in zip(lowest, line.v)]
        margin = min([margin] + [g - G.min_gap_m(line.v[i + 1], line.v[i], line.s) for i, g in enumerate(gaps)])
        if which and opened is None:
            i = min(which)
            if gaps[i] >= line.s['standstill_m'] + line.s['silent_delay_s'] * line.v[i + 1] - 1e-6:
                opened = round(line.t - AT_S, 1)
    return dict(steady_gap_m=round(steady, 2), smallest_gap_m=round(line.min_gap, 2), margin_m=round(margin, 2),
                hardest_m_s2=[round(a, 2) for a in line.hardest], lowest_m_s=[round(v, 2) for v in lowest],
                opened_after_s=opened, contact=line.contact, messages_late_steps=late,
                note='Arithmetic on a line of points (traffic/hivemind_gaps.Line). Not SUMO.')


# --------------------------------------------------------------------------- running a check

def record_name(name, attempt=1):
    return f'L1-{name}' if attempt == 1 else f'L1-{name}-{attempt}'


def judge(name, summary, out=OUT):
    """A run's measurements, the arithmetic beside them and the check's lines, from its recording."""
    check = CHECKS[name]
    cars, beside = line_cars(check['row'])
    s = gap_settings(check['driver'])
    quiet = s.get('status_silent')
    found = measure(Path(out) / 'isaac-input' / summary['name'], cars, s, beside=beside or None,
                    silent=SILENT_CAR if quiet and len(quiet[0]) == 1 else None)
    result = lines(check['kind'], found, summary['events'])
    kept = {k: v for k, v in found.items() if k != 'series'}
    kept['after_braking_s'] = after_braking(found['series']) if check['kind'] == 'brake' else None
    return dict(schema=SCHEMA, check=name, what=check['what'], row_set=ROW_SET, row=check['row'],
                driver=check['driver'], record=summary['name'], trace_sha=summary['trace_sha'],
                clock_seconds=summary['clock_seconds'], decisions=summary['decisions'],
                simulated_seconds=summary['simulated_seconds'], events=summary['events'],
                passed_recorded_gates=summary['passed_recorded_gates'], gate_failures=summary['failures'],
                kind='A staged demonstration in SUMO. Not a benchmark result; no physics.',
                measured=kept, arithmetic=expected(name), limits=LIMITS, lines=result,
                passed=all(line['passed'] for line in result))


def run(name, out=OUT, attempt=1, ledger='line'):
    """Run one check, measure it and keep the evidence. Refuses once the allowance could be passed."""
    from experiments import hivemind_check as K
    check, out = CHECKS[name], Path(out)
    if not may_run(ledger):
        raise SystemExit(f'{used(ledger=ledger)} of {LEDGERS[ledger]["seconds"]:g} s used: under {RESERVE_S:g} s left, '
                         'so no run starts')
    if K.lock_path().exists():
        raise SystemExit('A charged run holds the study lock: no check starts while it runs')
    record = record_name(name, attempt)
    if (out / f'{record}.json').exists() or (out / 'isaac-input' / record).exists():
        raise SystemExit(f'{record} exists: a run again needs a new --attempt')
    started = time.perf_counter()
    done = subprocess.run([sys.executable, str(ROOT / 'experiments/hivemind_video.py'), '--row-set', ROW_SET, '--row',
                           str(check['row']), '--driver', check['driver'], '--name', record, '--out', str(out)],
                          cwd=ROOT, capture_output=True, text=True)
    clock = round(time.perf_counter() - started, 1)
    entry = dict(name=name, attempt=attempt, record=record, driver=check['driver'], row=check['row'],
                 clock_seconds=clock, finished=time.strftime('%Y-%m-%dT%H:%M:%S'), completed=done.returncode == 0)
    if done.returncode != 0:
        _keep_run(entry, ledger)
        raise SystemExit(f'{record} failed after {clock} s:\n{done.stderr[-3000:]}')
    summary = json.loads((out / f'{record}.json').read_text(encoding='utf-8'))
    summary['name'] = record
    entry.update(trace_sha=summary['trace_sha'], decisions=summary['decisions'])
    _keep_run(entry, ledger)
    result = judge(name, dict(summary, clock_seconds=clock), out)
    result['counted_against'] = ledger
    (EVIDENCE / f'{record}.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                             newline='\n')
    return result


# An earlier close-following episode, run once more with today's code: it must give the trace it gave then. The gap
# table and the environment class gained settings for the close line, all off for every earlier id; this is the
# check that they are. The episode is the braking test of the first close-following film (driver v04, 0.6 s).
EARLIER = dict(row_set='v15-development', row=61, driver='rule:hivemind-v04-gap06-brake', step='p2-05')


def regress(out=OUT):
    """Run `EARLIER` once more and compare its trace with the saved one. Counted in the allowance."""
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_check as K
    out = Path(out)
    if not may_start():
        raise SystemExit(f'{used()} of {ALLOWANCE_S:g} s used: under {RESERVE_S:g} s left, so no run starts')
    if K.lock_path().exists():
        raise SystemExit('A charged run holds the study lock: no check starts while it runs')
    saved = B._records(B.out_dir(EARLIER['step']))[(EARLIER['driver'], EARLIER['row_set'], EARLIER['row'])]
    started = time.perf_counter()
    done = subprocess.run([sys.executable, str(ROOT / 'experiments/hivemind_video.py'), '--row-set',
                           EARLIER['row_set'], '--row', str(EARLIER['row']), '--driver', EARLIER['driver'], '--name',
                           'earlier-id', '--out', str(out), '--expect', saved['trace_sha']],
                          cwd=ROOT, capture_output=True, text=True)
    clock = round(time.perf_counter() - started, 1)
    path = out / 'earlier-id.json'
    found = json.loads(path.read_text(encoding='utf-8')) if path.is_file() else {}
    same = found.get('same_trace_as_benchmark')
    _keep_run(dict(name='earlier-id', attempt=1, record='earlier-id', driver=EARLIER['driver'], row=EARLIER['row'],
                   row_set=EARLIER['row_set'], clock_seconds=clock, finished=time.strftime('%Y-%m-%dT%H:%M:%S'),
                   completed=bool(found), trace_sha=found.get('trace_sha'), expected_trace_sha=saved['trace_sha'],
                   same_trace=same))
    result = dict(schema=SCHEMA, check='earlier-id', **EARLIER, clock_seconds=clock, trace_sha=found.get('trace_sha'),
                  expected_trace_sha=saved['trace_sha'], same_trace=same,
                  what="An earlier close-following episode with today's code: its trace must be the saved one.")
    (EVIDENCE / 'earlier-id.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                              newline='\n')
    if same is not True:
        raise SystemExit(f"The earlier id's trace changed or the run failed after {clock} s:\n{done.stderr[-2000:]}")
    return result


def show(result):
    m, a = result['measured'], result['arithmetic']
    print(f'{result["record"]} ({result["driver"]}, row {result["row"]}): {result["clock_seconds"]} s of SUMO, '
          f'{result["decisions"]} decisions; events {result["events"]}')
    print(f'   steady: gaps {m["steady"]["gap_m"]} m (mean {m["steady"]["mean_gap_m"]}, {m["steady"]["car_lengths"]} '
          f'car lengths), speeds {m["steady"]["speed_m_s"]} m/s, line {m["steady"]["line_m"]} m; arithmetic '
          f'{a["steady_gap_m"]} m')
    print(f'   smallest gap {m["smallest"]}; arithmetic {a["smallest_gap_m"]} m')
    print(f'   margin {m["margin"]}; arithmetic {a["margin_m"]} m')
    print(f'   hardest braking by car {m["hardest_m_s2"]}; arithmetic {a["hardest_m_s2"]}')
    print(f'   lowest speed by car {m["lowest_m_s"]}; arithmetic {a["lowest_m_s"]}')
    if m.get('silent'):
        print(f'   behind the silent car: {m["silent"]}; arithmetic opens after {a["opened_after_s"]} s')
    if m.get('beside'):
        print(f'   beside: {m["beside"]}')
    if m.get('after_braking_s') is not None or result['lines']:
        print(f'   steady again {m.get("after_braking_s")} s after the braking')
    for line in result['lines']:
        print(f'   {"ok " if line["passed"] else "NO "} {line["line"]}: {line["value"]}')
    print('   ' + ('no lines: a comparison only' if not result['lines'] else
                   'all lines hold' if result['passed'] else 'A LINE FAILS'))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('expect', 'run', 'measure', 'used', 'regress'))
    parser.add_argument('checks', nargs='*')
    parser.add_argument('--attempt', type=int, default=1)
    parser.add_argument('--out', default=str(OUT))
    parser.add_argument('--ledger', choices=tuple(LEDGERS), default='line', help='whose SUMO seconds a run counts against')
    args = parser.parse_args(argv)
    if args.command == 'used':
        for ledger, book in LEDGERS.items():
            print(f'{ledger}: {used(ledger=ledger)} of {book["seconds"]:g} s used in {len(runs(ledger))} runs')
        return
    if args.command == 'regress':
        result = regress(args.out)
        print(f'{result["driver"]} on {result["row_set"]} row {result["row"]}: the same trace as step {result["step"]} '
              f'({result["trace_sha"][:12]}), {result["clock_seconds"]} s; {used()} of {ALLOWANCE_S:g} s used')
        return
    for name in args.checks or list(CHECKS):
        if name not in CHECKS:
            raise SystemExit(f'Unknown check {name!r}: one of {list(CHECKS)}')
        if args.command == 'expect':
            print(name, json.dumps(expected(name)))
        elif args.command == 'run':
            show(run(name, args.out, args.attempt, args.ledger))
            print(f'   {used(ledger=args.ledger)} of {LEDGERS[args.ledger]["seconds"]:g} s used ({args.ledger})')
        else:
            record = record_name(name, args.attempt)
            summary = json.loads((Path(args.out) / f'{record}.json').read_text(encoding='utf-8'))
            show(judge(name, dict(summary, name=record), args.out))


if __name__ == '__main__':
    main()
