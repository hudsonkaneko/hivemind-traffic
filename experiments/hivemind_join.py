"""Hive-mind showcase, piece 3: a car of ours merging into the close line, checked in SUMO from its own recording.

The user, December 3, 2026: "Yes, start it", in answer to "Start the merge into this line at the I-110 lane end,
with up to 600 s of SUMO?" (documentation/hivemind-showcase-driving-v01.md, piece 3).

The scene is the staged row M1-line-merge (traffic/hivemind_scenarios.MERGE_STAGES): seven of our cars 0.2 s apart in
the I-110 through lane beside the auxiliary lane, at 17.5 m/s, and one of ours on the on-ramp at 13 m/s. The driver
is `rule:hivemind-v05-join02`: the close line's driver with the gap table's merge on (traffic/hivemind_merge.py).
The ramp car asks for a place by radio, the car that will be behind it opens a hole one car long, the ramp car lines
up beside it at the line's speed and moves over. **A staged run is a demonstration, not a benchmark result.**

A run is judged by lines written here before the first run (`LIMITS`, `lines`): what a viewer would see, in metres,
seconds and m/s, measured from the run's recording (experiments/hivemind_video.py): the speed it moves over at, the
hole it moves into, the gaps once it is in, the line of eight settling, the hardest braking, the road left. The
episode's own report says when the place was agreed and whether the change started on the place's test.

The SUMO time is counted on the `merge` ledger (documentation/evidence/hivemind-line-merge/runs.json; 600 s, which
also paid for the close line's three leftover checks), as experiments/hivemind_line.py counts it. No run starts once
under 45 s would be left. Stop rule: after `ROUNDS` judged runs of a check without a clean merge, no run of it starts.

The second check, `la-merge` (the user, December 4, 2026: "Stage on LA model"), is the same merge on the LA model:
the staged row M2-la-line-merge on the I-10 eastbound collector's added lane (traffic/hivemind_la_site.py), with the
driver `rule:hivemind-v05-join02-early`. Its lines are the first check's with three values changed for that road
(`LA_LIMITS`), fixed before its first run; its records, M2-*, have their own stop rule; the allowance is the same.

    python -m experiments.hivemind_join run                          # run the merge, measure it, keep the evidence
    python -m experiments.hivemind_join run --check la-merge         # the same on the LA model
    python -m experiments.hivemind_join measure M1-merge             # measure a kept run again from its recording
    python -m experiments.hivemind_join measure M2-la-merge --check la-merge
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

from experiments import hivemind_line as LINE  # noqa: E402

SCHEMA = 'hivemind_line_merge_v01'
ROW_SET = LINE.ROW_SET
OUT = ROOT / 'outputs/hivemind-mappo/line-merge-01'
EVIDENCE = LINE.MERGE_EVIDENCE
LEDGER = 'merge'
JOIN = 'rule:hivemind-v05-join02'
JOIN_EARLY = JOIN + '-early'
ROUNDS = 2                    # judged runs without a clean merge, and the piece stops
SAFETY = ('collisions', 'emergencies', 'controlled_emergencies', 'stops')
MAIN_ROUTE = ('sb1', 'sb2', 'sb3', 'sb4', 'sb5')
LANE_END_EDGE = 'sb3'         # the I-110's auxiliary lane ends with this edge, at n4

# What the cars must do. Written before any run.
LIMITS = dict(
    entry_speed_m_s=16.,          # the ramp car moves over at this speed or more (36 mph; the line runs at 17.5)
    entry_match_m_s=1.5,          # ...and within this of the car ahead of its place
    hole_m=25.,                   # the hole it moves into, from the car ahead's back to the car behind's front
    joined_gap_m=9.,              # once it is in, its gaps ahead and behind are this or less (under two car lengths)
    settle_s=10.,                 # within this long after it is in, the line of eight is steady to the end of the run
    settled_gap_m=(5., 8.),       # steady: every gap in the line (1 to 1.7 car lengths)
    settled_speed_m_s=17.,        # steady: every car at this speed or more
    brake_m_s2=2.,                # no car of ours brakes harder than this
    before_end_m=100.,            # the change ends this far or further before the auxiliary lane ends
    margin_m=-.5,                 # braking room in the line, as the close line's checks have it (2 m apart at rest)
)
# The LA model's road, written before its first run (December 4, 2026). Every car starts at 19.5 m/s and the row's
# ceiling is 20.0, so the speeds are 2 to 1.5 m/s higher than the I-110's; the added lane is 145 m long in SUMO
# (full width for its first 62 m, then narrowing into the through lane), not 368 m. Every other value stays.
LA_LIMITS = dict(
    LIMITS,
    entry_speed_m_s=18.,          # the ramp car moves over at this speed or more (40 mph; the line runs at 19.5 to 20)
    settled_speed_m_s=19.,        # steady: every car at this speed or more
    before_end_m=60.,             # the change ends in the added lane's first 85 m of 145
)
CHECKS = {
    'merge': dict(row=2, driver=JOIN, prefix='M1', lane_end_edge=LANE_END_EDGE, through_lanes=4, limits=LIMITS,
                  what='one of our cars comes off the I-110 on-ramp at 13 m/s and merges into a line of seven of '
                       'ours, 0.2 s apart at 17.5 m/s, before its lane ends'),
    'la-merge': dict(row=3, driver=JOIN_EARLY, prefix='M2', lane_end_edge='sb2', through_lanes=1, limits=LA_LIMITS,
                     what='on the LA model, one of our cars comes off the connector from CA-110 and Adams Boulevard '
                          'at 19.5 m/s and merges into a line of seven of ours, 0.2 s apart at 19.5 m/s, before its '
                          'added lane on the I-10 eastbound collector ends'),
}


# --------------------------------------------------------------------------- the scene

def scene(row=2):
    """(the ramp car, the line's cars first car first) of a staged row."""
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_pool                     # noqa: F401  (registers the row set)
    from experiments import v15_pool as P
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import hivemind_stage
    stage = P._row_set(contract.build_config(B.ROUND_INDEX), ROW_SET)[row]['stage']
    names = hivemind_stage.ids(stage)
    ramp = [names[g['name']] for g in hivemind_stage.check(stage)['groups'] if g['ramp']]
    line = [names[g['name']] for g in hivemind_stage.check(stage)['groups'] if g['close'] and not g['ramp']]
    if len(ramp) != 1 or len(ramp[0]) != 1 or len(line) != 1:
        raise ValueError('The merge scene is one ramp car and one close line')
    return ramp[0][0], list(line[0])


def gap_settings(driver=JOIN):
    from experiments import hivemind_pool as H
    from traffic import hivemind_gaps as G
    return dict(G.SETTINGS, **H.DRIVERS[driver]['gaps'])


# --------------------------------------------------------------------------- measuring a recording

def along(car, head):
    """How far `car`'s front end is ahead of `head`'s, along `head`'s direction of travel (0 = north, clockwise)."""
    h = math.radians(head['heading'])
    return (car['x'] - head['x']) * math.sin(h) + (car['y'] - head['y']) * math.cos(h)


def in_order(vehicles, cars):
    """`cars` front to back, by their front ends along the direction of the first of them."""
    head = vehicles[cars[0]]
    return sorted(cars, key=lambda car: -along(vehicles[car], head))


def gaps(vehicles, order):
    """Bumper gaps of consecutive cars, front to back (the car ahead's back to the car behind's front)."""
    head = vehicles[order[0]]
    return [along(vehicles[a], head) - along(vehicles[b], head) - vehicles[a].get('length', LINE.LENGTH_M)
            for a, b in zip(order, order[1:])]


def call_of(report, car, before_t):
    """The car's own call that was confirmed last before `before_t` (or at all if None): ask, confirm and
    acknowledgement times, and the agreed car behind and car ahead. None if it had none."""
    events = (report.get('hivemind') or {}).get('events') or []
    confirms = [e for e in events if e['car'] == car and e['event'] == 'confirm'
                and (before_t is None or e['t'] <= before_t + 1e-6)]
    if not confirms:
        return None
    confirm = confirms[-1]
    ask = next((e for e in events if e['car'] == car and e['event'] == 'ask' and e['call'] == confirm['call']), None)
    acked = next((e for e in events if e['car'] == car and e['event'] == 'acked' and e['call'] == confirm['call']),
                 None)
    asks = [e for e in events if e['car'] == car and e['event'] == 'ask']
    return dict(call=confirm['call'], ask_t=None if ask is None else ask['t'], confirm_t=confirm['t'],
                ack_t=None if acked is None else acked['t'], rear=confirm.get('rear'), front=confirm.get('front'),
                calls_asked=len(asks))


def _round(value, digits):
    return None if value is None else round(value, digits)


def to_lane_end(graph, vehicle, edge=LANE_END_EDGE):
    """Metres from a car's front end to the end of the auxiliary lane: where the road's `edge` ends (the I-110's
    sb3, at n4; the LA site's sb2)."""
    lane, position = vehicle['lane_id'], vehicle['lane_position_m']
    if graph.lanes[lane]['edge'] == edge:
        return graph.lanes[lane]['length'] - position
    starts = graph.distances(lane, position, MAIN_ROUTE)
    ends = [start + graph.lanes[other]['length'] for other, start in starts.items()
            if graph.lanes[other]['edge'] == edge]
    return min(ends) if ends else None


def measure(recording, report, ramp, line, settings, graph, limits=LIMITS, lane_end_edge=LANE_END_EDGE):
    """What the merge did, from the recording and the episode's report."""
    from traffic import hivemind_gaps as G
    frames = LINE._frames(recording)
    ours = [ramp] + list(line)
    if any(car not in v for _, v in frames[:1] for car in ours):
        raise ValueError('Not every car of the scene is on the road at the start')
    changing = [t for t, v in frames if ramp in v and v[ramp].get('maneuver_in_progress')]
    start_t = changing[0] if changing else None
    end_t = next((t for t, v in frames if start_t is not None and t > start_t and ramp in v
                  and not v[ramp].get('maneuver_in_progress')), None)
    call = call_of(report, ramp, start_t)
    changes = [c for c in (report.get('hivemind') or {}).get('place_changes') or () if c['car'] == ramp]
    out = dict(frames=len(frames), last_t=frames[-1][0], change_start_t=start_t, change_end_t=end_t, call=call,
               place_changes=changes, cut_ins=None)
    hardest = {car: 0. for car in ours}
    lowest = {car: math.inf for car in ours}
    margin, smallest, series = None, None, []
    for t, v in frames:
        present = [car for car in ours if car in v]
        for car in present:
            hardest[car] = min(hardest[car], v[car]['acceleration'])
            lowest[car] = min(lowest[car], v[car]['speed'])
        members = list(line) + ([ramp] if start_t is not None and t >= start_t - 1e-6 else [])
        if any(car not in v for car in members):
            continue
        order = in_order(v, members)
        found = gaps(v, order)
        series.append((t, order, found, [v[car]['speed'] for car in order]))
        for (a, b), gap in zip(zip(order, order[1:]), found):
            if smallest is None or gap < smallest['gap_m']:
                smallest = dict(gap_m=round(gap, 2), t=t, pair=[a, b])
            room = gap - G.min_gap_m(v[b]['speed'], v[a]['speed'], settings)
            if margin is None or room < margin['margin_m']:
                margin = dict(margin_m=round(room, 2), t=t, pair=[a, b], gap_m=round(gap, 2))
    out.update(hardest_m_s2={car: round(a, 2) for car, a in hardest.items()},
               lowest_m_s={car: round(s, 2) for car, s in lowest.items()}, smallest=smallest, margin=margin,
               ramp_lanes=sorted({v[ramp]['lane_id'] for _, v in frames if ramp in v}))
    if start_t is None:
        return out, series
    at = dict(frames)
    v = at[start_t]
    # the place as the driver held it when the change started (the environment's log), else as the call agreed it;
    # the car ahead of the place is the car of the line ahead of the car behind it, as the driver takes it
    source = changes[0] if changes else (call or {})
    rear, front = source.get('rear'), source.get('front')
    if front is None and rear in line and line.index(rear) > 0:
        front = line[line.index(rear) - 1]
    entry = dict(t=start_t, speed_m_s=round(v[ramp]['speed'], 2), rear=rear, front=front,
                 lane=v[ramp]['lane_id'], to_lane_end_m=_round(to_lane_end(graph, v[ramp], lane_end_edge), 1))
    head = v[line[0]]
    if front in v:
        entry['front_speed_m_s'] = round(v[front]['speed'], 2)
        entry['gap_ahead_m'] = round(along(v[front], head) - along(v[ramp], head) - v[front]['length'], 2)
    if rear in v:
        entry['rear_speed_m_s'] = round(v[rear]['speed'], 2)
        entry['gap_behind_m'] = round(along(v[ramp], head) - along(v[rear], head) - v[ramp]['length'], 2)
        if front in v:
            entry['hole_m'] = round(along(v[front], head) - along(v[rear], head) - v[front]['length'], 2)
    out['entry'] = entry
    if end_t is not None:
        v = at[end_t]
        order = in_order(v, list(line) + [ramp])
        i = order.index(ramp)
        found = gaps(v, order)
        out['joined'] = dict(t=end_t, order=order, speed_m_s=round(v[ramp]['speed'], 2), lane=v[ramp]['lane_id'],
                             to_lane_end_m=_round(to_lane_end(graph, v[ramp], lane_end_edge), 1),
                             gap_ahead_m=round(found[i - 1], 2) if i > 0 else None,
                             gap_behind_m=round(found[i], 2) if i < len(found) else None,
                             between=[order[i - 1] if i > 0 else None, order[i + 1] if i + 1 < len(order) else None])
        low, high = limits['settled_gap_m']
        steady_from = None
        for t, order, found, speeds in series:
            if t < end_t:
                continue
            fine = len(order) == len(line) + 1 and low <= min(found) and max(found) <= high and \
                min(speeds) >= limits['settled_speed_m_s']
            steady_from = (t if steady_from is None else steady_from) if fine else None
        after = [(t, found, speeds) for t, _, found, speeds in series if t >= end_t]
        out['after'] = dict(
            run_after_s=round(frames[-1][0] - end_t, 1),
            steady_after_s=None if steady_from is None else round(steady_from - end_t, 1),
            gap_m=[round(min(g for _, f, _ in after for g in f), 2), round(max(g for _, f, _ in after for g in f), 2)],
            speed_m_s=[round(min(s for _, _, sp in after for s in sp), 2),
                       round(max(s for _, _, sp in after for s in sp), 2)],
            final_gaps_m=[round(g, 2) for g in after[-1][1]], final_speeds_m_s=[round(s, 2) for s in after[-1][2]])
    return out, series


# --------------------------------------------------------------------------- the lines

def _line(text, passed, value):
    return dict(line=text, passed=bool(passed), value=value)


def lines(found, events, limits=LIMITS):
    """The run's lines on what was measured. Every line fails where its measurement is missing."""
    entry, joined, after, call = found.get('entry') or {}, found.get('joined') or {}, found.get('after') or {}, \
        found.get('call') or {}
    start = found.get('change_start_t')
    started_on_place = any(abs(c['time_s'] - start) <= .15 for c in found.get('place_changes') or ()) \
        if start is not None else False
    hardest = min(found['hardest_m_s2'].values())
    margin = (found.get('margin') or {}).get('margin_m')
    match = None if 'front_speed_m_s' not in entry else round(abs(entry['speed_m_s'] - entry['front_speed_m_s']), 2)
    out = [
        _line('no collision, emergency braking or stop', not any(events.get(k, 0) for k in SAFETY),
              {k: events.get(k, 0) for k in SAFETY + ('cut_ins',)}),
        _line('the ramp car changes lane into the line', start is not None and found.get('change_end_t') is not None,
              dict(start_t=start, end_t=found.get('change_end_t'))),
        _line('its place is agreed by radio first: the car behind it acknowledges before the change starts, and the '
              'change starts on the place\'s own test',
              call.get('ack_t') is not None and start is not None and call['ack_t'] <= start + 1e-6
              and started_on_place,
              dict(ask_t=call.get('ask_t'), confirm_t=call.get('confirm_t'), ack_t=call.get('ack_t'),
                   rear=call.get('rear'), front=call.get('front'), started_on_place_test=started_on_place)),
        _line(f'it moves over at {limits["entry_speed_m_s"]:g} m/s or more, within {limits["entry_match_m_s"]:g} m/s '
              f'of the car ahead of its place',
              entry.get('speed_m_s') is not None and entry['speed_m_s'] >= limits['entry_speed_m_s']
              and match is not None and match <= limits['entry_match_m_s'],
              dict(speed_m_s=entry.get('speed_m_s'), front_speed_m_s=entry.get('front_speed_m_s'), difference=match)),
        _line(f'the hole it moves into is {limits["hole_m"]:g} m or less',
              entry.get('hole_m') is not None and entry['hole_m'] <= limits['hole_m'], entry.get('hole_m')),
        _line(f'once it is in, its gaps ahead and behind are {limits["joined_gap_m"]:g} m or less',
              joined.get('gap_ahead_m') is not None and joined.get('gap_behind_m') is not None
              and max(joined['gap_ahead_m'], joined['gap_behind_m']) <= limits['joined_gap_m'],
              dict(ahead=joined.get('gap_ahead_m'), behind=joined.get('gap_behind_m'))),
        _line(f'within {limits["settle_s"]:g} s the line of eight is steady to the end of the run: every gap '
              f'{limits["settled_gap_m"][0]:g} to {limits["settled_gap_m"][1]:g} m, every car at '
              f'{limits["settled_speed_m_s"]:g} m/s or more (judged only with {limits["settle_s"]:g} s of run left)',
              after.get('steady_after_s') is not None and after['steady_after_s'] <= limits['settle_s']
              and after.get('run_after_s', 0.) >= limits['settle_s'] - 1e-6,
              dict(steady_after_s=after.get('steady_after_s'), run_after_s=after.get('run_after_s'))),
        _line(f'no car of ours brakes harder than {limits["brake_m_s2"]:g} m/s^2', hardest >= -limits['brake_m_s2'],
              hardest),
        _line(f'the change ends {limits["before_end_m"]:g} m or more before the lane ends',
              joined.get('to_lane_end_m') is not None and joined['to_lane_end_m'] >= limits['before_end_m'],
              joined.get('to_lane_end_m')),
        _line('braking room in the line: a car braking as hard as it can and the car behind it 0.1 s later stop '
              f'2 m apart or more (margin {limits["margin_m"]:g} m or more)',
              margin is not None and margin >= limits['margin_m'], found.get('margin')),
    ]
    return out


# --------------------------------------------------------------------------- running it

def record_name(name, attempt=1):
    """A check's record: M1-merge, M1-merge-2, ...; M2-la-merge, M2-la-merge-2, ..."""
    prefix = CHECKS[name]['prefix']
    return f'{prefix}-{name}' if attempt == 1 else f'{prefix}-{name}-{attempt}'


def judged(name='merge'):
    """A check's runs judged so far, oldest first: [(record, passed)]."""
    found = []
    for path in sorted(EVIDENCE.glob(f'{CHECKS[name]["prefix"]}-*.json')):
        data = json.loads(path.read_text(encoding='utf-8'))
        if data.get('schema') == SCHEMA:
            found.append((data['record'], bool(data['passed'])))
    return found


def may_try(name='merge'):
    """Whether another run of a check may start under the stop rule: fewer than `ROUNDS` judged runs, or a clean
    one."""
    done = judged(name)
    return any(passed for _, passed in done) or len(done) < ROUNDS


def judge(name, summary, out=OUT):
    from environments.highway_environment_v05 import ContinuousMotionLaneGraph
    check = CHECKS[name]
    ramp, line = scene(check['row'])
    staged = Path(out) / 'isaac-input' / summary['name']
    report = json.loads((Path(summary['episode']) / 'report.json').read_text(encoding='utf-8'))
    graph = ContinuousMotionLaneGraph(str(staged / 'network.net.xml'), check['through_lanes'])
    found, _ = measure(staged, report, ramp, line, gap_settings(check['driver']), graph, check['limits'],
                       check['lane_end_edge'])
    result = lines(found, summary['events'], check['limits'])
    return dict(schema=SCHEMA, check=name, what=check['what'], row_set=ROW_SET, row=check['row'],
                driver=check['driver'], record=summary['name'], trace_sha=summary['trace_sha'],
                clock_seconds=summary.get('clock_seconds'), decisions=summary['decisions'],
                simulated_seconds=summary['simulated_seconds'], events=summary['events'],
                passed_recorded_gates=summary['passed_recorded_gates'], gate_failures=summary['failures'],
                merge_log=(report.get('hivemind') or {}).get('merge'),
                kind='A staged demonstration in SUMO. Not a benchmark result; no physics.',
                ramp_car=ramp, line=line, measured=found, limits=check['limits'], lines=result,
                passed=all(line['passed'] for line in result))


def run(name='merge', out=OUT, attempt=1):
    """Run a check once, measure it and keep the evidence. Refuses past the allowance or the stop rule."""
    from experiments import hivemind_check as K
    check, out = CHECKS[name], Path(out)
    if not LINE.may_run(LEDGER):
        raise SystemExit(f'{LINE.used(ledger=LEDGER)} of {LINE.LEDGERS[LEDGER]["seconds"]:g} s used: under '
                         f'{LINE.RESERVE_S:g} s left, so no run starts')
    if not may_try(name):
        raise SystemExit(f'{ROUNDS} runs without a clean merge: the stop rule holds, so no run starts')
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
        LINE._keep_run(entry, LEDGER)
        raise SystemExit(f'{record} failed after {clock} s:\n{done.stderr[-3000:]}')
    summary = json.loads((out / f'{record}.json').read_text(encoding='utf-8'))
    summary['name'] = record
    entry.update(trace_sha=summary['trace_sha'], decisions=summary['decisions'])
    LINE._keep_run(entry, LEDGER)
    result = judge(name, dict(summary, clock_seconds=clock), out)
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    (EVIDENCE / f'{record}.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                             newline='\n')
    return result


def show(result):
    print(f'{result["record"]}: {"PASSED" if result["passed"] else "FAILED"} ({result.get("clock_seconds")} s clock, '
          f'{result["simulated_seconds"]} s simulated)')
    for line in result['lines']:
        print(f'  [{"ok" if line["passed"] else "NO"}] {line["line"]}: {json.dumps(line["value"])}')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('action', choices=('run', 'measure'))
    parser.add_argument('record', nargs='?', default=None, help='measure: the record to measure again')
    parser.add_argument('--attempt', type=int, default=1)
    parser.add_argument('--check', choices=tuple(CHECKS), default='merge')
    args = parser.parse_args(argv)
    if args.action == 'run':
        show(run(args.check, attempt=args.attempt))
    else:
        summary = json.loads((OUT / f'{args.record}.json').read_text(encoding='utf-8'))
        summary['name'] = args.record
        show(judge(args.check, summary))
    print(f'   {LINE.used(ledger=LEDGER)} of {LINE.LEDGERS[LEDGER]["seconds"]:g} s used ({LEDGER})')


if __name__ == '__main__':
    main()
