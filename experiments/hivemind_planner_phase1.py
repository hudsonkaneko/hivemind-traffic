"""Cooperative planner, phase 1: what a finished watch run's records say (documentation/hivemind-planner-build-v01.md).

Offline. Nothing is simulated: a finished run of `rule:hivemind-v07-watch` is read (the folder that holds its
`results.jsonl`: a code check of experiments/hivemind_check.py or a step of experiments/hivemind_benchmark.py, both
`episodes/<first 16 of the key>/first/[episode-*/]`), and five things are written to one JSON file and printed short.

1. **Same driving as v05.** Each watch row's `trace_sha` against rule:hivemind-v05's for the same row set and row:
   v05's record in the same folder where there is one, else the saved traces of a committed evidence file
   (`--traces`, step d2-02's `rows.summary.json`, read with its hashes checked). Exit code 1 if any row differs,
   2 if none differs but a row could not be compared; the file is written first either way.
2. **Planner health.** Per episode and in total: the record's size and lines by kind, `error` lines (the first few),
   cars left out of a prediction, the head's lane limits and SUMO types, tasks and plan ticks, and the overhead as far
   as it can be read: the row's clock seconds against v05's row in the same folder. The record itself holds no time.
3. **Predictions against what happened.** For every `predict` line and every car in it, the metres the car then
   drove 1, 3, 5 and 10 s later against the band: the error of `mid` and the share inside `lo..hi`. The driven metres
   are exact where the car is still on a lane of its predicted path (its place along that path, from the `frame`
   lines); a car that left its path (a lane change) is measured as the phase 0 check measures
   (`experiments.hivemind_predict_check.metres_between`, lane by lane through the network). Split by road, by where
   the car is (phase 0's rule: a lane it yields from or a lane that ends, or a through lane) and by ours or human.
4. **The plan against what v05 did.** One row per merge task: a run of plan lines of one car and one kind with no
   plan tick missing between them. What v05 did comes from the `frame` lines (when the car's front passed its stop
   line and the merge point, when its lane became the target lane, how long it was slow, which cars it went between)
   and from v05's own record of every decision beside the planner's (`expert.jsonl`: the decision it committed at,
   the decision that started a lane change and the one it was over at). The planner's side: the share of plan ticks
   with a passing plan, the first one, the planned crossing (plan `t` + `chosen.cross_s`; a lane end: the start of
   the change) less v05's actual time at every passing tick, at the last tick before v05 committed and at the tick
   it committed, whether the chosen gap is the gap v05 took, the refusals summed, and at a yield line
   `chosen.line_s` against `v05.arrive_s`.
5. **Row outcome:** case, seed, share of our cars, and the recorded gates, so 4 can be read beside it.

Times are the record's: a `frame`, a plan and a line of `expert.jsonl` at `t` are the state before the decision made
at `t`. The movement a code check prints (experiments/hivemind_check.py `movement`) names the same decision by the
action record's time less 0.1 s; its `merge_completed_t` is the decision whose step completed the merge, so the
first frame that shows it is 0.1 s later.

Usage (with .venv-traffic's Python, from this worktree):
    python -m experiments.hivemind_planner_phase1 outputs/hivemind-planner/code-check-02 [--out FILE] [--traces FILE]
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_check as K            # noqa: E402  (movement)
from experiments import hivemind_predict_check as C    # noqa: E402  (phase 0's truth, percentiles, road, row sets)
from experiments import v15_runner as R                # noqa: E402  (read_results)
from traffic import hivemind_predict as P              # noqa: E402  (the lane table of a network file)

SCHEMA = 'hivemind_planner_phase1_v01'
WATCH, PARENT = 'rule:hivemind-v07-watch', 'rule:hivemind-v05'     # experiments/hivemind_planner_watch.py:66
LOG, V05_LOG = 'planner.jsonl', 'expert.jsonl'                     # experiments/hivemind_planner_watch.py:67
MAX_ERRORS = 20                 # an episode writes at most this many error lines: hivemind_planner_watch.py:72
DECISION_S = .1                 # one decision: traffic/v15_rule_expert.py:138; frame lines are one decision apart
HORIZONS = C.HORIZONS           # 1, 3, 5 and 10 s (the build spec)
EVIDENCE = ROOT / 'documentation/evidence/hivemind-planner'
TRACES = ROOT / 'documentation/evidence/hivemind-benchmark/d2-02/rows.summary.json'
# The record writes metres to 0.01 (hivemind_planner_watch.py:231, 256-258). A car's driven metres along its
# path are a path start and a lane position, and the band value is a third rounded number: 3 x 0.005 m.
TOLERANCE_M = .015
SLOW_M_S = 5.                   # "below 5 m/s", as experiments/hivemind_check.py:78 counts it
FIRST = 5                       # how many error lines and left-out cars are listed
PLACES = ('through', 'ramp_or_ending', 'unknown')
EPS = 1e-6
_NETS = {}


def tick(t):
    """A time as a whole number of decisions."""
    return int(round(float(t) / DECISION_S))


def secs(k):
    return None if k is None else round(k * DECISION_S, 3)


def spread(values):
    """Count, median (nearest rank), smallest and largest of signed values."""
    values = [v for v in values if v is not None]
    if not values:
        return dict(n=0, median=None, min=None, max=None)
    return dict(n=len(values), median=round(C.rank(values, .5), 3), min=round(min(values), 3),
                max=round(max(values), 3))


def rounded(value, digits=4):
    """Every float of a report rounded, so the same records give the same file."""
    if isinstance(value, float):
        return round(value, digits) if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(key): rounded(item, digits) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [rounded(item, digits) for item in value]
    return value


# --------------------------------------------------------------------------- the run and its rows

def find_run(folder):
    """The folder that holds `results.jsonl`: the one given, or the only folder directly inside it that does."""
    folder = Path(folder)
    if (folder / 'results.jsonl').is_file():
        return folder
    found = sorted(path.parent for path in folder.glob('*/results.jsonl'))
    if len(found) != 1:
        raise SystemExit(f'{folder}: no results.jsonl in it, and {len(found)} folders inside it have one')
    return found[0]


def read_rows(run):
    """({(driver, row set, row): its first record}, how many later attempts were left out) of results.jsonl."""
    found, later = {}, 0
    for text in (Path(run) / 'results.jsonl').read_text(encoding='utf-8').splitlines():
        if text.strip():
            record = json.loads(text)
            fields = record['fields']
            if record.get('attempt', 'first') != 'first':
                later += 1
                continue
            found.setdefault((fields['driver'], fields['row_set'], fields['row']), record)
    return found, later


def refuse(run, records, watch):
    """Stop before any episode is read if the run holds rows the build may not read (the build spec's rules)."""
    if Path(run).name.startswith('p4-'):
        raise SystemExit(f'{run}: a p4 step is held-out; nothing was read')
    for driver, row_set, _ in records:
        if row_set in C.REFUSED or 'held-out' in row_set:
            raise SystemExit(f'{run}: row set {row_set!r} is not to be read; nothing was read')
        if driver == watch and row_set not in C.ROW_SETS:
            raise SystemExit(f'{run}: watch rows of {row_set!r}, which is not one of {C.ROW_SETS}; nothing was read')


def read_check(run):
    """{(driver, row set, row): the code check's entry} of a check.json, empty for a benchmark step."""
    path = Path(run) / 'check.json'
    if not path.is_file():
        return {}
    data = json.loads(path.read_text(encoding='utf-8'))
    return {(c['driver'], data.get('row_set'), c['row']): c for c in data.get('checks', [])}


def episode_of(run, record):
    """(the row's folder, the folder that holds its planner record or None, the folder its other files are in)."""
    first = Path(run) / 'episodes' / record['key'][:16] / 'first'
    logs = sorted(first.glob(f'episode-*/{LOG}')) + sorted(first.glob(LOG))
    if len(logs) > 1:
        raise ValueError(f'{first}: {len(logs)} files named {LOG}')
    if logs:
        return first, logs[0].parent, logs[0].parent
    inner = sorted(path for path in first.glob('episode-*') if path.is_dir())
    return first, None, inner[0] if len(inner) == 1 else first


def share_of(record, first):
    """(how many of the cars are ours, where that was read): the row's `controlled_count`. results.jsonl's fields
    do not hold it in the runs seen so far; the episode's report.json does."""
    for where, source in (('results.jsonl fields', record.get('fields') or {}), ('results.jsonl', record)):
        if source.get('controlled_count') is not None:
            return int(source['controlled_count']), where
    try:
        count = json.loads((Path(first) / 'report.json').read_text(encoding='utf-8')).get('controlled_count')
    except (OSError, ValueError):
        count = None
    return (None, None) if count is None else (int(count), 'report.json')


def trace_of(key, record, records, saved, parent):
    """One watch row against v05: the same-folder record where there is one, else the saved trace."""
    row_set, row = key
    beside, old = records.get((parent, row_set, row)), (saved or {}).get(f'{parent}|{row_set}|{row}')
    fields = record['fields']
    comparable = old is not None and (old.get('case'), old.get('seed')) == (fields.get('case'), fields.get('seed'))
    same_folder = None if beside is None else beside['trace_sha'] == record['trace_sha']
    same_saved = old['trace_sha'] == record['trace_sha'] if comparable else None
    against = 'the same folder' if beside is not None else 'saved' if comparable else None
    return dict(trace_sha=record['trace_sha'], against=against, same_as_v05_in_the_same_folder=same_folder,
                same_as_v05_saved=same_saved,
                saved_row_is_another_case_or_seed=bool(old is not None and not comparable),
                same=same_folder if beside is not None else same_saved)


# --------------------------------------------------------------------------- one episode's files

def read_record(path):
    """A planner.jsonl by kind: head, {tick: cars} of the frames, the predict, plan and error lines, the counts."""
    out = dict(head=None, frames={}, predict=[], plan=[], errors=[], kinds=Counter(), bad_lines=0, lines=0)
    with open(path, encoding='utf-8') as handle:
        for text in handle:
            if not text.strip():
                continue
            out['lines'] += 1
            try:
                entry = json.loads(text)
            except ValueError:                          # a line cut short
                out['bad_lines'] += 1
                continue
            kind = entry.get('kind')
            out['kinds'][str(kind)] += 1
            if kind == 'head' and out['head'] is None:
                out['head'] = entry
            elif kind == 'frame':
                out['frames'][tick(entry['t'])] = entry['cars']
            elif kind in ('predict', 'plan'):
                out[kind].append(entry)
            elif kind == 'error':
                out['errors'].append(entry)
    return out


def read_v05(path):
    """{car: {tick: what v05's own record says at that decision}} of an expert.jsonl; empty if it is not there."""
    out = {}
    try:
        handle = open(path, encoding='utf-8')
    except OSError:
        return out
    with handle:
        for text in handle:
            if text.strip():
                e = json.loads(text)
                out.setdefault(e['agent'], {})[tick(e['t'])] = dict(
                    junction=e.get('junction'), lane=e.get('lane'), mandatory=e.get('mandatory'),
                    maneuver=bool(e.get('maneuver')))
    return out


def load_net(path):
    """The lane table of a network file (read once per file's bytes), or None if it cannot be read."""
    path = Path(path)
    if not path.is_file():
        return None
    digest = C.sha256(path)
    if digest not in _NETS:
        try:
            _NETS[digest] = P.paths_from_net(path)
        except Exception:                               # no sumolib, or not a network
            _NETS[digest] = None
    return _NETS[digest]


def read_routes(path):
    """{car: its route's edges} of a routes.rou.xml, empty if it cannot be read."""
    try:
        return C.read_routes(path)[0]
    except Exception:
        return {}


def starts_of(path):
    """{lane: metres from the car's front to that lane's start} of a recorded path (a lane's first entry)."""
    out = {}
    for entry in path or ():
        out.setdefault(entry[0], float(entry[1]))
    return out


# --------------------------------------------------------------------------- 2. health

def health(data, size, digest, tasks, record, beside):
    head = data['head'] or {}
    left = [(line['t'], car) for line in data['predict'] for car in line.get('left_out') or ()]
    ticks = sorted(data['frames'])
    predicted = {tick(line['t']) for line in data['predict']}
    per_task = [len(run) for run in tasks]
    seconds, base = record.get('seconds'), None if beside is None else beside.get('seconds')
    decisions = record.get('decisions')
    return dict(
        bytes=size, sha256=digest, lines=data['lines'], bad_lines=data['bad_lines'],
        kinds=dict(sorted(data['kinds'].items())), schema=head.get('schema'), driver=head.get('driver'),
        lane_limits=head.get('lane_limits'), lane_limits_differ=head.get('lane_limits_differ'),
        sumo_types=head.get('sumo_types'), cars_in_first_frame=len(data['frames'][ticks[0]]) if ticks else None,
        frames=dict(first_t=secs(ticks[0]) if ticks else None, last_t=secs(ticks[-1]) if ticks else None,
                    missing_between=sum(b - a - 1 for a, b in zip(ticks, ticks[1:]))),
        errors=len(data['errors']), errors_may_be_more=len(data['errors']) >= MAX_ERRORS,
        first_errors=[dict(t=e.get('t'), where=e.get('where'), error=e.get('error')) for e in data['errors'][:FIRST]],
        left_out=dict(entries=len(left), cars=sorted({car for _, car in left}),
                      first=[[t, car] for t, car in left[:FIRST]]),
        plan_ticks_without_a_predict_line=sum(tick(line['t']) not in predicted for line in data['plan']),
        tasks=len(tasks), plan_ticks_per_task=spread(per_task),
        overhead=dict(
            seconds=None if seconds is None else round(seconds, 2),
            v05_seconds_same_folder=None if base is None else round(base, 2),
            more_s=None if seconds is None or base is None else round(seconds - base, 2),
            ratio=None if seconds is None or not base else round(seconds / base, 3),
            bytes_per_decision=round(size / decisions, 1) if decisions else None,
            note='clock seconds of the row as results.jsonl has them; the planner record holds no time of its own'))


# --------------------------------------------------------------------------- 3. predictions

class Driven:
    """What every car of one episode drove, from the frame lines: along a recorded path where it stays on it, else
    by phase 0's odometer through the network (None without a network)."""

    def __init__(self, frames, net):
        self.frames, self.net = frames, net
        self.odo, self.run, self.not_connected = {}, {}, 0
        if net is None:
            return
        for k in sorted(frames):
            for car, row in frames[k].items():
                last = frames.get(k - 1, {}).get(car)
                if last is None or car not in self.odo or k - 1 not in self.odo[car]:
                    self.odo.setdefault(car, {})[k], self.run[(car, k)] = 0., k
                    continue
                try:
                    step = C.metres_between(net, last[1], last[2], row[1], row[2])
                except KeyError:                        # a lane the network file does not have
                    step = None
                if step is None:
                    self.not_connected += 1
                    step = math.hypot(row[5] - last[5], row[6] - last[6])
                self.odo[car][k], self.run[(car, k)] = self.odo[car][k - 1] + step, self.run[(car, k - 1)]

    def odometer(self, car, k0, k1):
        if self.net is None or self.run.get((car, k0)) is None or self.run.get((car, k0)) != self.run.get((car, k1)):
            return None
        return self.odo[car][k1] - self.odo[car][k0]

    def metres(self, car, path, k0, k1):
        """(metres from tick k0 to tick k1, how they were measured, the two measures' difference or None)."""
        a, b = self.frames.get(k0, {}).get(car), self.frames.get(k1, {}).get(car)
        if a is None or b is None:
            return None, 'no frame that late', None
        starts, other = starts_of(path), self.odometer(car, k0, k1)
        if a[1] in starts and b[1] in starts:
            exact = (starts[b[1]] + b[2]) - (starts[a[1]] + a[2])
            return exact, 'along its path', None if other is None else abs(exact - other)
        if other is not None:
            return other, 'odometer (left its path)', None
        return None, 'left its path, no network', None


def place_of(net, routes, car, row):
    """Phase 0's rule (experiments/hivemind_predict_check.py:270-273): 'ramp_or_ending' on a lane the car yields
    from or a lane that does not go on along its route, else 'through'; 'unknown' without network or route."""
    if net is None or car not in routes:
        return 'unknown'
    try:
        ending = P.path_info(net, row[1], row[2], routes[car])['end'] == 'dead_end'
    except Exception:
        return 'unknown'
    return 'ramp_or_ending' if row[1] in net.yield_lanes or ending else 'through'


def prediction_samples(data, driven, net, routes, road):
    """One sample per predict line, car and horizon: (who, road, place, horizon, error of mid, inside, strictly
    inside), with how each was measured counted."""
    step_s = (data['head'] or {}).get('step_s')
    samples, how, apart = [], Counter(), []
    if not step_s:
        return samples, how, apart
    for line in data['predict']:
        k0 = tick(line['t'])
        for who, cars in (('human', line.get('seen') or ()), ('ours', line.get('ours') or ())):
            for car in cars:
                band, path, row = line['band'].get(car), line['paths'].get(car), data['frames'].get(k0, {}).get(car)
                if band is None or path is None or row is None:
                    how[f'{who}: no band, path or frame'] += len(HORIZONS)
                    continue
                place = place_of(net, routes, car, row)
                for h in HORIZONS:
                    i = int(round(h / step_s))
                    metres, method, gap = driven.metres(car, path, k0, k0 + tick(h))
                    how[f'{who}: {method}'] += 1
                    if metres is None or i >= len(band['mid']):
                        continue
                    if gap is not None:
                        apart.append(gap)
                    samples.append((who, road, place, h, band['mid'][i] - metres,
                                    band['lo'][i] - TOLERANCE_M <= metres <= band['hi'][i] + TOLERANCE_M,
                                    band['lo'][i] <= metres <= band['hi'][i]))
    return samples, how, apart


def prediction_table(samples):
    """{who: {road: {place: {horizon: error summary and cover}}}}, 'all' beside each road and each place."""
    roads = sorted({s[1] for s in samples})
    table = {}
    for who in ('human', 'ours'):
        table[who] = {}
        for road in ['all'] + roads:
            table[who][road] = {}
            for place in ('all',) + PLACES:
                chosen = [s for s in samples if s[0] == who and road in ('all', s[1]) and place in ('all', s[2])]
                if place == 'unknown' and not chosen:
                    continue
                cells = {}
                for h in HORIZONS:
                    there = [s for s in chosen if s[3] == h]
                    inside, strict = sum(s[5] for s in there), sum(s[6] for s in there)
                    cells[f'{h:g}'] = dict(C.summary([s[4] for s in there]), inside=inside,
                                           inside_share=round(inside / len(there), 4) if there else None,
                                           inside_strictly_share=round(strict / len(there), 4) if there else None)
                table[who][road][place] = cells
    return table


# --------------------------------------------------------------------------- 4. the plan against what v05 did

def tasks_of(plans, every_s):
    """The merge tasks: per car, runs of plan lines of one kind with no plan tick missing between them."""
    by_car = {}
    for line in sorted(plans, key=lambda line: (line['agent'], line['t'])):
        by_car.setdefault(line['agent'], []).append(line)
    runs = []
    for car in sorted(by_car):
        run = []
        for line in by_car[car]:
            if run and (line['task'] != run[-1]['task'] or line['t'] - run[-1]['t'] > every_s + EPS):
                runs.append(run)
                run = []
            run.append(line)
        runs.append(run)
    return runs


def passing_time(frames, car, path, k0, target_m):
    """When the car's front has travelled `target_m` along `path` from tick k0: (seconds, straight between the two
    frames it lies between; the first frame at or past it), or (None, None) if the frames never show it."""
    starts, first = starts_of(path), frames.get(k0, {}).get(car)
    if first is None or first[1] not in starts:
        return None, None
    origin, before = starts[first[1]] + first[2], None
    for k in range(k0, max(frames) + 1):
        row = frames.get(k, {}).get(car)
        if row is None or row[1] not in starts:
            before = None
            continue
        metres = starts[row[1]] + row[2] - origin
        if metres >= target_m - 1e-9:
            if before is None or metres - before <= 1e-9:
                return secs(k), secs(k)
            return round((k - 1 + (target_m - before) / (metres - before)) * DECISION_S, 3), secs(k)
        before = metres
    return None, None


def entry_gap(frames, car, lane, k_in):
    """The two cars `car` went between when it entered `lane` at tick k_in, by the order of entering that lane:
    (the last car to enter before it, the first to enter after it); a car already on the lane in the first frame
    entered before every other. None where the frames show nobody."""
    entered = {}
    for k in sorted(frames):
        for other, row in frames[k].items():
            if other != car and other not in entered and row[1] == lane:
                entered[other] = k
    ahead = [(k, other) for other, k in entered.items() if k <= k_in]
    behind = [(k, other) for other, k in entered.items() if k > k_in]
    return (max(ahead)[1] if ahead else None), (min(behind)[1] if behind else None)


def beside_gap(cars, car, lanes, own_m):
    """The two cars beside a place: the nearest ahead of and behind `own_m` among the cars on `lanes`
    ({lane: start_m}), each by its place along those lanes. None where there is nobody."""
    front = rear = None
    for other, row in cars.items():
        if other == car or row[1] not in lanes:
            continue
        at = lanes[row[1]] + row[2]
        if at > own_m and (front is None or at < front[0]):
            front = (at, other)
        if at <= own_m and (rear is None or at > rear[0]):
            rear = (at, other)
    return (front[1] if front else None), (rear[1] if rear else None)


def slow(frames, car, k0, k1, stop_m_s):
    """How the car drove from tick k0 to k1: seconds below 5 m/s, seconds stopped, lowest speed."""
    speeds = [frames[k][car][3] for k in range(k0, k1 + 1) if car in frames.get(k, {})]
    return dict(below_5_s=round(sum(v < SLOW_M_S for v in speeds) * DECISION_S, 1),
                stopped_s=None if stop_m_s is None else round(sum(v < stop_m_s for v in speeds) * DECISION_S, 1),
                lowest_m_s=round(min(speeds), 2) if speeds else None)


def yield_v05(run, frames, own, stop_m_s):
    """What v05 did at a yield line: `own` is its record of every decision ({tick: ...}) or empty."""
    car, last, k0 = run[0]['agent'], run[-1], tick(run[0]['t'])
    cross_t, past_t = passing_time(frames, car, last['path'], tick(last['t']), last['to_point_m'])
    before_line = [line for line in run if line.get('stop_line_m') is not None and line['stop_line_m'] > 0.]
    line_t = (passing_time(frames, car, before_line[-1]['path'], tick(before_line[-1]['t']),
                           before_line[-1]['stop_line_m'])[0] if before_line else None)
    if own:                                             # every decision: the commit to 0.1 s
        seen, k = [], k0                                # this approach's junction plan, to where it ends
        while k in own and own[k]['junction'] is not None:
            seen.append((k, own[k]['junction']))
            k += 1
        source = f'{V05_LOG}, every decision'
    else:                                               # the plan lines only: every 0.5 s
        seen, source = [(tick(line['t']), line.get('v05') or {}) for line in run], 'plan lines, every plan tick'
    commit = next(((k, plan) for k, plan in seen if plan.get('committed')), None)
    out = dict(happened=cross_t is not None, commit_t=None, commit_from=source,
               committed_plan_ticks=sum(bool((line.get('v05') or {}).get('committed')) for line in run),
               line_t=line_t, cross_t=cross_t, first_frame_past_the_point_t=past_t, held_before_commit_s=None,
               gap=None, gap_in_its_record=None)
    if commit is not None:
        waited = commit[1].get('waited_for') or []
        out.update(commit_t=secs(commit[0]), held_before_commit_s=round(secs(commit[0]) - run[0]['t'], 3),
                   gap_in_its_record=dict(front=waited[-1] if waited else None, rear=commit[1].get('rear'),
                                          gap_at_entry_m=commit[1].get('gap_at_entry'),
                                          note='at the commit: the last car it still waits for, and its `rear`'))
    if past_t is not None:
        front, rear = entry_gap(frames, car, last['target_lane'], tick(past_t))
        out['gap'] = dict(front=front, rear=rear, note='frames: the order of entering the target lane')
    until = max(frames) if line_t is None else int(math.floor(line_t / DECISION_S + 1e-9))
    out.update(slow(frames, car, k0, until, stop_m_s))
    return out


def lane_end_v05(run, frames, own, every_s, until_k):
    """What v05 did at a lane that ends. The change starts with the decision before `maneuver` first shows in its
    own record, and is over at the first decision that shows none; the lane id in the frames flips part way."""
    car, last, k0, k_end = run[0]['agent'], run[-1], tick(run[0]['t']), tick(run[-1]['t'])
    path = last['path']
    at = next((i for i, entry in enumerate(path) if entry[0] == last['target_lane']), len(path))
    targets = {line['target_lane'] for line in run} | {entry[0] for entry in path[at:]}
    flip = next((k for k in range(k0 + 1, until_k + 1) if frames.get(k, {}).get(car, [None, None])[1] in targets),
                None)
    asks = [bool((line.get('v05') or {}).get(key)) for line in run for key in ('committed', 'mask_allows', 'safe')]
    out = dict(happened=False, commit_t=None, commit_from=None, change_start_t=None, change_end_t=None,
               lane_becomes_target_t=secs(flip), asked_plan_ticks=sum(asks[0::3]),
               mask_allows_plan_ticks=sum(asks[1::3]), safe_plan_ticks=sum(asks[2::3]), gap=None,
               request_in_its_record=None)
    limit = k_end + tick(every_s)                       # the change starts before the next plan tick would be
    moving = next((k for k in sorted(own) if k0 < k <= limit and own[k]['maneuver']), None) if own else None
    if moving is not None and moving - 1 in own:
        start = moving - 1
        over = next((k for k in sorted(own) if k > moving and not own[k]['maneuver']), None)
        out.update(happened=True, commit_t=secs(start), commit_from=f'{V05_LOG}, every decision',
                   change_start_t=secs(start), change_end_t=secs(over),
                   request_in_its_record=own[start]['lane'] not in (0, None))
        cars = frames.get(start, {})
        if car in cars:
            own_lanes, new_lanes = starts_of(path[:at]), starts_of(path[at:])
            origin = frames.get(k_end, {}).get(car)
            if origin is not None and origin[1] in own_lanes and cars[car][1] in own_lanes:
                here = own_lanes[cars[car][1]] + cars[car][2] - (own_lanes[origin[1]] + origin[2])
                front, rear = beside_gap(cars, car, new_lanes, here)
                out['gap'] = dict(front=front, rear=rear, note='frames at the start of the change: the nearest cars '
                                  "on the plan's target lanes, the car's place taken along its own lane")
    return out


def movement_check(kind, v05, moved, graded, began_t):
    """Whether the frames and v05's record agree with the movement a code check prints (None: nothing to compare:
    a yield into a lane the gate does not grade, or a lane change that is not the car's first)."""
    if not moved:
        return None
    if kind == 'yield':
        if not graded or v05['first_frame_past_the_point_t'] is None or moved.get('merge_completed_t') is None:
            return None
        return abs(v05['first_frame_past_the_point_t'] - DECISION_S - moved['merge_completed_t']) < EPS
    if v05['change_start_t'] is None or moved.get('lane_change_t') is None or moved['lane_change_t'] < began_t - EPS:
        return None
    return abs(v05['change_start_t'] - moved['lane_change_t']) < EPS


def task_row(run, data, own, moved, every_s, until_k):
    """One merge task: what v05 did, and the planner's ticks against it."""
    kind, car, frames = run[0]['task'], run[0]['agent'], data['frames']
    stop_m_s = ((data['head'] or {}).get('planner') or {}).get('stop_m_s')
    graded = (run[0].get('limits') or {}).get('graded')
    v05 = yield_v05(run, frames, own, stop_m_s) if kind == 'yield' else lane_end_v05(run, frames, own, every_s, until_k)
    actual = v05['cross_t'] if kind == 'yield' else v05['change_start_t']
    gap = v05['gap']

    def view(line):
        chosen = line.get('chosen')
        if chosen is None:
            return dict(t=line['t'], passing=False, planned_t=None, planned_minus_actual_s=None, front=None,
                        rear=None, same_gap=None)
        planned = line['t'] + (chosen['cross_s'] if kind == 'yield' or chosen.get('lane_change_s') is None
                               else chosen['lane_change_s'])
        return dict(t=line['t'], passing=True, planned_t=round(planned, 3),
                    planned_minus_actual_s=None if actual is None else round(planned - actual, 3),
                    front=chosen.get('front'), rear=chosen.get('rear'),
                    same_gap=None if gap is None else (chosen.get('front'), chosen.get('rear')) == (gap['front'],
                                                                                                  gap['rear']))
    views = [view(line) for line in run]
    passing = [v for v in views if v['passing']]
    commit = v05['commit_t']
    if commit is not None:
        before = [v for v in views if v['t'] < commit - EPS]
    else:                                               # never seen committing: every tick is before it, if it went
        before = views if v05['happened'] else []
    refused = Counter()
    for line in run:
        refused.update(line.get('refused') or {})
    planner = dict(
        passing_ticks=len(passing), passing_share=round(len(passing) / len(run), 4),
        first_passing_t=passing[0]['t'] if passing else None,
        first_passing_after_s=round(passing[0]['t'] - run[0]['t'], 3) if passing else None,
        candidates=sum(line.get('candidates') or 0 for line in run),
        feasible=sum(line.get('feasible') or 0 for line in run),
        compared_with='the front passing the merge point (frames)' if kind == 'yield'
        else f'the start of the lane change ({V05_LOG})',
        planned_minus_actual_s=spread([v['planned_minus_actual_s'] for v in passing]),
        passing=[[v['t'], v['planned_t'], v['planned_minus_actual_s'], v['front'], v['rear'], v['same_gap']]
                 for v in passing],
        same_gap_ticks=None if gap is None else sum(bool(v['same_gap']) for v in passing),
        same_front_ticks=None if gap is None else sum(v['front'] == gap['front'] for v in passing),
        at_commit_tick=next((v for v in views if commit is not None and abs(v['t'] - commit) < EPS), None),
        last_tick_before_commit=before[-1] if before else None,
        refused=dict(sorted(refused.items())),
        refused_top=[[name, count] for name, count in
                     sorted(refused.items(), key=lambda item: (-item[1], item[0]))[:3]])
    values = dict(diff=[v['planned_minus_actual_s'] for v in passing], line=[], line_actual=[], arrive_actual=[])
    if kind == 'yield':
        for line in run:
            chosen, arrive = line.get('chosen') or {}, (line.get('v05') or {}).get('arrive_s')
            if chosen.get('line_s') is not None and arrive is not None:
                values['line'].append(chosen['line_s'] - arrive)
            if chosen.get('line_s') is not None and v05['line_t'] is not None:
                values['line_actual'].append(line['t'] + chosen['line_s'] - v05['line_t'])
            if arrive is not None and v05['line_t'] is not None:
                values['arrive_actual'].append(line['t'] + arrive - v05['line_t'])
        planner.update(line_minus_v05_arrive_s=spread(values['line']),
                       planned_line_minus_actual_s=spread(values['line_actual']),
                       v05_arrive_minus_actual_s=spread(values['arrive_actual']))
    v05.update(movement=None if not moved else {key: moved.get(key) for key in ('lane_change_t', 'merge_completed_t')},
               agrees_with_movement=movement_check(kind, v05, moved, graded, run[0]['t']))
    return dict(agent=car, task=kind, graded=graded, began_t=run[0]['t'], ended_t=run[-1]['t'], ticks=len(run),
                target_lanes=list(dict.fromkeys(line['target_lane'] for line in run)), v05=v05, planner=planner,
                _values=values)


def summarize(tasks):
    """A group of tasks together: plan ticks pooled, and the tasks counted."""
    ticks, passing = sum(t['ticks'] for t in tasks), sum(t['planner']['passing_ticks'] for t in tasks)
    refused = Counter()
    for t in tasks:
        refused.update(t['planner']['refused'])
    last = [t['planner']['last_tick_before_commit'] for t in tasks if t['planner']['last_tick_before_commit']]
    return dict(
        tasks=len(tasks), by_kind=dict(sorted(Counter(t['task'] for t in tasks).items())),
        v05_merged_or_changed=sum(t['v05']['happened'] for t in tasks),
        ticks=ticks, passing_ticks=passing, passing_share=round(passing / ticks, 4) if ticks else None,
        tasks_with_a_passing_plan=sum(t['planner']['passing_ticks'] > 0 for t in tasks),
        first_passing_after_s=spread([t['planner']['first_passing_after_s'] for t in tasks]),
        planned_minus_actual_s=spread([v for t in tasks for v in t['_values']['diff']]),
        last_tick_before_commit=dict(tasks=len(last), passing=sum(v['passing'] for v in last),
                                     planned_minus_actual_s=spread([v['planned_minus_actual_s'] for v in last])),
        line_minus_v05_arrive_s=spread([v for t in tasks for v in t['_values']['line']]),
        refused=dict(sorted(refused.items())))


def task_summary(tasks):
    def by(key):
        return {str(name): summarize([t for t in tasks if key(t) == name]) for name in sorted({key(t) for t in tasks},
                                                                                              key=str)}
    return dict(all=summarize(tasks), by_road=by(lambda t: t['road']), by_share=by(lambda t: t['share']),
                by_road_and_share=by(lambda t: f'{t["road"]}|{t["share"]}'))


# --------------------------------------------------------------------------- the whole run

def analyse(folder, traces=TRACES, watch=WATCH, parent=PARENT):
    """Read a finished run and return the report (nothing is written)."""
    run = find_run(folder)
    records, later = read_rows(run)
    refuse(run, records, watch)
    checks = read_check(run)

    def listed(path, used, base=run):
        path = Path(path)
        try:
            name = path.resolve().relative_to(Path(base).resolve()).as_posix()
        except ValueError:
            name = path.name
        return dict(file=name, sha256=C.sha256(path), used=used)
    files = [listed(run / 'results.jsonl', 'the rows, their traces and recorded gates')]
    if checks:
        files.append(listed(run / 'check.json', 'the recorded gates and the movement the code check printed'))
    saved, saved_name, traces = {}, None, None if traces is None else Path(traces)
    if traces is not None and traces.is_file():
        saved = R.read_results(traces)
        results = traces.parent / json.loads(traces.read_text(encoding='utf-8'))['results']
        files += [listed(traces, f"{parent}'s saved traces (summary)", ROOT),
                  listed(results, f"{parent}'s saved traces", ROOT)]
        saved_name = files[-2]['file']
    mine = sorted(((row_set, row), record) for (driver, row_set, row), record in records.items() if driver == watch)
    rows, tasks, samples, how, apart = [], [], [], Counter(), []
    not_connected = 0
    for key, record in mine:
        fields = record['fields']
        first, where, beside_files = episode_of(run, record)
        check = checks.get((watch, key[0], key[1]))
        share, share_from = share_of(record, first)
        row = dict(row_set=key[0], row=key[1], case=fields.get('case'), road=C.road(fields.get('case') or ''),
                   seed=fields.get('seed'), background=fields.get('background'), share=share, share_from=share_from,
                   key=record['key'][:16], decisions=record.get('decisions'), events=record.get('events'),
                   passed_recorded_gates=record.get('passed') if check is None else check['passed_recorded_gates'],
                   failures=record.get('failures') if check is None else check['failures'],
                   gates_from='results.jsonl' if check is None else 'check.json',
                   trace=trace_of(key, record, records, saved, parent), record=None)
        rows.append(row)
        if where is None:
            continue
        log = where / LOG
        data = read_record(log)
        every_s = ((data['head'] or {}).get('every') or 0) * DECISION_S
        runs = tasks_of(data['plan'], every_s) if every_s and data['plan'] else []
        row['record'] = health(data, log.stat().st_size, C.sha256(log), runs, record,
                               records.get((parent, key[0], key[1])))
        files.append(listed(log, 'the planner record'))
        net, routes = load_net(where / 'network.net.xml'), read_routes(where / 'routes.rou.xml')
        for name, used in (('network.net.xml', 'lane lengths, for a car that left its predicted path'),
                           ('routes.rou.xml', "each car's route, for where it is"),
                           (V05_LOG, "v05's own record of every decision")):
            if (where / name).is_file():
                files.append(listed(where / name, used))
        driven = Driven(data['frames'], net)
        not_connected += driven.not_connected
        new, counts, gaps = prediction_samples(data, driven, net, routes, row['road'])
        samples += new
        how.update(counts)
        apart += gaps
        own = read_v05(where / V05_LOG)
        moved = (check or {}).get('movement')
        if moved is None and runs and beside_files != first and (beside_files / 'actions.jsonl.gz').is_file():
            moved = K.movement(first)                   # a benchmark step: no check.json holds it
        last_k = max(data['frames']) if data['frames'] else 0
        for i, plan_run in enumerate(runs):
            car = plan_run[0]['agent']
            later_runs = [tick(r[0]['t']) for r in runs[i + 1:] if r[0]['agent'] == car]
            found = task_row(plan_run, data, own.get(car) or {}, (moved or {}).get(car), every_s,
                             min(later_runs) if later_runs else last_k)
            tasks.append(dict({k: row[k] for k in ('row_set', 'row', 'case', 'road', 'seed', 'share', 'key',
                                                   'passed_recorded_gates')}, **found))
    compared = [r for r in rows if r['trace']['same'] is not None]
    health_all = [r['record'] for r in rows if r['record'] is not None]
    kinds = Counter()
    for h in health_all:
        kinds.update(h['kinds'])
    report = dict(
        schema=SCHEMA, run=dict(folder=run.name, layout='code check' if checks else 'benchmark step', watch=watch,
                                parent=parent, rows=len(rows), later_attempts_left_out=later),
        traces=dict(rows=len(rows), compared=len(compared), same=sum(r['trace']['same'] for r in compared),
                    against_the_same_folder=sum(r['trace']['against'] == 'the same folder' for r in rows),
                    against_saved=sum(r['trace']['against'] == 'saved' for r in rows),
                    saved=saved_name,
                    mismatched=[[r['row_set'], r['row']] for r in compared if not r['trace']['same']],
                    not_compared=[[r['row_set'], r['row']] for r in rows if r['trace']['same'] is None],
                    v05_in_the_same_folder_differs_from_saved=[
                        [r['row_set'], r['row']] for r in rows if r['trace']['against'] == 'the same folder'
                        and r['trace']['same'] and r['trace']['same_as_v05_saved'] is False]),
        health=dict(episodes=len(rows), records=len(health_all),
                    records_missing=[[r['row_set'], r['row']] for r in rows if r['record'] is None],
                    bytes=sum(h['bytes'] for h in health_all), kinds=dict(sorted(kinds.items())),
                    errors=sum(h['errors'] for h in health_all),
                    episodes_with_errors=sum(h['errors'] > 0 for h in health_all),
                    left_out=sum(h['left_out']['entries'] for h in health_all),
                    bad_lines=sum(h['bad_lines'] for h in health_all),
                    lane_limits=dict(sorted(Counter(str(h['lane_limits']) for h in health_all).items())),
                    tasks=len(tasks), plan_ticks_per_task=spread([t['ticks'] for t in tasks]),
                    more_s_than_v05_same_folder=spread([h['overhead']['more_s'] for h in health_all])),
        predictions=dict(
            horizons_s=list(HORIZONS), tolerance_m=TOLERANCE_M, percentile='nearest rank',
            error='mid less the metres driven; median, p90 and max are of its size, bias is the median signed error',
            measured=dict(sorted(how.items())),
            path_against_odometer=dict(n=len(apart), largest_m=round(max(apart), 3) if apart else None,
                                       not_connected_steps=not_connected,
                                       note='where a car stayed on its path both measures exist; this is how far '
                                            'apart they are'),
            errors=prediction_table(samples)),
        rows=rows, tasks=[{k: v for k, v in t.items() if k != '_values'} for t in tasks],
        task_summary=task_summary(tasks) if tasks else None, files=files)
    return rounded(report)


def exit_code(report):
    """1 if a watch row was driven differently from v05, 2 if none was but a row could not be compared, else 0."""
    return 1 if report['traces']['mismatched'] else 2 if report['traces']['not_compared'] else 0


def write(report, out):
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=1, sort_keys=True) + '\n', encoding='utf-8', newline='\n')
    return out


def _stat(cell, unit='s'):
    if not cell['n']:
        return 'none'
    return f'{cell["median"]:+.2f} ({cell["min"]:+.2f} to {cell["max"]:+.2f}) {unit}, n {cell["n"]}'


def table(report):
    """The short table."""
    run, tr, h = report['run'], report['traces'], report['health']
    lines = [f'{run["folder"]} ({run["layout"]}): {run["rows"]} rows of {run["watch"]}',
             f'1. traces: {tr["same"]} of {tr["rows"]} the same as {run["parent"]} ({tr["against_the_same_folder"]} '
             f'against the same folder, {tr["against_saved"]} against saved); MISMATCHED {tr["mismatched"] or "none"}; '
             f'not compared {tr["not_compared"] or "none"}',
             f'2. records: {h["records"]} of {h["episodes"]}, {h["bytes"]} bytes, lines {h["kinds"]}; errors '
             f'{h["errors"]}, cars left out {h["left_out"]}, bad lines {h["bad_lines"]}; lane limits '
             f'{h["lane_limits"]}; {h["tasks"]} tasks; clock s more than v05 in the same folder: '
             f'{_stat(h["more_s_than_v05_same_folder"])}']
    for r in report['rows']:
        rec = r['record']
        same = r['trace']['same']
        lines.append(f'   row {r["row"]} {r["road"]} {r["share"]} ours, seed {r["seed"]}: gates '
                     f'{"pass" if r["passed_recorded_gates"] else r["failures"]}; trace '
                     f'{"same" if same else "NOT COMPARED" if same is None else "DIFFERENT"}'
                     + ('; NO RECORD' if rec is None else
                        f'; {rec["bytes"]} bytes, errors {rec["errors"]}, left out {rec["left_out"]["entries"]}, '
                        f'SUMO types {rec["sumo_types"]}, limits {rec["lane_limits"]}, '
                        f'{rec["overhead"]["seconds"]} s (v05 {rec["overhead"]["v05_seconds_same_folder"]})'))
    lines.append('3. predictions, mid less driven metres: median / 90th percentile / largest, share inside the '
                 'band (n)')
    errors = report['predictions']['errors']
    for who in ('human', 'ours'):
        for road, places in errors[who].items():
            for place, cells in places.items():
                if not any(cell['n'] for cell in cells.values()) or (who == 'ours' and (road, place) != ('all', 'all')):
                    continue
                lines.append(f'   {who:<5} {road:<8} {place:<14} ' + ' | '.join(
                    f'{hz} s: none' if not c['n'] else
                    f'{hz} s: {c["median"]:.2f} / {c["p90"]:.2f} / {c["max"]:.1f}, {c["inside_share"]:.2f} ({c["n"]})'
                    for hz, c in cells.items()))
    p = report['predictions']['path_against_odometer']
    lines.append(f'   measured: {report["predictions"]["measured"]}; path and odometer at most {p["largest_m"]} m '
                 f'apart on {p["n"]} samples')
    lines.append('4. tasks: plan ticks with a passing plan; planned less actual: median (range)')
    for t in report['tasks']:
        v, pl = t['v05'], t['planner']
        did = (f'line {v["line_t"]} s, merge point {v["cross_t"]} s, committed {v["commit_t"]} s, below 5 m/s '
               f'{v["below_5_s"]} s' if t['task'] == 'yield' else
               f'change {v["change_start_t"]} to {v["change_end_t"]} s (lane id flips {v["lane_becomes_target_t"]} s)')
        gap = v['gap'] and (v['gap']['front'], v['gap']['rear'])
        last, at = pl['last_tick_before_commit'], pl['at_commit_tick']
        lines.append(f'   row {t["row"]} {t["road"]} {t["share"]} ours {t["agent"]} {t["task"]} {t["began_t"]}-'
                     f'{t["ended_t"]} s: v05 {did}, between {gap}; passing {pl["passing_ticks"]} of {t["ticks"]} ticks '
                     f'({pl["passing_share"]:.2f}), first {pl["first_passing_t"]} s; planned less actual '
                     f'{_stat(pl["planned_minus_actual_s"])}; last tick before commit '
                     + ('none' if last is None else f'{last["t"]} s: ' + (
                         f'{last["planned_minus_actual_s"]} s' if last['passing'] else 'no passing plan'))
                     + ('' if at is None else f'; at the commit tick {at["t"]} s: ' + (
                         f'{at["planned_minus_actual_s"]} s' if at['passing'] else 'no passing plan'))
                     + f'; same gap on {pl["same_gap_ticks"]} ticks; refused {pl["refused_top"]}'
                     + (f'; line less v05 arrive {_stat(pl["line_minus_v05_arrive_s"])}' if t['task'] == 'yield'
                        else '') + f'; movement agrees: {v["agrees_with_movement"]}')
    if report['task_summary']:
        lines.append('5. by road and share of our cars')
        for name, s in report['task_summary']['by_road_and_share'].items():
            lines.append(f'   {name}: {s["tasks"]} tasks {s["by_kind"]}, {s["tasks_with_a_passing_plan"]} with a '
                         f'passing plan, ticks {s["passing_ticks"]} of {s["ticks"]} ({s["passing_share"]}); planned '
                         f'less actual {_stat(s["planned_minus_actual_s"])}; refused {s["refused"]}')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('run', help='a finished run: the folder that holds results.jsonl (read only)')
    parser.add_argument('--out', help='the JSON file (default documentation/evidence/hivemind-planner/<folder>.json)')
    parser.add_argument('--traces', default=str(TRACES), help="a saved step's rows.summary.json with v05's traces")
    parser.add_argument('--driver', default=WATCH)
    parser.add_argument('--parent', default=PARENT)
    args = parser.parse_args(argv)
    report = analyse(args.run, args.traces, args.driver, args.parent)
    out = write(report, args.out or EVIDENCE / f'{report["run"]["folder"]}.json')
    print(table(report))
    print(f'\nwritten: {out}')
    code = exit_code(report)
    if code:
        print('TRACES DIFFER from v05: see MISMATCHED' if code == 1 else 'some rows could not be compared with v05')
    return code


if __name__ == '__main__':
    sys.exit(main())
