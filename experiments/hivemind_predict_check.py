"""Cooperative planner, phase 0: the forward model against saved runs (documentation/hivemind-planner-build-v01.md).

No simulation. Every `room.jsonl` of one saved step is read (the probe's log, `experiments/hivemind_room.py`
`Probe._snapshot`: every 0.5 s, every car as `[ours, lane_id, lane_pos, speed, length, x, y]`), with the
`network.net.xml`, `routes.rou.xml` and `lanechanges.xml` beside it. Every `--every` seconds (2.0) of every
episode, every car there is predicted 10 s ahead by each model of `traffic/hivemind_predict.py`, and the
prediction is compared with what the car then did: the metres it travelled, from its later lines.

**What a car "then did".** A car's travelled metres between two lines are its lane positions and the network's lane
lengths between them (a lane change keeps the place along the edge). Each half second is checked against the two
logged speeds it lies between.

**What a prediction may know.** The lane and place, speed and length of every car at the start, the network, and
each car's ROUTE (the edges of `routes.rou.xml`, as the watch driver has them from `_distances`). Not the car's
later lane changes: its path keeps the lane it is on where the network connects it. How many cars then did change
lane inside the 10 s is counted and reported apart.

**The models** (`MODELS`). `idm` is the build spec's. `idm_left` adds SUMO's rule against passing on the right for
the cars SUMO drives, and is what a watch driver can run (`WATCH`). `idm_left_junction` is an option that was
tried and is worse. The two `..._plans` models put our cars on the track they then drove (the planner will know
our cars' plans; this is that case with a perfect plan). `idm_type_left_plans` also gives each human car its own
SUMO type (`KNOWN`): it is the check of the model itself, and what it still misses is what SUMO does that the
model does not have.

**The band.** Three settings (cautious, nominal, eager) from the family `traffic.hivemind_predict.widened(k)`: k
times as far from the balanced profile as SUMO's own cautious and attentive profiles. On the even-seed episodes
the smallest k of `BAND_GRID` whose band holds 90% of human cars' travelled metres at 3 s is taken, or, if none
does, the k with the highest cover (the smallest of equals). The cover at 1, 3, 5 and 10 s is then reported on the
odd-seed episodes. A car is held when its travelled metres lie between the lowest and the highest of the three
runs, give or take the log's rounding (positions to 0.01 m, speeds to 0.001 m/s:
`experiments/hivemind_room.py:136-137`). In the band's runs our cars are driven by the model too (a watch driver
does not know their plans); the cover with our cars on their own tracks is reported beside it.

Usage (with .venv-traffic's Python, from this worktree; the folder of saved runs is another worktree's
`outputs/hivemind-mappo`, read only):
    python -m experiments.hivemind_predict_check <saved runs folder> [--step p0-01] [--every 2.0] [--out FILE]
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import hivemind_predict as P          # noqa: E402

SCHEMA = 'hivemind_predict_check_v01'
OUT = ROOT / 'documentation/evidence/hivemind-planner/predict-check.json'
LOG, TICK_S = 'room.jsonl', .5                      # experiments/hivemind_room.py: LOG, EVERY x 0.1 s
BESIDE = ('network.net.xml', 'routes.rou.xml', 'lanechanges.xml')
ROW_SETS = ('hivemind-val', 'hivemind-train', 'hivemind-p1')        # the build spec's "Saved runs you may read"
REFUSED = ('hivemind-held-out', 'hivemind-val2', 'hivemind-confirm-i110')
HORIZON_S, HORIZONS = 10., (1., 3., 5., 10.)
STEPS = int(round(HORIZON_S / TICK_S))
BAND_GRID = (1., 1.5, 2., 2.5, 3., 3.5, 4.)         # widened(k): k = 1 is SUMO's own two outer profiles
COVER_GOAL, COVER_AT_S = .9, 3.                     # the build spec: "holds 90% of human cars at 3 s"
POSITION_ROUND_M, SPEED_ROUND_M_S = .01, .001       # experiments/hivemind_room.py:136-137
ROADS, PLACES = ('pasadena', 'adams', 'i110'), ('ramp_or_ending', 'through')
CAUSES = ('changed lane itself', 'at a yield line', 'a car merged in ahead', 'a car ahead changed lane',
          'a slower car ahead in the lane to its left', 'behind a car of ours', 'behind a human car', 'free road')
MODELS = {
    'constant': 'every car keeps its speed',
    'idm': 'every car is the balanced SUMO background driver behind the nearest car on its own path (the model of '
           'the build spec)',
    'idm_left': 'the same, and above 60 km/h a human car does not pass a slower car in the lane to its left (a '
                'SUMO rule)',
    'idm_left_junction': 'the same, and a car on the internal lane of a junction leads the cars about to enter the '
                         'lane it enters',
    'idm_left_plans': 'human cars as in idm_left; our cars on the track they then drove',
    'idm_type_plans': 'human cars with their own SUMO type, without the left-lane rule; our cars on their track',
    'idm_type_left_plans': 'human cars with their own SUMO type and the left-lane rule; our cars on their track',
}
WATCH, KNOWN = 'idm_left', 'idm_type_left_plans'      # what a watch driver can run; the check of the model itself


def road(case):
    """experiments/hivemind_room.py:98-99."""
    return 'pasadena' if 'pasadena' in case else 'adams' if 'adams' in case else 'i110'


def tolerance_m(horizon_s):
    """What the log's rounding alone can move a travelled distance: two rounded places and a rounded speed."""
    return POSITION_ROUND_M + SPEED_ROUND_M_S / 2. * horizon_s


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def rank(values, share):
    """The nearest-rank percentile: the smallest value with at least `share` of the values at or below it."""
    ordered = sorted(values)
    return ordered[max(0, math.ceil(share * len(ordered)) - 1)]


def summary(errors):
    """Count, median, 90th percentile and largest of the absolute errors, and the median signed error."""
    if not errors:
        return dict(n=0, median=None, p90=None, max=None, bias=None)
    size = [abs(e) for e in errors]
    return dict(n=len(errors), median=round(rank(size, .5), 3), p90=round(rank(size, .9), 3),
                max=round(max(size), 3), bias=round(rank(errors, .5), 3))


# --------------------------------------------------------------------------- reading one episode

def rows_of(step_dir):
    """{first 16 of the key: the row's fields} from the step's results.jsonl."""
    rows = {}
    with open(Path(step_dir) / 'results.jsonl', encoding='utf-8') as handle:
        for line in handle:
            entry = json.loads(line)
            rows[entry['key'][:16]] = dict(entry['fields'], attempt=entry.get('attempt'))
    return rows


def read_ticks(path):
    """The tick lines of one room.jsonl in time order: [(t, {car: [ours, lane, pos, speed, length, x, y]})]."""
    ticks = []
    with open(path, encoding='utf-8') as handle:
        for line in handle:
            entry = json.loads(line)
            if entry['kind'] == 'tick':
                ticks.append((entry['t'], entry['cars']))
    ticks.sort(key=lambda tick: tick[0])
    for (a, _), (b, _) in zip(ticks, ticks[1:]):
        if abs(b - a - TICK_S) > 1e-6:
            raise ValueError(f'{path}: lines {a} and {b} are not {TICK_S} s apart')
    return ticks


def read_routes(path):
    """({car: its route's edges}, {car: its type}, {type: its attributes}) of a routes.rou.xml."""
    root = ET.parse(path).getroot()
    types = {v.get('id'): dict(v.attrib) for v in root.findall('vType')}
    named = {r.get('id'): r.get('edges').split() for r in root.findall('route')}
    routes, kinds = {}, {}
    for vehicle in root.findall('vehicle'):
        routes[vehicle.get('id')] = named[vehicle.get('route')]
        kinds[vehicle.get('id')] = vehicle.get('type')
    return routes, kinds, types


def metres_between(net, a, pa, b, pb):
    """Travelled metres from place pa on lane a to place pb on lane b one line later, or None if the network does
    not connect them within three lanes (a lane change in the same half second is looked for too)."""
    if a == b or net.edge[a] == net.edge[b]:
        return pb - pa
    beside = [] if a in net.internal else [lane for lane in net.length if net.edge[lane] == net.edge[a] and lane != a]
    for first in [a] + beside:
        best, frontier = None, [(first, net.length[first] - pa)]
        for _ in range(3):
            following = []
            for lane, far in frontier:
                for after in net.next[lane]:
                    if after == b:
                        best = far + pb if best is None else min(best, far + pb)
                    following.append((after, far + net.length[after]))
            frontier = following
        if best is not None:
            return best
    return None


class Episode:
    """One saved episode: the network, every car's track and travelled metres, routes and SUMO types."""

    def __init__(self, folder, fields):
        self.folder, self.fields = Path(folder), fields
        self.net = P.paths_from_net(self.folder / 'network.net.xml')
        self.ticks = read_ticks(self.folder / LOG)
        self.routes, self.kinds, self.types = read_routes(self.folder / 'routes.rou.xml')
        self.road, self.seed = road(fields['case']), int(fields['seed'])
        self.first, self.rows, self.odo = {}, {}, {}
        self.broken = self.half_seconds = self.off_speed = 0
        self.off_speed_worst = 0.
        for k, (_, cars) in enumerate(self.ticks):
            for car, row in cars.items():
                if car not in self.first:
                    self.first[car], self.rows[car], self.odo[car] = k, [], [0.]
                elif self.first[car] + len(self.rows[car]) != k:
                    raise ValueError(f'{folder}: {car} leaves the log and comes back')
                else:
                    last = self.rows[car][-1]
                    step = metres_between(self.net, last[1], last[2], row[1], row[2])
                    if step is None:
                        self.broken += 1
                        step = math.hypot(row[5] - last[5], row[6] - last[6])
                    # the half second against its two speeds: SUMO moves a car by its new speed each 0.1 s, so
                    # with a speed that only rises or only falls the metres lie between 0.5 s at either speed
                    low, high = sorted((last[3], row[3]))
                    off = max(low * TICK_S - step, step - high * TICK_S) - 2 * POSITION_ROUND_M
                    self.half_seconds += 1
                    if off > 0.:
                        self.off_speed, self.off_speed_worst = self.off_speed + 1, max(self.off_speed_worst, off)
                    self.odo[car].append(self.odo[car][-1] + step)
                self.rows[car].append(row)
        self.ours = {car for car, rows in self.rows.items() if rows[0][0]}
        self.humans = set(self.rows) - self.ours

    def at(self, car, k):
        """The car's line at tick k, or None."""
        j = k - self.first.get(car, k + 1)
        return self.rows[car][j] if 0 <= j < len(self.rows[car]) else None

    def travelled(self, car, k, steps):
        """Metres the car travelled from tick k to tick k + steps, or None if it is not logged that long."""
        j = k - self.first[car]
        return self.odo[car][j + steps] - self.odo[car][j] if j + steps < len(self.odo[car]) else None

    def route(self, car, k):
        """The car's route edges; from its own later track where the route file does not have the car."""
        if car in self.routes:
            return self.routes[car]
        return [row[1] for row in self.rows[car][k - self.first[car]:]]

    def cars_at(self, k):
        """Every car at tick k as the forward model takes it, its path along its route in the lane it is on."""
        out, notes = [], {}
        for car in self.ticks[k][1]:
            ours, lane, pos, speed, length = self.at(car, k)[:5]
            info = P.path_info(self.net, lane, pos, self.route(car, k))
            out.append(dict(id=car, ours=ours, lane=lane, pos=pos, speed=speed, length=length, path=info['path'],
                            yields=info['yields'], exits=info['end'] == 'route'))
            if not ours:        # SUMO's rule against passing on the right is for the cars SUMO drives
                out[-1]['left'] = P.left_path(self.net, info['path'])
            notes[car] = info
        return out, notes

    def own_track(self, car, k):
        """(plan, path) of the track the car then drove from tick k: [(t, travelled m, speed)] and the lanes it
        was on, a lane change shown by ending the lane where the car left it."""
        j0 = k - self.first[car]
        rows, odo = self.rows[car][j0:j0 + STEPS + 1], self.odo[car][j0:j0 + STEPS + 1]
        plan = [(i * TICK_S, metres - odo[0], rows[i][3]) for i, metres in enumerate(odo)]
        path = []
        for i, row in enumerate(rows):
            lane, start = row[1], plan[i][1] - row[2]
            if path and path[-1][0] == lane:
                continue
            if path:
                before = path[-1]
                if self.net.edge[before[0]] == self.net.edge[lane]:         # a lane change: leave the old lane here
                    path[-1] = (before[0], before[1], max(0., plan[i][1] - before[1]), before[3])
                else:
                    end = before[1] + before[2]
                    for between in self.net.next[before[0]]:                # an internal lane passed between lines
                        if between in self.net.internal and lane in self.net.next[between] \
                                and abs(end + self.net.length[between] - start) < 1.:
                            path.append((between, end, self.net.length[between], self.net.limit[between]))
            path.append((lane, start, self.net.length[lane], self.net.limit[lane]))
        rest = P.path_info(self.net, rows[-1][1], rows[-1][2], self.route(car, k))['path'][1:]
        path += [(lane, start + plan[-1][1], length, limit) for lane, start, length, limit in rest]
        return plan, path

    def where(self, car, k, info):
        """'ramp_or_ending' on a lane the car yields from or a lane that does not go on along its route."""
        lane = self.at(car, k)[1]
        return 'ramp_or_ending' if lane in self.net.yield_lanes or info['end'] == 'dead_end' else 'through'


def find_episodes(runs, step):
    """Every room.jsonl of a saved step, with its row, refusing rows the build may not read."""
    step_dir = Path(runs) / 'benchmark' / step
    if step.startswith('p4-') or not step_dir.is_dir():
        raise SystemExit(f'not a step this check may read: {step_dir}')
    rows, found = rows_of(step_dir), []
    logs = sorted(step_dir.glob(f'episodes/*/*/episode-*/{LOG}'),
                  key=lambda log: (log.parts[-4], log.parts[-3] != 'first', log.parts[-3]))    # a row's first run first
    for log in logs:
        key, attempt = log.parts[-4], log.parts[-3]
        fields = rows.get(key)
        if fields is None or fields.get('row_set') in REFUSED or fields.get('row_set') not in ROW_SETS:
            raise SystemExit(f'{log}: row set {None if fields is None else fields.get("row_set")!r} is not one of '
                             f'{ROW_SETS}; nothing was read')
        found.append((log, key, attempt, fields))
    return step_dir, found


# --------------------------------------------------------------------------- one start: predictions and truth

def own_type(types, kind):
    """A SUMO vehicle type's numbers as the model's settings (the keys of traffic.hivemind_predict)."""
    t = types[kind]
    return dict(accel=float(t['accel']), decel=float(t['decel']), tau=float(t['tau']), min_gap=float(t['minGap']),
                speed_factor=float(t['speedFactor']), max_speed=float(t['maxSpeed']),
                emergency=float(t['emergencyDecel']))


def without_left(cars):
    return [{key: value for key, value in car.items() if key != 'left'} for car in cars]


def predictions(episode, k, grid=()):
    """Every model's run from tick k and, per band width of `grid`, the cautious and eager runs with our cars
    modelled, the same with our cars on their tracks, and the cautious run that does not wait at yield lines:
    ({model: run}, {k: (cautious, eager, cautious, eager, cautious)}, cars, notes)."""
    cars, notes = episode.cars_at(k)
    plans, planned = {}, []
    for car in cars:
        if car['ours']:
            plans[car['id']], path = episode.own_track(car['id'], k)
            planned.append(dict(car, path=path))
        else:
            planned.append(car)
    typed = [dict(car, idm=own_type(episode.types, episode.kinds[car['id']]))
             if not car['ours'] and car['id'] in episode.kinds else car for car in planned]

    def go(fleet, model, **more):
        return P.rollout(fleet, model, HORIZON_S, TICK_S, **more)

    runs = {
        'constant': go(without_left(cars), 'constant'),
        'idm': go(without_left(cars), P.NOMINAL),
        'idm_left': go(cars, P.NOMINAL),
        'idm_left_junction': go(cars, dict(P.NOMINAL, junction=True)),
        'idm_left_plans': go(planned, P.NOMINAL, plans=plans),
        'idm_type_plans': go(without_left(typed), P.NOMINAL, plans=plans),
        'idm_type_left_plans': go(typed, P.NOMINAL, plans=plans),
    }
    bands = {}
    for width in grid:
        cautious, eager = P.widened(width)
        bands[width] = (go(cars, cautious), go(cars, eager), go(planned, cautious, plans=plans),
                        go(planned, eager, plans=plans), go(cars, P.widened(width, wait_at_yield=False)[0]))
    return runs, bands, cars, notes


def ahead(episode, car, where, k):
    """The nearest logged car ahead of `car` at tick k on the lanes `where` ({lane: start in the car's frame at
    the prediction's start}, its own path or the lanes to its left): (id, bumper gap m, its speed) or None.
    The car's own place is taken along its own lane, which the two sets of lanes share edge by edge."""
    me = episode.at(car, k)
    if me is None:
        return None
    base = next((start for lane, start in where.items() if episode.net.edge[lane] == episode.net.edge[me[1]]), None)
    if base is None:
        return None
    mine, best = base + me[2], None
    for other, row in episode.ticks[k][1].items():
        if other == car or row[1] not in where:
            continue
        front = where[row[1]] + row[2]
        if front > mine and (best is None or front < best[3]) and front - row[4] - mine <= P.NOMINAL['range_m']:
            best = (other, front - row[4] - mine, row[3], front)
    return None if best is None else best[:3]


def cause(episode, car, k, steps, info):
    """What stands between this car and a prediction over `steps` lines: the first that holds of CAUSES."""
    net = episode.net
    own = {lane: start for lane, start, _, _ in reversed(info['path'])}
    left = {lane: start for lane, start, _, _ in reversed(P.left_path(net, info['path']))}
    edges = {net.edge[lane] for lane in own}
    for i in range(1, steps + 1):
        row = episode.at(car, k + i)
        if row is not None and row[1] not in own:
            return CAUSES[0]
    if episode.at(car, k)[1] in net.yield_lanes:
        return CAUSES[1]
    first = ahead(episode, car, own, k)
    for i in range(1, steps + 1):
        now = ahead(episode, car, own, k + i)
        if first is not None:
            gone = episode.at(first[0], k + i)
            if gone is not None and gone[1] not in own:
                return CAUSES[3]
        if now is None or (first is not None and now[0] == first[0]):
            continue
        was = episode.at(now[0], k)
        if was is not None and was[1] not in own:
            return CAUSES[3] if net.edge[was[1]] in edges else CAUSES[2]
    for i in range(0, steps + 1):
        row, beside = episode.at(car, k + i), ahead(episode, car, left, k + i)
        if row is not None and beside is not None and row[3] >= P.NOMINAL['no_pass_right_m_s'] and beside[2] < row[3]:
            return CAUSES[4]
    if first is None:
        return CAUSES[7]
    return CAUSES[5] if episode.at(first[0], k)[0] else CAUSES[6]


def samples_of(episode, every_s, grid=()):
    """One record per car per start of this episode: its errors per model and horizon, and the band's runs."""
    every, index = int(round(every_s / TICK_S)), {h: int(round(h / TICK_S)) for h in HORIZONS}
    out = []
    for k in range(0, len(episode.ticks) - 1, every):
        runs, bands, cars, notes = predictions(episode, k, grid if episode.humans else ())
        for car in cars:
            name, info = car['id'], notes[car['id']]
            truth = {h: episode.travelled(name, k, index[h]) for h in HORIZONS}
            truth = {h: metres for h, metres in truth.items() if metres is not None}
            if not truth:
                continue
            on_path = {lane for lane, _, _, _ in info['path']}
            left = next((i * TICK_S for i in range(1, STEPS + 1)
                         if episode.at(name, k + i) is not None and episode.at(name, k + i)[1] not in on_path), None)
            sample = dict(car=name, t=episode.ticks[k][0], first_line=k == 0, ours=bool(car['ours']),
                          road=episode.road, seed=episode.seed, where=episode.where(name, k, info),
                          kind=episode.kinds.get(name), truth=truth, left_path_s=left,
                          dead_end=info['end'] == 'dead_end',
                          errors={model: {h: run[name]['m'][index[h]] - truth[h] for h in truth}
                                  for model, run in runs.items()},
                          cause={} if car['ours'] else {h: cause(episode, name, k, index[h], info) for h in truth},
                          band={})
            if not car['ours']:
                for width, pair in bands.items():
                    sample['band'][width] = {
                        h: tuple((min(values), max(values)) for values in (
                            [run[name]['m'][index[h]] for run in (pair[0], runs[WATCH], pair[1])],
                            [run[name]['m'][index[h]] for run in (pair[2], runs[WATCH + '_plans'], pair[3])],
                            [run[name]['m'][index[h]] for run in (pair[4], runs[WATCH], pair[1])]))
                        for h in truth}
            out.append(sample)
    return out


# --------------------------------------------------------------------------- the report

def held(sample, width, horizon, kind=0, tolerance=None):
    """Whether the band of `width` holds the car's travelled metres at `horizon`. `kind`: 0 the band, 1 the band
    with our cars on their own tracks, 2 the band whose cautious run does not wait at yield lines."""
    low, high = sample['band'][width][horizon][kind]
    slack = tolerance_m(horizon) if tolerance is None else tolerance
    return low - slack <= sample['truth'][horizon] <= high + slack


def cover(samples, width, horizon, kind=0, tolerance=None):
    """dict(n, held, share) of the samples that reach `horizon`."""
    there = [s for s in samples if horizon in s['truth']]
    count = sum(held(s, width, horizon, kind, tolerance) for s in there)
    return dict(n=len(there), held=count, share=round(count / len(there), 4) if there else None)


def error_table(samples):
    """{model: {who: {road: {where: {horizon: summary}}}}}, 'all' beside each road and each place."""
    table = {}
    for model in MODELS:
        table[model] = {}
        for who, ours in (('human', False), ('ours', True)):
            table[model][who] = {}
            for road_name in ('all',) + ROADS:
                table[model][who][road_name] = {}
                for place in ('all',) + PLACES:
                    chosen = [s for s in samples if s['ours'] == ours and road_name in ('all', s['road'])
                              and place in ('all', s['where'])]
                    table[model][who][road_name][place] = {
                        f'{h:g}': summary([s['errors'][model][h] for s in chosen if h in s['truth']])
                        for h in HORIZONS}
    return table


def lane_change_table(samples):
    """How many starts (and cars) left their predicted path inside the 10 s, by who and road."""
    table = {}
    for who, ours in (('human', False), ('ours', True)):
        table[who] = {}
        for road_name in ('all',) + ROADS:
            chosen = [s for s in samples if s['ours'] == ours and road_name in ('all', s['road'])]
            left = [s for s in chosen if s['left_path_s'] is not None]
            table[who][road_name] = dict(
                starts=len(chosen), starts_left_path=len(left),
                cars=len({(s['episode'], s['car']) for s in chosen}),
                cars_left_path=len({(s['episode'], s['car']) for s in left}),
                starts_on_a_lane_that_ends=sum(s['dead_end'] for s in chosen))
    return table


def model_misses(human, horizon, beyond_m=.25):
    """Where the model with everything known (KNOWN) is still more than `beyond_m` off: by cause, every seed."""
    there = [s for s in human if horizon in s['truth']]
    out = {name: dict(starts=0, off=0) for name in CAUSES}
    for s in there:
        out[s['cause'][horizon]]['starts'] += 1
        out[s['cause'][horizon]]['off'] += abs(s['errors'][KNOWN][horizon]) > beyond_m
    return dict(model=KNOWN, beyond_m=beyond_m, starts=len(there), off=sum(row['off'] for row in out.values()),
                by_cause=out)


def band_report(samples):
    """The fit on even seeds, the cover on odd seeds, and what the misses are."""
    human = [s for s in samples if not s['ours']]
    even, odd = ([s for s in human if s['seed'] % 2 == rest] for rest in (0, 1))
    fit = {}
    for k in BAND_GRID:
        size = sorted(s['band'][k][COVER_AT_S][0][1] - s['band'][k][COVER_AT_S][0][0]
                      for s in even if COVER_AT_S in s['truth'] and s['where'] == 'through')
        fit[f'{k:g}'] = dict(
            cover(even, k, COVER_AT_S),
            without_the_wait_at_yield_lines=cover(even, k, COVER_AT_S, kind=2)['share'],
            **{place: cover([s for s in even if s['where'] == place], k, COVER_AT_S)['share'] for place in PLACES},
            through_width_median_m=round(rank(size, .5), 3) if size else None)
    reaching = [k for k in BAND_GRID if (fit[f'{k:g}']['share'] or 0.) >= COVER_GOAL]
    best = max((fit[f'{k:g}']['share'] or 0.) for k in BAND_GRID)
    chosen = reaching[0] if reaching else next(k for k in BAND_GRID if (fit[f'{k:g}']['share'] or 0.) == best)
    cautious, eager = P.widened(chosen)
    settings = dict(cautious=cautious, nominal=dict(P.NOMINAL), eager=eager)

    def covers(group):
        return {f'{h:g}': dict(cover(group, chosen, h), strict=cover(group, chosen, h, tolerance=0.)['share'],
                               with_our_plans=cover(group, chosen, h, kind=1)['share'],
                               without_the_wait_at_yield_lines=cover(group, chosen, h, kind=2)['share'],
                               tolerance_m=round(tolerance_m(h), 4)) for h in HORIZONS}

    def widths(group):
        out = {}
        for h in HORIZONS:
            size = [s['band'][chosen][h][0][1] - s['band'][chosen][h][0][0] for s in group if h in s['truth']]
            out[f'{h:g}'] = dict(n=len(size), median=round(rank(size, .5), 3) if size else None,
                                 p90=round(rank(size, .9), 3) if size else None)
        return out

    def misses(group, horizon):
        there = [s for s in group if horizon in s['truth']]
        out = {name: dict(starts=0, missed=0, slower_than_the_band=0, faster_than_the_band=0) for name in CAUSES}
        for s in there:
            row = out[s['cause'][horizon]]
            row['starts'] += 1
            if not held(s, chosen, horizon):
                row['missed'] += 1
                low = s['band'][chosen][horizon][0][0]
                row['slower_than_the_band' if s['truth'][horizon] < low else 'faster_than_the_band'] += 1
        lost = [s for s in there if not held(s, chosen, horizon)]
        return dict(by_cause=out, missed=len(lost), starts=len(there),
                    missed_on_the_first_line_of_an_episode=sum(s['first_line'] for s in lost),
                    starts_on_the_first_line_of_an_episode=sum(s['first_line'] for s in there),
                    missed_by_place={place: sum(s['where'] == place for s in lost) for place in PLACES},
                    starts_by_place={place: sum(s['where'] == place for s in there) for place in PLACES})

    return dict(
        family='traffic.hivemind_predict.widened(k): cautious and eager k times as far from native_balanced as '
               'native_cautious and native_attentive are, in tau, accel and speedFactor; the cautious run also '
               'waits at yield lines',
        grid=list(BAND_GRID), goal=dict(share=COVER_GOAL, at_s=COVER_AT_S),
        fit_on_even_seeds=fit, reached=bool(reaching), chosen_k=chosen, settings=settings,
        module_band_k=P.BAND_K, module_band_matches=P.BAND_K == chosen and P.BAND == settings,
        cars=dict(even=len({(s['episode'], s['car']) for s in even}), odd=len({(s['episode'], s['car']) for s in odd})),
        cover=dict(even=covers(even), odd=covers(odd)),
        cover_by_place={half: {place: {f'{h:g}': cover([s for s in group if s['where'] == place], chosen, h)
                                       for h in HORIZONS} for place in PLACES}
                        for half, group in (('even', even), ('odd', odd))},
        width_m=dict(even=widths(even), odd=widths(odd)),
        misses_at_3_s=dict(even=misses(even, COVER_AT_S), odd=misses(odd, COVER_AT_S)),
        what_the_model_itself_misses_at_3_s=model_misses(human, COVER_AT_S))


def sumo_settings(episodes):
    """The vehicle types of the route files, the SUMO that wrote the lane-change logs, and its logged changes."""
    kinds, used, versions, steps, changes = {}, Counter(), Counter(), Counter(), Counter()
    for episode in episodes:
        for name, attributes in episode.types.items():
            if kinds.setdefault(name, attributes) != attributes:
                raise ValueError(f'{episode.folder}: vehicle type {name} differs between episodes')
        used.update(episode.kinds[car] for car in episode.humans)
        text = (episode.folder / 'lanechanges.xml').read_text(encoding='utf-8')
        versions.update(re.findall(r'by Eclipse SUMO (\S+ \S+)', text))
        steps.update(re.findall(r'<step-length value="([^"]+)"', text))
        for change in ET.fromstring(text).iter('change'):
            changes['our cars' if change.get('type') == 'controlled' else 'human cars'] += 1
    return dict(vehicle_types=kinds, human_cars_by_type=dict(sorted(used.items())),
                written_by=dict(sorted(versions.items())), step_length=dict(sorted(steps.items())),
                logged_lane_changes=dict(sorted(changes.items())))


def check(runs, step, every_s=2., out=OUT):
    """Read the step, run every model, write the evidence file and return it."""
    step_dir, found = find_episodes(runs, step)
    runs = Path(runs)
    files, seen, episodes, listing, samples = [], {}, [], [], []
    results = step_dir / 'results.jsonl'
    files.append(dict(file=results.relative_to(runs).as_posix(), sha256=sha256(results), used='the rows'))
    for log, key, attempt, fields in found:
        digest = sha256(log)
        entry = dict(key=key, attempt=attempt, row=fields.get('row'), row_set=fields['row_set'], case=fields['case'],
                     road=road(fields['case']), seed=int(fields['seed']), background=fields.get('background'),
                     driver=fields.get('driver'), half='even' if int(fields['seed']) % 2 == 0 else 'odd',
                     same_bytes_as=seen.get(digest))
        files.append(dict(file=log.relative_to(runs).as_posix(), sha256=digest,
                          used='statistics' if digest not in seen else f'read; the same bytes as {seen[digest]}'))
        for name in BESIDE:
            files.append(dict(file=(log.parent / name).relative_to(runs).as_posix(), sha256=sha256(log.parent / name),
                              used='statistics' if digest not in seen else 'hashed only (a second copy of an episode)'))
        if digest not in seen:
            seen[digest] = f'{key}/{attempt}'
            episode = Episode(log.parent, fields)
            episodes.append(episode)
            mine = samples_of(episode, every_s, BAND_GRID)
            for sample in mine:
                sample['episode'] = key
            samples += mine
            entry.update(ours=len(episode.ours), humans=len(episode.humans), lines=len(episode.ticks),
                         first_s=episode.ticks[0][0], last_s=episode.ticks[-1][0], starts=len(mine))
        listing.append(entry)
    report = dict(
        schema=SCHEMA, made=datetime.date.today().isoformat(),
        source=dict(runs=runs.name, step=step, note='the folder of saved runs is given on the command line and read '
                                                    'only; file names below are relative to it',
                    row_sets=sorted({e['row_set'] for e in listing}), logs_read=len(found), episodes_used=len(episodes),
                    episodes_with_human_cars=sum(bool(e.humans) for e in episodes)),
        method=dict(every_s=every_s, horizon_s=HORIZON_S, horizons_s=list(HORIZONS), step_s=TICK_S, inner_s=P.INNER_S,
                    error='predicted minus driven travelled metres; median, p90 and max are of its size, bias is '
                          'the median signed error',
                    percentile='nearest rank',
                    where='ramp_or_ending: on a lane the car yields from (a ramp and its junction lane) or on a '
                          'lane that does not connect to the next edge of its route; through: any other lane',
                    path='along the route edges of routes.rou.xml, keeping the lane the car is on',
                    halves='even and odd seeds; the same seed gives the same first cars on both ramp roads'),
        sumo=sumo_settings(episodes),
        models=dict(MODELS), watch_model=WATCH, model_check=KNOWN, nominal=dict(P.NOMINAL),
        truth_check=dict(half_seconds=sum(e.half_seconds for e in episodes),
                         not_connected=sum(e.broken for e in episodes),
                         outside_their_two_speeds=sum(e.off_speed for e in episodes),
                         worst_outside_m=round(max(e.off_speed_worst for e in episodes), 3),
                         note='a half second counts as outside when its metres are more than the rounding (0.02 m) '
                              'beyond 0.5 s at the lower or the higher of its two logged speeds'),
        errors=error_table(samples), lane_changes=lane_change_table(samples), band=band_report(samples),
        episodes=listing, files=files)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=1) + '\n', encoding='utf-8')
    return report


def table(report):
    """The short table: human cars under every model, our cars for reference, and the band."""
    source, lines = report['source'], []
    lines.append(f'{source["episodes_used"]} episodes ({source["logs_read"]} logs read), '
                 f'{source["episodes_with_human_cars"]} with human cars; size of the error in metres travelled: '
                 'median / 90th percentile / largest (n)')

    def cells(rows):
        return ' | '.join('%g s: none' % h if not rows[f'{h:g}']['n'] else
                          '%g s: %.2f / %.2f / %.1f (%d)' % (h, rows[f'{h:g}']['median'], rows[f'{h:g}']['p90'],
                                                             rows[f'{h:g}']['max'], rows[f'{h:g}']['n'])
                          for h in HORIZONS)

    for title, road_name, place in (('human cars, all', 'all', 'all'), ('human, through lanes', 'all', 'through'),
                                    ('human, ramp or ending lane', 'all', 'ramp_or_ending'),
                                    ('human, pasadena', 'pasadena', 'all'), ('human, adams', 'adams', 'all'),
                                    ('human, i110', 'i110', 'all')):
        lines.append(title)
        lines += [f'  {model:<20}{cells(report["errors"][model]["human"][road_name][place])}' for model in MODELS]
    lines.append('our cars, all (reference)')
    lines += [f'  {model:<20}{cells(report["errors"][model]["ours"]["all"]["all"])}' for model in ('constant', 'idm')]
    band = report['band']
    lines.append('band: k = %g (the goal is %s on even seeds); cover at 3 s by k on even seeds, and without the '
                 'wait at yield lines: %s' % (
                     band['chosen_k'], 'reached' if band['reached'] else 'NOT reached',
                     ', '.join(f'{k}: {row["share"]:.3f} ({row["without_the_wait_at_yield_lines"]:.3f})'
                               for k, row in band['fit_on_even_seeds'].items())))
    for half in ('even', 'odd'):
        lines.append(f'  cover on {half} seeds: ' + ' | '.join(
            f'{h} s: {row["held"]}/{row["n"]} = {row["share"]:.3f} (our plans known: {row["with_our_plans"]:.3f})'
            for h, row in band['cover'][half].items()))
        miss = band['misses_at_3_s'][half]
        lines.append(f'  misses at 3 s on {half} seeds ({miss["missed"]} of {miss["starts"]}): ' + ', '.join(
            f'{name} {row["missed"]}/{row["starts"]}' for name, row in miss['by_cause'].items() if row['starts']))
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('runs', help='the folder of saved runs (outputs/hivemind-mappo of its worktree; read only)')
    parser.add_argument('--step', default='p0-01')
    parser.add_argument('--every', type=float, default=2.)
    parser.add_argument('--out', default=str(OUT))
    args = parser.parse_args(argv)
    print(table(check(args.runs, args.step, args.every, args.out)))
    print(f'\nwritten: {args.out}')


if __name__ == '__main__':
    main()
