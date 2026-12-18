"""Full stops in the 3D view's traffic, counted without the view (release v8's measure; documentation/moving-merge-v8.md).

A run is the live scene of `scripts/live_isaac_viewer.py --scene la-sumo-hive` (traffic/live_sumo_hive.py: SUMO's
drivers, a share of the cars hivemind with goals) with the layers of one sweep arm on its hivemind cars, stepped
without Isaac Sim. The sweep (experiments/sumo_sweep.py) reports time standing, not how often a car that was driving
came to a halt; this counts that, and where.

    python experiments/merge_stops.py --arms av-v7 av-v8 --seeds 30
    python experiments/merge_stops.py --arms av-v8 av-v8-room av-v8-ahead --seeds 30     (candidates beside the release)
    python experiments/merge_stops.py --arms av-off av-v7 av-v8 --cars 1400 --share 80 --minutes 30 --jobs 3
    python experiments/merge_stops.py --arms av-v8 --stack try=pkg.mod:Layer+pkg.mod:Other --seeds 30
                                          (`try`: a stack of layers that is not a sweep arm, run beside the arms)

Counted after `--warmup` seconds, for hivemind and regular cars apart:

  full stop     a car under 0.3 m/s that was over 4 m/s (9 mph) in the 30 s before; it is counted again only after it
                has been over 4 m/s again, so a queue that creeps is one stop a car
  under 5 mph   the same for 2.2 m/s
  stood         seconds under 0.3 m/s after such a stop
  hard brake    the step a car's braking first passes 3 (and 4.5) m/s^2, as traffic/car_ledger.py
  distance      km driven

and each stop by where it happened:

  zipper        on a lane that ends within 40 m of a point where two roads join (traffic.sumo_zipper.merges_of)
  lane change   elsewhere, and SUMO says the car wants another lane for its route (it could not change in time)
  other         neither: behind a stopped car, at a junction, yielding

and each stop by what was ahead of the car in its own lane when it halted:

  road open        no car within 12 m ahead that was under 2 m/s: nothing in its lane made it stop (it waited to
                   change lane, for its turn at a zipper, at a junction). For hivemind cars this is the number
                   release v8 is judged on: a hivemind car should not halt with the road ahead of it open
  behind hivemind  it halted in a queue (each car within 12 m of the next and under 2 m/s) whose first car is a
                   hivemind car
  behind regular   ...whose first car is a regular car: a queue the hivemind cars cannot prevent

and the stops together as jams:

  jam           full stops that follow one another within 30 s and 150 m: one standing car and the cars it stops.
                Told by which car halted first (hivemind or regular) and what was ahead of that car. One jam is one
                thing going wrong, whether 2 cars or 40 stop in it, so jams are the steadier count of the two

Each run is its own process with PYTHONHASHSEED=0 (the layers iterate sets: runs differ otherwise) and writes
outputs/live-loop/merge-stops/<tag>/<arm>-n<cars>-p<share>-s<seed>.json; the table (a line a run, then a line an arm
over its seeds) is printed at the end and written to table.txt beside them. One seed is an example, not a result:
under release v8 thirty seeds counted 0 to 85 full stops each, most of them in a few jams, and ten seeds could not
rank two builds that thirty told apart. Use thirty seeds to compare builds, by their jams as well as their stops.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

OUT = ROOT / 'outputs' / 'live-loop' / 'merge-stops'
DT = .1
STOP_M_S, SLOW_M_S, MOVING_M_S, MEMORY_S = .3, 2.2, 4., 30.
HARD = (3., 4.5)
ZIPPER_M = 40.
QUEUE_M, QUEUE_M_S = 12., 2.                         # a car this near ahead and this slow: the stop was behind it
STRATEGIC, WANTS = 1 << 3, (1 << 1) | (1 << 2)       # SUMO lane-change state: for its route; wants left or right
PLACES = ('lane change', 'zipper', 'other')
JAM_S, JAM_M = 30., 150.                             # a stop this soon after and this near a jam's stops is in it
STACKS = {}                                          # --stack: name -> layers, beside the sweep's arms


class Stops:
    """The counts of one run. `add` once per 0.1 s step with every car's speed and lane; `place_of(car, lane)`,
    `ahead_of(car)` (the car within QUEUE_M ahead in its lane if that is under QUEUE_M_S, or None) and `xy_of(car)`
    (where it is, in metres) are asked only when a car comes to a stop."""

    def __init__(self, hive, place_of, ahead_of=None, xy_of=None):
        self.hive, self.place_of, self.ahead_of, self.xy_of = frozenset(hive), place_of, ahead_of, xy_of
        self.why, self._head = Counter(), {}         # _head: a standing car -> who the first car of its queue is
        self.jams = []                               # each: its stops' (t, x, y), and the first stop's who/why/edge
        self.stops, self.under5, self.stood_s, self.hard, self.km = Counter(), Counter(), Counter(), Counter(), Counter()
        self.edges = Counter()
        self._moving, self._standing, self._slow, self._speed, self._accel = {}, {}, set(), {}, {}

    def add(self, t, states, count=True):
        for car, st in states.items():
            speed = st['speed']
            who = 'hive' if car in self.hive else 'regular'
            accel = (speed - self._speed.get(car, speed)) / DT
            if count:
                self.km[who] += speed * DT / 1000.
                for limit in HARD:
                    if accel <= -limit < self._accel.get(car, 0.):
                        self.hard[f'{who}/{limit:g}'] += 1
            self._speed[car], self._accel[car] = speed, accel
            if speed > MOVING_M_S:
                self._moving[car] = t
                self._standing.pop(car, None)
                self._head.pop(car, None)
                self._slow.discard(car)
                continue
            if not count:
                continue
            recent = t - self._moving.get(car, -1e9) < MEMORY_S
            if speed < SLOW_M_S and car not in self._slow and recent:
                self._slow.add(car)
                self.under5[who] += 1
            if speed < STOP_M_S:
                if car not in self._standing and recent:
                    place = self._standing[car] = self.place_of(car, st['lane_id'])
                    self.stops[f'{place}/{who}'] += 1
                    self.edges[st['lane_id'].rpartition('_')[0]] += 1
                    why = None
                    if self.ahead_of is not None:
                        lead, head = self.ahead_of(car), who
                        if lead is not None:
                            first, seen = lead, {car, lead}        # along the queue to its first car
                            while True:
                                ahead = self.ahead_of(first)
                                if ahead is None or ahead in seen:
                                    break
                                seen.add(ahead)
                                first = ahead
                            # a first car that is itself standing in a queue whose head has driven off: that head
                            head = self._head.get(first) or ('hive' if first in self.hive else 'regular')
                        self._head[car] = head
                        why = ('road open' if lead is None else
                               f"behind {'hivemind' if head == 'hive' else 'regular'}")
                        self.why[f'{who}/{why}'] += 1
                    if self.xy_of is not None:
                        self._jam(t, self.xy_of(car), who, why, st['lane_id'].rpartition('_')[0])
                if car in self._standing:
                    self.stood_s[who] += DT

    def _jam(self, t, xy, who, why, edge):
        for jam in reversed(self.jams):
            if t - jam['at'][-1][0] > JAM_S:
                continue
            if any((xy[0] - x) ** 2 + (xy[1] - y) ** 2 <= JAM_M ** 2 for _t, x, y in jam['at']):
                jam['at'].append((t, xy[0], xy[1]))
                return
        self.jams.append(dict(at=[(t, xy[0], xy[1])], began=who, why=why, edge=edge))

    def result(self):
        jams = [dict(t=round(j['at'][0][0], 1), edge=j['edge'], stops=len(j['at']), began=j['began'], why=j['why'])
                for j in self.jams]
        return dict(stops=dict(self.stops), why=dict(self.why), jams=jams, under_5_mph=dict(self.under5),
                    stood_s={k: round(v, 1) for k, v in self.stood_s.items()}, hard_brakes=dict(self.hard),
                    km={k: round(v, 1) for k, v in self.km.items()}, stop_edges=dict(self.edges.most_common(8)))


def behaviour_of(arm):
    """The layers of a sweep arm without the AV type, as the live scene takes them ('none' for av-off); or of a
    `--stack`."""
    if arm in STACKS:
        return STACKS[arm]
    from experiments import sumo_sweep
    layers = (sumo_sweep.ARMS.get(arm) or '').split('+')
    if layers[0] != 'traffic.driver_traits:UniformAV':
        raise SystemExit(f'{arm}: not a sweep arm on the uniform AV type (av-off, av-hive, av-v7, av-v8, ...)')
    return '+'.join(layers[1:]) or 'none'


def one(arm, cars, share, seed, minutes, warmup, out):
    from traffic.live_sumo_hive import LiveSumoHive
    from traffic.sumo_zipper import approaches, merges_of
    scene = LiveSumoHive(out.with_suffix('.scene'), total=cars, seed=seed, share=share, behaviour=behaviour_of(arm),
                         links=False)
    try:
        env = scene.box.env
        vehicle = env.conn.vehicle
        zipper = set()
        for sources in merges_of(env.graph).values():
            zipper.update(lane for lane, (_branch, after) in approaches(env.graph, sources, ZIPPER_M).items()
                          if after < ZIPPER_M)

        def place_of(car, lane):
            if lane in zipper:
                return 'zipper'
            for side in (1, -1):
                try:
                    state = vehicle.getLaneChangeState(car, side)[0]
                except Exception:
                    continue
                if state & STRATEGIC and state & WANTS:
                    return 'lane change'
            return 'other'

        def ahead_of(car):
            try:
                lead = vehicle.getLeader(car, QUEUE_M + 5.)
                if lead and lead[0] and lead[1] < QUEUE_M and vehicle.getSpeed(lead[0]) < QUEUE_M_S:
                    return lead[0]
            except Exception:
                pass
            return None

        stops, started = Stops(scene.hive, place_of, ahead_of, vehicle.getPosition), time.time()
        for _ in range(int(round(minutes * 60. / DT))):
            states = scene.step()
            t = env.time - env.start_time
            stops.add(t, states, count=t >= warmup)
        layer_counts = {k: int(n) for k, n in (getattr(scene.layer, 'counts', None) or {}).items()
                        if isinstance(n, (int, float))}
        result = dict(arm=arm, cars=cars, share=share, seed=seed, minutes=minutes, warmup_s=warmup,
                      behaviour=scene.behaviour, hivemind_cars=len(scene.hive),
                      collisions=int(env.stats.get('collisions', 0)), teleports=int(env.stats.get('teleports', 0)),
                      missed_splits=scene.legs.stats.get('missed_splits'), layer_counts=layer_counts,
                      wall_s=round(time.time() - started), **stops.result())
    finally:
        scene.close()
    out.write_text(json.dumps(result, indent=1), encoding='utf-8')
    return result


def both(counts, prefix=''):
    return sum(n for key, n in counts.items() if key.startswith(prefix))


def table(results):
    head = (f"{'arm':20s} {'seed':>4s} | {'full stops':>10s} {'lane ch.':>8s} {'zipper':>6s} {'other':>5s} | "
            f"{'hive: road open':>15s} {'behind hive':>11s} {'behind reg.':>11s} | "
            f"{'<5 mph':>6s} {'stood s':>7s} | {'hard>3 hive':>11s} {'reg':>4s} {'>4.5 hive':>9s} | "
            f"{'km hive':>8s} {'km reg':>7s} | {'coll':>4s}")
    lines = [head, '-' * len(head)]
    for r in sorted(results, key=lambda r: (r['seed'], r['arm'])):
        s, hb, km, why = r['stops'], r['hard_brakes'], r['km'], r.get('why') or {}
        lines.append(
            f"{r['arm']:20s} {r['seed']:4d} | {both(s):10d} {both(s, 'lane change'):8d} {both(s, 'zipper'):6d} "
            f"{both(s, 'other'):5d} | {why.get('hive/road open', 0):15d} {why.get('hive/behind hivemind', 0):11d} "
            f"{why.get('hive/behind regular', 0):11d} | {both(r['under_5_mph']):6d} {both(r['stood_s']):7.0f} | "
            f"{hb.get('hive/3', 0):11d} {hb.get('regular/3', 0):4d} {hb.get('hive/4.5', 0):9d} | "
            f"{km.get('hive', 0.):8.0f} {km.get('regular', 0.):7.0f} | {r['collisions'] + r['teleports']:4d}")
    return '\n'.join(lines)


def totals(results):
    """A line an arm over its seeds: full stops, and the jams they came in (by which car halted first)."""
    head = (f"{'arm':20s} {'seeds':>5s} | {'full stops':>10s} {'hive: road open':>15s} | {'jams':>4s} "
            f"{'of 5+ stops':>11s} {'largest':>7s} | {'begun by hive':>13s} {'stops in them':>13s} | "
            f"{'by regular':>10s} {'stops in them':>13s}")
    lines = [head, '-' * len(head)]
    for arm in sorted({r['arm'] for r in results}):
        runs = [r for r in results if r['arm'] == arm]
        jams = [j for r in runs for j in r.get('jams') or ()]
        by = {who: [j['stops'] for j in jams if j['began'] == who] for who in ('hive', 'regular')}
        lines.append(
            f"{arm:20s} {len(runs):5d} | {sum(both(r['stops']) for r in runs):10d} "
            f"{sum((r.get('why') or {}).get('hive/road open', 0) for r in runs):15d} | {len(jams):4d} "
            f"{sum(1 for j in jams if j['stops'] >= 5):11d} {max((j['stops'] for j in jams), default=0):7d} | "
            f"{len(by['hive']):13d} {sum(by['hive']):13d} | {len(by['regular']):10d} {sum(by['regular']):13d}")
    return '\n'.join(lines)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--arms', nargs='+', default=['av-v7', 'av-v8'], help='sweep arms on the uniform AV type')
    p.add_argument('--stack', action='append', default=[], metavar='NAME=LAYERS',
                   help='a stack of layers that is not a sweep arm (module:Class+module:Class), run beside the arms')
    p.add_argument('--cars', type=int, default=600)
    p.add_argument('--share', type=float, default=50., help='percent of the cars that are hivemind')
    p.add_argument('--seeds', type=int, default=1, help='seeds 1..N')
    p.add_argument('--minutes', type=float, default=20.)
    p.add_argument('--warmup', type=float, default=120., help='seconds before counting starts')
    p.add_argument('--jobs', type=int, default=2, help='runs at once')
    p.add_argument('--tag', default='run')
    p.add_argument('--one', nargs=2, metavar=('ARM', 'SEED'), help=argparse.SUPPRESS)
    a = p.parse_args(argv)
    for entry in a.stack:
        name, _, layers = entry.partition('=')
        if not name or not layers:
            raise SystemExit(f'--stack {entry}: write NAME=module:Class+module:Class')
        STACKS[name] = layers
    folder = OUT / a.tag
    folder.mkdir(parents=True, exist_ok=True)

    def path(arm, seed):
        return folder / f'{arm}-n{a.cars:04d}-p{a.share:03.0f}-s{seed:02d}.json'

    if a.one:
        arm, seed = a.one[0], int(a.one[1])
        one(arm, a.cars, a.share, seed, a.minutes, a.warmup, path(arm, seed))
        return 0
    arms = list(a.arms) + [name for name in STACKS if name not in a.arms]
    for arm in arms:
        behaviour_of(arm)                                    # a wrong arm name fails before anything runs
    cells = [(arm, seed) for seed in range(1, a.seeds + 1) for arm in arms]
    stacks = [word for entry in a.stack for word in ('--stack', entry)]
    env = dict(os.environ, PYTHONHASHSEED='0')

    def run(cell):
        arm, seed = cell
        log = path(arm, seed).with_suffix('.log')
        with log.open('w', encoding='utf-8') as f:
            code = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), '--one', arm, str(seed), '--cars', str(a.cars),
                 '--share', str(a.share), '--minutes', str(a.minutes), '--warmup', str(a.warmup), '--tag', a.tag,
                 *stacks],
                cwd=ROOT, env=env, stdout=f, stderr=subprocess.STDOUT).returncode
        print(f"{arm} seed {seed}: {'done' if code == 0 else f'FAILED, see {log}'}", flush=True)
        return code

    print(f'{len(cells)} runs, {a.jobs} at a time -> {folder}', flush=True)
    with ThreadPoolExecutor(max(1, a.jobs)) as pool:
        codes = list(pool.map(run, cells))
    results = [json.loads(path(arm, seed).read_text(encoding='utf-8'))
               for (arm, seed), code in zip(cells, codes) if code == 0]
    text = table(results) + '\n\n' + totals(results)
    (folder / 'table.txt').write_text(text + '\n', encoding='utf-8')
    print(text)
    return 1 if any(codes) or any(r['collisions'] or r['teleports'] for r in results) else 0


if __name__ == '__main__':
    raise SystemExit(main())
