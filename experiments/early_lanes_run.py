"""Early lane planning on the SUMO base: one arm of a paired run, and the paired comparison.

    python experiments/early_lanes_run.py run --arm lanes --total 600 --share 80 --seed 1 --minutes 10 --out outputs/early-lanes/...
    python experiments/early_lanes_run.py compare BASE_DIR RUN_DIR [RUN_DIR ...]

An arm is experiments/goal_legs_run.py (`--driver sumo`: every car is one of SUMO's drivers, the hivemind share has
seeded goal sequences) with one behaviour layer, plus a meter on every car. Arms with the same seed, total and share
have the same cars, the same hivemind cars and the same goal sequences, so they compare car by car.

Arms: off (plain SUMO to the goals), null (the noise check: one car nudged once, traffic.intent_coop.NullNudge),
eager (SUMO's own lcStrategic 4, goal_legs_run's plumbing check: SUMO's route changes start 4x earlier but still slow
down to find a gap), solo / lanes / no-vacate / no-hold (traffic/sumo_lanes.py), ahead (sumo_hive.IntentAhead: first
comfortable hole + helpers), lanes-helped (the planner + IntentAhead's helpers).

The meter (meter.json), after the warm-up, per car: fuel (SUMO's own, vehicle.getFuelConsumption, mg/s, as
documentation/fuel-matched-v01.md), metres, steps, car-steps braking harder than 3 m/s^2 and with jerk over
10 m/s^3 (documentation/sumo-base-plan-v01.md's bar). This is a stand-in until the sweep-scoring thread's scorer is
on this branch; it measures the same things.

`compare` reads run.json, legs.csv and meter.json. Missed splits are counted on legs that STARTED after the warm-up
and per completed such leg (a run with --warmup 0 counts start-up artefacts; an early-acting layer also shows more
lane changes inside a short window: both from the policy-driver version's measurement notes).
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

ARMS = dict(
    off='none',
    null='traffic.intent_coop:NullNudge',
    eager='sumo-eager',
    solo='traffic.sumo_lanes:EarlyLanesSolo',
    lanes='traffic.sumo_lanes:EarlyLanes',
    **{'no-vacate': 'traffic.sumo_lanes:EarlyLanesNoVacate', 'no-hold': 'traffic.sumo_lanes:EarlyLanesNoHold',
       'lanes-1km': 'traffic.sumo_lanes:EarlyLanes1km', 'lanes-3km': 'traffic.sumo_lanes:EarlyLanes3km',
       'solo-no-hold': 'traffic.sumo_lanes:EarlyLanesSoloNoHold',
       'hold-only': 'traffic.sumo_lanes:EarlyLanesHoldOnly',
       'no-cap': 'traffic.sumo_lanes:EarlyLanesNoCap', 'solo-1km': 'traffic.sumo_lanes:EarlyLanesSolo1km',
       'solo-3km': 'traffic.sumo_lanes:EarlyLanesSolo3km', 'ahead-silent': 'traffic.sumo_hive:IntentAheadSilent',
       'ahead': 'traffic.sumo_hive:IntentAhead', 'lanes-helped': 'traffic.sumo_lanes:EarlyLanesHelped'})
HARD_BRAKE, JERK, DT = -3., 10., .1
RHO = 742.   # g per litre, petrol


class Meter:
    """Every car, every step after the warm-up."""

    def __init__(self, env, legs, warmup_s):
        self.env, self.legs, self.warmup_s = env, legs, warmup_s
        self.v = env.conn.vehicle
        self.cars, self.last = {}, {}

    def tick(self):
        env = self.env
        measured = env.time - env.start_time > self.warmup_s
        fuel = self.v.getFuelConsumption
        for car, st in env.states.items():
            a = st['acceleration']
            prev = self.last.get(car)
            self.last[car] = a
            if not measured:
                continue
            c = self.cars.get(car)
            if c is None:
                c = self.cars[car] = dict(fuel_mg=0., m=0., steps=0, hard=0, jerk=0)
            c['fuel_mg'] += fuel(car) * DT
            c['m'] += st['speed'] * DT
            c['steps'] += 1
            c['hard'] += a < HARD_BRAKE
            c['jerk'] += prev is not None and abs(a - prev) / DT > JERK

    def write(self, out):
        hive = set(self.legs.hive)
        rows = {car: dict(c, kind='hivemind' if car in hive else 'regular') for car, c in self.cars.items()}
        (Path(out) / 'meter.json').write_text(json.dumps(rows), encoding='utf-8')


class Metered:
    def __init__(self, layer, meter):
        self.layer, self.meter = layer, meter

    def tick(self):
        if self.layer is not None:
            self.layer.tick()
        self.meter.tick()


def run(arm, total, share, seed, minutes, warmup, out):
    from experiments import goal_legs_run as R
    made = {}
    build = R.behaviour_for

    def behaviour_for(name, env, legs, seed_):
        made['layer'] = build(name, env, legs, seed_)
        made['meter'] = Meter(env, legs, warmup)
        return Metered(made['layer'], made['meter'])

    R.behaviour_for = behaviour_for
    try:
        summary = R.run(share, seed, total, minutes, warmup, out, ARMS[arm])
    finally:
        R.behaviour_for = build
    made['meter'].write(out)
    layer = made['layer']
    plan = getattr(layer, 'plan', None)
    if plan is not None:
        plan.write()
    if hasattr(layer, 'write'):
        layer.write()
    return summary


# ------------------------------------------------------------------------------------------------------ comparison
def _legs(folder, warmup):
    after = [r for r in csv.DictReader(open(Path(folder) / 'legs.csv', encoding='utf-8'))
             if float(r['start_t']) > warmup]
    done = [r for r in after if r['status'] == 'arrived']
    return dict(started=len(after), completed=len(done), missed=sum(int(r['missed_splits']) for r in after),
                legs_with_miss=sum(int(r['missed_splits']) > 0 for r in after),
                lane_changes_per_completed=round(sum(int(r['lane_changes']) for r in done) / max(len(done), 1), 2),
                delay_s_per_completed=round(sum(float(r['delay_s']) for r in done) / max(len(done), 1), 2),
                done={(r['car'], r['leg']): float(r['travel_s']) for r in done})


def _fleet(rows, cars):
    R = [rows[c] for c in cars if c in rows and rows[c]['m'] > 50.]
    f, m, n = sum(r['fuel_mg'] for r in R), sum(r['m'] for r in R), max(sum(r['steps'] for r in R), 1)
    if not R:
        return None
    return dict(cars=len(R), L_100km=round(f / 1000. / RHO / (m / 1000.) * 100., 3),
                mph=round(m / (n * DT) * 2.23694, 2), hard_per_car_hour=round(sum(r['hard'] for r in R) / (n * DT / 3600.), 1),
                jerk_per_car_hour=round(sum(r['jerk'] for r in R) / (n * DT / 3600.), 1))


def summarise(folder):
    folder = Path(folder)
    run_ = json.loads((folder / 'run.json').read_text(encoding='utf-8'))
    rows = json.loads((folder / 'meter.json').read_text(encoding='utf-8'))
    legs = _legs(folder, run_['warmup_s'])
    out = dict(folder=str(folder), behaviour=run_['behaviour'], total=run_['total'], share=run_['share'], seed=run_['seed'],
               minutes=run_['minutes'], collisions=run_['sumo_collisions_total'], teleports=run_['sumo_teleports'],
               ms_per_step=run_['ms_per_step'], legs={k: v for k, v in legs.items() if k != 'done'},
               missed_per_100_completed=round(100. * legs['missed'] / max(legs['completed'], 1), 2),
               hivemind=_fleet(rows, [c for c, r in rows.items() if r['kind'] == 'hivemind']),
               regular=_fleet(rows, [c for c, r in rows.items() if r['kind'] == 'regular']))
    plan = folder / 'early_lanes.json'
    if plan.exists():
        out['plan'] = json.loads(plan.read_text(encoding='utf-8'))['stats']
    return out, legs['done']


def compare(base, others):
    b, b_done = summarise(base)
    out = dict(base=b, runs=[])
    for folder in others:
        r, done = summarise(folder)
        both = sorted(set(done) & set(b_done))            # the same car's same goal, finished in both arms
        if both:
            tb, tr = sum(b_done[k] for k in both), sum(done[k] for k in both)
            r['matched_legs'] = dict(legs=len(both), travel_s_base=round(tb / len(both), 2),
                                     travel_s_run=round(tr / len(both), 2), change_pct=round(100. * (tr - tb) / tb, 2))
        for kind in ('hivemind', 'regular'):
            if r[kind] and b[kind]:
                r[kind]['vs_base_pct'] = {k: round(100. * (r[kind][k] - b[kind][k]) / b[kind][k], 2) if b[kind][k] else None
                                          for k in ('L_100km', 'mph', 'hard_per_car_hour', 'jerk_per_car_hour')}
        out['runs'].append(r)
    return out


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='what', required=True)
    r = sub.add_parser('run')
    r.add_argument('--arm', choices=sorted(ARMS), required=True)
    r.add_argument('--total', type=int, default=600)
    r.add_argument('--share', type=float, default=80.)
    r.add_argument('--seed', type=int, default=1)
    r.add_argument('--minutes', type=float, default=10., help='measured minutes after the warm-up')
    r.add_argument('--warmup', type=float, default=120., help='seconds (60 or more: see the module text)')
    r.add_argument('--out', required=True)
    c = sub.add_parser('compare')
    c.add_argument('base')
    c.add_argument('runs', nargs='+')
    a = ap.parse_args()
    if a.what == 'run':
        s = run(a.arm, a.total, a.share, a.seed, a.minutes, a.warmup, a.out)
        print(json.dumps({k: v for k, v in s.items() if not isinstance(v, (list, dict))}, indent=1))
    else:
        print(json.dumps(compare(a.base, a.runs), indent=1))


if __name__ == '__main__':
    main()
