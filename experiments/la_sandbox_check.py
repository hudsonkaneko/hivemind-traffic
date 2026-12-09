"""The LA sandbox, checked: how fast the scene runs, how the traffic moves, and how every single car drove.

The user, December 9, 2026: "keep workign until we have around 2000 cars total running on the sandbox simulation.
make sure to do visual and statistical checks on performance as well as individual car performance."

One SUMO run of the sandbox (traffic/la_sandbox.py; kinematic, not physics) for some minutes of traffic. Written to
`--out`:

- `marks.jsonl`: one line per minute of traffic: the step's computing time (mean, 95th percentile, slowest, and
  how much of it is the driver's decisions, the environment's step, the helper processes and SUMO), the
  share of real time that is, the cars present and whether they are the cars of the start, contacts, teleports, the
  cars standing for over 30 s, mean speeds, hard braking;
- `cars.csv`: one line per car (CAR_FIELDS): what it is, how far and how fast it drove, how long it stood and
  where, its hard braking, lane changes, merges, time gaps, contacts, and for a policy car the steps at which the
  environment's guard changed its command (all, and those for safety) and at which its jerk was over 10 m/s^3;
- `summary.json`: the checks (CHECKS, fixed here before any run) with what each found, the spread of every
  per-car number for policy cars and for SUMO's, and the worst cars by each;
- `map-MM.png`: every car on the model at each minute, coloured by its speed, policy cars ringed;
- `charts.png`: the per-car numbers as histograms, policy cars against SUMO's;
- `worst.png`: the speed of the worst cars over the whole run.

A car "stands" under 0.5 m/s; "hard braking" is -4.5 m/s^2 or harder (the car log's limits, traffic/live_carlog.py).
A merge is a car leaving a lane that gives way (the lane graph's yield entries) into the lane it leads to.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

STOP_M_S = .5
HARD_BRAKE = -4.5
MPH = 2.2369362920544
MARK_STEPS = 600               # a minute of traffic
STAND_S = 30.
GAP_EVERY = 5                  # time gaps are read every this many steps
GAP_SPEED = 10.                # ...for cars at least this fast (22 mph)
MAIN_LIMIT = 26.               # a "main lane": its limit is the benchmark's 60 mph
# The checks, with their limits. Chosen before the first run at 2,000 cars; the limits on a single car's speed and
# on the step's time are choices, not standards.
CHECKS = dict(
    same_cars='the cars at every minute are the cars of the start, none added, none removed',
    no_contact='no two cars touched',
    no_teleport='SUMO moved no car by teleport',
    none_standing='no car had stood for over 30 s at any minute mark',
    every_car_moves='every car averaged 10 mph or more over the run',
    every_policy_car_decides='the driver decided for every policy car at every step',
    policy_no_slower='policy cars averaged no less than 5 mph under SUMO\'s cars',
)
CAR_FIELDS = ('car', 'who', 'driver_type', 'speed_draw', 'distance_m', 'mean_mph', 'cruise_mph', 'stood_s',
              'longest_stand_s', 'longest_stand_lane', 'longest_stand_t', 'stands', 'hard_brake_steps',
              'hard_brake_events', 'lane_changes', 'merges', 'merge_mph', 'slowest_merge_mph', 'ways',
              'gap_samples', 'median_gap_s', 'least_gap_s', 'gaps_under_half_s', 'contacts', 'guard_steps',
              'safety_guard_steps', 'jerk_over_10')


def runs(flags):
    """[(start, length)] of the runs of True in a 1-D boolean array."""
    import numpy as np
    padded = np.concatenate(([False], np.asarray(flags, bool), [False]))
    edges = np.flatnonzero(padded[1:] != padded[:-1])
    return [(int(a), int(b - a)) for a, b in zip(edges[::2], edges[1::2])]


def percentiles(values, points=(5, 25, 50, 75, 95)):
    import numpy as np
    values = [v for v in values if v is not None and not (isinstance(v, float) and math.isnan(v))]
    if not values:
        return None
    return dict(n=len(values), mean=round(float(np.mean(values)), 2), least=round(float(np.min(values)), 2),
                most=round(float(np.max(values)), 2),
                **{f'p{p}': round(float(np.percentile(values, p)), 2) for p in points})


def car_rows(ids, ours, speed, accel, lane, tables, extra, step_s=.1):
    """The per-car lines from the run's arrays ([step, car] speed, acceleration and lane number) and the lane
    tables (`tables`: edge number, whether a lane gives way, whether it is a main lane, the lane names)."""
    import numpy as np
    edge_of, gives_way, main, names = tables['edge'], tables['gives_way'], tables['main'], tables['names']
    rows = []
    for j, car in enumerate(ids):
        v, a, l = speed[:, j], accel[:, j], lane[:, j]
        stand = runs(v < STOP_M_S)
        longest = max(stand, key=lambda r: r[1], default=None)
        hard = runs(a <= HARD_BRAKE + 1e-6)
        on_road = l >= 0                                           # a junction lane is -1
        seq = l[on_road]
        seq_v = v[on_road]
        change = np.flatnonzero(seq[1:] != seq[:-1])
        before, after = seq[change], seq[change + 1]
        same_way = edge_of[before] == edge_of[after]
        merged = gives_way[before] & ~same_way
        merge_v = seq_v[change + 1][merged] * MPH
        cruise = v[on_road & (l >= 0) & main[np.where(l >= 0, l, 0)]]
        gaps = extra['gaps'].get(car, ())
        row = dict(car=car, who='policy' if car in ours else 'sumo', distance_m=round(float(extra['distance'][car]), 1),
                   mean_mph=round(float(v.mean()) * MPH, 2),
                   cruise_mph=round(float(np.percentile(cruise, 90)) * MPH, 2) if len(cruise) >= 50 else None,
                   stood_s=round(float((v < STOP_M_S).sum()) * step_s, 1),
                   longest_stand_s=round(longest[1] * step_s, 1) if longest else 0.,
                   longest_stand_lane=extra['lane_at'](j, longest[0]) if longest else None,
                   longest_stand_t=round(longest[0] * step_s, 1) if longest else None, stands=len(stand),
                   hard_brake_steps=int((a <= HARD_BRAKE + 1e-6).sum()), hard_brake_events=len(hard),
                   lane_changes=int(same_way.sum()), merges=int(merged.sum()),
                   merge_mph=round(float(merge_v.mean()), 2) if len(merge_v) else None,
                   slowest_merge_mph=round(float(merge_v.min()), 2) if len(merge_v) else None,
                   ways=int(len(set(edge_of[seq].tolist()))), gap_samples=len(gaps),
                   median_gap_s=round(float(np.median(gaps)), 2) if len(gaps) else None,
                   least_gap_s=round(float(min(gaps)), 2) if len(gaps) else None,
                   gaps_under_half_s=int(sum(1 for g in gaps if g < .5)), contacts=extra['contacts'].get(car, 0))
        row.update(extra['drivers'].get(car, dict(driver_type='controlled', speed_draw=None)))
        policy = extra['policy'].get(car)
        if policy is not None:
            row.update(guard_steps=int(policy['override']), safety_guard_steps=int(policy['safety']),
                       jerk_over_10=int((np.abs(np.diff(a)) / step_s > 10.).sum()))
        rows.append(row)
    return rows


def judge(marks, rows, decisions, steps):
    """CHECKS, each with whether it holds and what was found."""
    policy = [r for r in rows if r['who'] == 'policy']
    sumo = [r for r in rows if r['who'] == 'sumo']
    mean = lambda values: sum(values) / max(len(values), 1)
    slow = sorted((r['mean_mph'], r['car']) for r in rows if r['mean_mph'] < 10.)
    found = dict(
        same_cars=(all(m['same_cars'] and not m['added'] and not m['removed'] for m in marks),
                   f"{marks[-1]['cars']} cars at the end"),
        no_contact=(marks[-1]['contacts'] == 0, f"{marks[-1]['contacts']} colliding car-steps"),
        no_teleport=(marks[-1]['teleports'] == 0, f"{marks[-1]['teleports']} teleports"),
        none_standing=(all(m['standing_over_30s'] == 0 for m in marks),
                       f"most at a mark: {max(m['standing_over_30s'] for m in marks)}; longest stand of any car "
                       f"{max(r['longest_stand_s'] for r in rows)} s"),
        every_car_moves=(not slow, f"{len(slow)} cars under 10 mph; slowest {min(r['mean_mph'] for r in rows)} mph"),
        every_policy_car_decides=(decisions == len(policy) * steps, f'{decisions} of {len(policy) * steps} decisions'),
        # with every car the policy's, or none, there is nothing to compare
        policy_no_slower=(not sumo or not policy
                          or mean([r['mean_mph'] for r in policy]) >= mean([r['mean_mph'] for r in sumo]) - 5.,
                          'one kind of car only' if not sumo or not policy else
                          f"policy {mean([r['mean_mph'] for r in policy]):.1f} mph, "
                          f"SUMO {mean([r['mean_mph'] for r in sumo]):.1f} mph"),
    )
    return {name: dict(check=CHECKS[name], holds=bool(ok), found=text) for name, (ok, text) in found.items()}


def summarize(rows, worst=8):
    spread, bad = {}, {}
    numbers = [f for f in CAR_FIELDS if f not in ('car', 'who', 'driver_type', 'longest_stand_lane')]
    for who in ('policy', 'sumo'):
        mine = [r for r in rows if r['who'] == who]
        spread[who] = {f: percentiles([r.get(f) for r in mine]) for f in numbers}
    order = dict(mean_mph=False, longest_stand_s=True, stood_s=True, hard_brake_events=True, least_gap_s=False,
                 slowest_merge_mph=False, guard_steps=True, jerk_over_10=True, distance_m=False)
    for field, most in order.items():
        have = [r for r in rows if r.get(field) is not None]
        have.sort(key=lambda r: r[field], reverse=most)
        bad[field] = [{k: r.get(k) for k in ('car', 'who', field, 'mean_mph', 'longest_stand_s', 'longest_stand_lane',
                                              'driver_type')} for r in have[:worst]]
    return spread, bad


class _Clock:
    """The time spent inside one method of one object, for the step's breakdown."""

    def __init__(self, owner, name):
        self.seconds, self._call = 0., getattr(owner, name)
        setattr(owner, name, self)

    def __call__(self, *args, **kwargs):
        started = time.perf_counter()
        try:
            return self._call(*args, **kwargs)
        finally:
            self.seconds += time.perf_counter() - started


def check(out, total=2000, ours=80, seed=1, minutes=10., workers=None, drivers='default', pictures=True, log=None,
          routes='balanced'):
    import numpy as np
    import traffic.la_sandbox as M
    if log is None:
        log = lambda text: print(text, flush=True)
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    steps = int(round(minutes * MARK_STEPS))
    t0 = time.time()
    scene = M.Sandbox(out / 'scene', total=total, ours=ours, seed=seed, workers=workers,
                      routes=routes, **({} if drivers == 'default' else dict(drivers=drivers)))
    env, api = scene.env, scene.env.conn.vehicle
    built = time.time() - t0
    ids = sorted(env.states)
    column = {car: j for j, car in enumerate(ids)}
    policy_cars = set(env.agents)
    start = set(api.getIDList())
    log(f'built in {built:.1f} s: {scene.placed}')
    graph = env.graph
    names = sorted(name for name, lane in graph.lanes.items() if not lane['internal'])
    number = {name: k for k, name in enumerate(names)}
    edges = sorted({graph.lanes[name]['edge'] for name in names})
    edge_number = {edge: k for k, edge in enumerate(edges)}
    tables = dict(names=names, edge=np.array([edge_number[graph.lanes[name]['edge']] for name in names]),
                  gives_way=np.array([name in graph.yield_entries for name in names]),
                  main=np.array([graph.speed_limits[name] > MAIN_LIMIT for name in names]))
    speed = np.zeros((steps, len(ids)), np.float32)
    accel = np.zeros((steps, len(ids)), np.float32)
    lane = np.full((steps, len(ids)), -1, np.int16)
    first = {car: s['distance'] for car, s in env.states.items()}
    gaps, contacts, pairs, events = {}, {}, set(), []
    policy = {car: dict(steps=0, override=0, safety=0) for car in policy_cars}
    stand_since, step_s, marks, decisions = {}, [], [], 0
    # where a step's time goes: the driver's decisions, the environment's step (SUMO's step and the helper
    # processes' work are inside it), and of that the helpers and SUMO
    clocks = dict(decide=_Clock(scene.driver, 'decide'), env=_Clock(env, 'step'),
                  sumo=_Clock(env.conn, 'simulationStep'))
    if env.helpers is not None:
        clocks['helpers'] = _Clock(env.helpers, 'fill')
    spent = {name: 0. for name in clocks}
    places = []
    for i in range(steps):
        tick = time.perf_counter()
        scene.step()
        step_s.append(time.perf_counter() - tick)
        states = env.states
        for car, s in states.items():
            j = column.get(car)
            if j is None:
                continue
            speed[i, j], accel[i, j] = s['speed'], s['acceleration']
            lane[i, j] = number.get(s['lane_id'], -1)
            if s['speed'] < STOP_M_S:
                stand_since.setdefault(car, env.time)
            else:
                stand_since.pop(car, None)
        for car, info in (scene.last_infos or {}).items():
            row = policy.get(car)
            if row is not None and isinstance(info, dict):
                causes = info.get('override_causes') or ()
                row['steps'] += 1
                row['override'] += bool(info.get('override'))
                row['safety'] += bool(info.get('override')) and any(c != 'comfort_rate_limit' for c in causes)
        if i % GAP_EVERY == 0:
            for car, s in states.items():
                if s['speed'] >= GAP_SPEED:
                    lead = api.getLeader(car, 100.)
                    if lead and lead[0]:
                        gaps.setdefault(car, []).append((lead[1] + 2.5) / s['speed'])
        if getattr(env, 'collisions', None):
            for car in env.collisions:
                contacts[car] = contacts.get(car, 0) + 1
            for c in env.conn.simulation.getCollisions():
                if (c.collider, c.victim) not in pairs:
                    pairs.add((c.collider, c.victim))
                    events.append(dict(t=round(env.time, 1), collider=c.collider, victim=c.victim, kind=c.type,
                                       lane=c.lane, collider_mph=round(c.colliderSpeed * MPH, 1),
                                       victim_mph=round(c.victimSpeed * MPH, 1)))
                    log(f'  contact {events[-1]}')
        if (i + 1) % MARK_STEPS == 0 or i + 1 == steps:
            present = set(api.getIDList())
            recent = np.array(step_s[-MARK_STEPS:])
            standing = {car: round(env.time - since, 1) for car, since in stand_since.items()
                        if env.time - since > STAND_S}
            mine = [states[c]['speed'] for c in policy_cars if c in states]
            theirs = [s['speed'] for c, s in states.items() if c not in policy_cars]
            block = slice(max(0, i + 1 - MARK_STEPS), i + 1)
            mark = dict(minute=round((i + 1) / MARK_STEPS, 2), step_ms=round(float(recent.mean()) * 1000, 1),
                        step_ms_p95=round(float(np.percentile(recent, 95)) * 1000, 1),
                        step_ms_slowest=round(float(recent.max()) * 1000, 1),
                        of_real_time=round(.1 / float(recent.mean()), 2), cars=len(present),
                        same_cars=present == start, added=int(env._loop.get('added', 0)),
                        removed=int(env._loop.get('removed', 0)),
                        contacts=int(scene.health.get('collisions', 0)), teleports=int(scene.health.get('teleports', 0)),
                        standing_over_30s=len(standing),
                        standing_policy=sum(1 for c in standing if c in policy_cars),
                        policy_mph=round(sum(mine) / max(len(mine), 1) * MPH, 1),
                        sumo_mph=round(sum(theirs) / max(len(theirs), 1) * MPH, 1),
                        minute_mean_mph=round(float(speed[block].mean()) * MPH, 1),
                        hard_brake_steps=int((accel[block] <= HARD_BRAKE + 1e-6).sum()),
                        standing=sorted(((t, c, states[c]['lane_id']) for c, t in standing.items()), reverse=True)[:8])
            for name, clock in clocks.items():
                mark[f'{name}_ms'] = round((clock.seconds - spent[name]) / len(recent) * 1000., 1)
                spent[name] = clock.seconds
            mark['by_lane'] = int(env._loop.get('by_lane', 0))
            mark['guarded'] = int(env._loop.get('guarded', 0))
            marks.append(mark)
            places.append((mark['minute'], {c: (s['x'], s['y'], s['speed']) for c, s in states.items()}))
            log(json.dumps({k: v for k, v in mark.items() if k != 'standing'}))
            if standing:
                log(f"  standing: {mark['standing']}")
        decisions = int(scene.health.get('decisions', 0))
    final = env.states
    names_of = lambda j, i: (names[lane[i, j]] if lane[i, j] >= 0 else final.get(ids[j], {}).get('lane_id'))
    drivers_of = {r['vehicle_id']: dict(driver_type=r['driver_profile'], speed_draw=r.get('driver', {}).get('draw'))
                  for r in env.sandbox_rows if not r['controlled']}
    extra = dict(distance={car: final[car]['distance'] - first[car] if car in final else float('nan') for car in ids},
                 gaps=gaps, contacts=contacts, drivers=drivers_of, policy=policy, lane_at=names_of)
    rows = car_rows(ids, policy_cars, speed, accel, lane, tables, extra)
    checks = judge(marks, rows, decisions, steps)
    spread, bad = summarize(rows)
    all_steps = np.array(step_s)
    summary = dict(schema='la_sandbox_check_v01', kind='SUMO, kinematic', total=len(ids), policy=len(policy_cars),
                   seed=seed, minutes=minutes, steps=steps, built_s=round(built, 1),
                   sumo_drivers=scene.health.get('sumo_drivers'), sumo_routes=scene.health.get('sumo_routes'),
                   driver=scene.driver_name,
                   step_ms=percentiles(all_steps * 1000., (50, 95, 99)),
                   of_real_time=round(.1 / float(all_steps.mean()), 2),
                   helpers_ms=scene.health.get('helpers_ms'), checks=checks,
                   holds=all(c['holds'] for c in checks.values()), contacts=events, per_car=spread, worst=bad,
                   marks=marks)
    with open(out / 'marks.jsonl', 'w', encoding='utf-8') as f:
        for mark in marks:
            f.write(json.dumps(mark) + '\n')
    with open(out / 'cars.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, CAR_FIELDS)
        writer.writeheader()
        writer.writerows([{k: r.get(k) for k in CAR_FIELDS} for r in rows])
    (out / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    np.savez_compressed(out / 'traces.npz', speed=speed, accel=accel, lane=lane, ids=np.array(ids),
                        lanes=np.array(names))
    if pictures:
        from experiments import la_sandbox_pictures as P
        shapes = {name: env.conn.lane.getShape(name) for name in names}
        P.maps(out, places, shapes, policy_cars)
        P.charts(out / 'charts.png', rows, summary)
        P.worst(out / 'worst.png', rows, speed, ids, summary)
    scene.close()
    for name, c in checks.items():
        log(f"{'holds' if c['holds'] else 'FAILS'}  {c['check']}: {c['found']}")
    log(f"step {summary['step_ms']} ms, {summary['of_real_time']} of real time")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--out', required=True)
    parser.add_argument('--total', type=int, default=2000)
    parser.add_argument('--ours', type=int, default=80)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--minutes', type=float, default=10.)
    parser.add_argument('--workers', type=int, default=None)
    parser.add_argument('--plain-drivers', action='store_true', help="SUMO's three driver types, every car of a type alike")
    parser.add_argument('--no-pictures', action='store_true')
    parser.add_argument('--drivers', default=None,
                        help='JSON of SUMO driver settings to try in place of the scene\'s own, e.g. {"tau": [0.55, 0.95]}')
    parser.add_argument('--close', default=None,
                        help="how policy cars follow each other: a name of traffic/la_sandbox.CLOSE_FOLLOWING")
    parser.add_argument('--even-routes', action='store_true',
                        help="SUMO's cars pick their next way with equal odds and start evenly spread")
    args = parser.parse_args()
    drivers = None if args.plain_drivers else 'default'
    if args.drivers:
        import traffic.la_sandbox as M
        changed = {key: tuple(value) if isinstance(value, list) else value for key, value in json.loads(args.drivers).items()}
        drivers = dict(M.DRIVERS, name=f"{M.DRIVERS['name']}+{'+'.join(sorted(changed))}", **changed)
    if args.close:
        import traffic.la_sandbox as M
        if args.close not in M.CLOSE_FOLLOWING:
            parser.error(f'--close is one of {sorted(M.CLOSE_FOLLOWING)}')
        M.Sandbox.close_following = args.close
    summary = check(args.out, args.total, args.ours, args.seed, args.minutes, args.workers,
                    drivers, not args.no_pictures,
                    routes='even' if args.even_routes else 'balanced')
    return 0 if summary['holds'] else 1


if __name__ == '__main__':
    sys.exit(main())
