"""RL picker test, Stage 0: is there headroom in the rule driver's choices? (No training.)

The user, December 10, 2026: "ok test it. create a new branch for this run" (a small RL picker that chooses among the
rule driver's own decisions while the rule controller drives; thread "Test RL decision layer over imitation driver").
Before anything is trained this asks the question the hive-mind MAPPO (documentation/hivemind-mappo-analysis-v01.md)
never asked first: when one car of ours makes a different choice than the rules, does the outcome ever get better?
If almost never, no picker can beat the rules and Stage 1 is not worth its cost.

The scene is the live LA corridor (traffic/la_live.LaPolicyLoop's corridor part only, driver
traffic/live_loop.ZIPPER_DRIVER = rule:hivemind-v20-ramp). The background run of LaPolicyLoop is left out: it never
exchanges cars with the corridor (la_live's own note), so the corridor's SUMO run is the same without it. Each
corridor's car count is LaPolicyLoop's own (`corridor_cars`), read once and cached.

A trial changes exactly one choice of one ramp car of ours, from a chosen moment on: the gap it merges into is
forced one gap later (`+1`: in behind the rule's rear car) or one earlier (`-1`: in ahead of the rule's front car)
for the rest of that pass, where that gap is still a window the planner considers; elsewhere the rule's planning is
untouched. SUMO is deterministic, so the trial against the rule run on the same seed differs only through that
choice. `check` runs the rule twice to show the runs are identical.

Commands:
  python -m experiments.picker_probe base --corridor pasadena --seed 930 [--seconds 180]
  python -m experiments.picker_probe trial --corridor pasadena --seed 930 --car agent_3 --at 52.1 --shift 1
  python -m experiments.picker_probe batch JOBS.json --workers 4
  python -m experiments.picker_probe summary OUTDIR
Outputs go to outputs/picker-probe/ (not in Git).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/picker-probe'
WARM_UP_S = 30.
HARD_M_S2 = -3.
SHARE_CACHE = OUT / 'corridor-cars.json'


def _env():
    os.chdir(ROOT)
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    if 'SUMO_HOME' not in os.environ:
        import sumo
        os.environ['SUMO_HOME'] = sumo.SUMO_HOME
        os.environ['PATH'] = str(Path(sumo.SUMO_HOME) / 'bin') + os.pathsep + os.environ['PATH']


def corridor_cars(corridor, total, ours):
    """LaPolicyLoop's corridor car count for `total` cars in the whole scene (cached per corridor and total)."""
    OUT.mkdir(parents=True, exist_ok=True)
    cache = json.loads(SHARE_CACHE.read_text()) if SHARE_CACHE.exists() else {}
    key = f'{corridor}:{total}:{ours}'
    if key not in cache:
        from traffic import la_live
        scene = la_live.LaPolicyLoop(OUT / 'share' / corridor, total=total, ours=ours, seed=1, corridor=corridor)
        cache[key] = int(scene.health['corridor_cars'])
        scene.close()
        SHARE_CACHE.write_text(json.dumps(cache, indent=1))
    return cache[key]


def geometry(network_path):
    """The live_merge_check constants for this corridor's network (they hold Adams' by default). Every corridor uses
    the same lane ids (la_live.CORRIDORS' note); only the lengths differ."""
    import sumolib
    net = sumolib.net.readNet(str(ROOT / network_path), withInternal=True)
    lane = lambda i: net.getLane(i).getLength()
    after, at = {}, 0.
    for e in ('sb2', 'sb3', 'sb4', 'sb5'):
        after[e] = round(at, 1)
        at += net.getEdge(e).getLength()
    return dict(RAMP_M=lane('mlk_on_0'), JUNCTION_M=lane(':n1_0_0') if _has(net, ':n1_0_0') else lane(':n1_0'),
                MAIN_M=lane('sb1_0'), AFTER=after)


def _has(net, lane_id):
    try:
        net.getLane(lane_id)
        return True
    except Exception:
        return False


class Forcing:
    """One trial: from `at` seconds, ramp car `car`'s merge gap is forced `shift` gaps later (+1) or earlier (-1)
    than the rule's choice at that moment, for the rest of its pass, wherever that gap is still a candidate."""

    def __init__(self, car, at, shift):
        self.car, self.at, self.shift = car, float(at), int(shift)
        self.target = self.rule_slot = None
        self.active = False
        self.applied = self.fallbacks = 0
        self.done = False

    def install(self, R, driver):
        original_slots, original_plan = R.slots, type(driver)._plan
        me = self

        def slots(stream, length, s=R.RAMP):
            out = original_slots(stream, length, s)
            if me.active and me.target is not None:
                kept = [w for w in out if (w[0], w[1]) == me.target]
                if kept:
                    me.applied += 1
                    return kept
                me.fallbacks += 1
            return out

        def _plan(this, env, agent, state, lane, distance, line=None):
            if agent != me.car or me.done or env.time < me.at - 1e-9:
                return original_plan(this, env, agent, state, lane, distance, line)
            if me.target is None:
                plan, stream = original_plan(this, env, agent, state, lane, distance, line)
                if plan is None:
                    return plan, stream
                me.rule_slot = tuple(plan['slot'])
                me.target = _shifted(me.rule_slot, [item[3] for item in stream], me.shift)
                me.started = round(env.time, 2)
                if me.target is None:
                    me.done = True
                    return plan, stream
            me.active = True
            try:
                return original_plan(this, env, agent, state, lane, distance, line)
            finally:
                me.active = False

        R.slots = slots
        type(driver)._plan = _plan

    def watch(self, env):
        """The pass is over once the car has left the ramp and its junction after the forcing began."""
        if self.target is not None and not self.done:
            st = env.states.get(self.car)
            if st is None or not (st['lane_id'].startswith('mlk_on') or st['lane_id'].startswith(':n1_0')):
                self.done = True

    def record(self):
        return dict(car=self.car, at=self.at, shift=self.shift, rule_slot=self.rule_slot, target=self.target,
                    started=getattr(self, 'started', None), applied=self.applied, fallbacks=self.fallbacks)


def _shifted(slot, order, shift):
    """The gap `shift` places later (+) or earlier (-) than `slot` in the stream `order` (ids, earliest first).
    A slot is (front, rear); None for the open front or end. None when no such gap exists."""
    front, rear = slot
    gaps = [(None if i == 0 else order[i - 1], order[i] if i < len(order) else None) for i in range(len(order) + 1)]
    if (front, rear) not in gaps:
        return None
    k = gaps.index((front, rear)) + shift
    return gaps[k] if 0 <= k < len(gaps) else None


def run(corridor='pasadena', seed=1, seconds=180., total=1500, ours=24, name=None, force=None, out=None, gap_s=None):
    _env()
    from experiments import live_merge_check as C, live_slowdowns as S
    from traffic import la_live, live_loop, ramp_driver as R
    started = time.perf_counter()
    cid, row, _ = la_live.CORRIDORS[corridor]
    network = la_live.merge_network(ROOT, cid, la_live.LaPolicyLoop.merge_node)
    n_cars = corridor_cars(corridor, total, ours)
    folder = Path(out or OUT) / (name or f'{corridor}-s{seed}')
    folder.mkdir(parents=True, exist_ok=True)
    for k, v in geometry(network[0]).items():
        setattr(C, k, v)
    scene = live_loop.LiveLoop(folder / 'run', total=n_cars, ours=ours, seed=seed, row=row, backend='libsumo',
                               network=network, entries_from=cid)
    driver = scene.driver
    if gap_s is not None:      # the hive-mind gap table between our cars that hear each other (la_sandbox's 'gap06')
        driver.hive = dict(driver.hive, gaps=dict(enabled=True, join_slow_m_s=2., short_gap_s=float(gap_s)))
    if force is not None:
        force.install(R, driver)
    rows, hard_ours, hard_sumo = [], 0, 0
    try:
        for _ in range(int(seconds * 10)):
            scene.step()
            env = scene.env
            if force is not None:
                force.watch(env)
                if force.done and force.target is None:
                    break                             # no such gap at the moment of choice: nothing to compare
            for car, st in env.states.items():
                a = round(st.get('acceleration', 0.), 2)
                rows.append((round(env.time, 1), car, st['lane_id'], round(st['lane_position'], 1),
                             round(st['speed'], 2), a))
                if env.time > WARM_UP_S and a <= HARD_M_S2:
                    if car.startswith('agent_'):
                        hard_ours += 1
                    else:
                        hard_sumo += 1
        health = {k: v for k, v in dict(scene.health).items() if isinstance(v, (int, float))}
        conflict = driver.ramp.get('conflict_m')       # set per corridor when the episode starts
    finally:
        scene.close()
    if force is not None and force.target is None:
        (folder / 'skipped.json').write_text(json.dumps(force.record()), encoding='utf-8')
        return dict(skipped=True, wall_s=round(time.perf_counter() - started, 1), force=force.record())
    if conflict:
        C.CONFLICT_M = conflict
    passes = S.measure(rows)
    result = dict(corridor=corridor, seed=seed, seconds=seconds, ours=ours, corridor_cars=n_cars, gap_s=gap_s,
                  close_log=dict(getattr(driver, '_close_log', {}) or {}),
                  driver=scene.driver_name, conflict_m=conflict, collisions=health.get('collisions'),
                  hard_steps_ours=hard_ours, hard_steps_sumo=hard_sumo,
                  passes=[dict(car=p['car'], ours=p['ours'], road=p['road'], start=p['start'], end=p['end'],
                               lost_mph=round(p['lost_mph'], 2), lowest_mph=round(p['lowest_mph'], 2))
                          for p in passes],
                  ramp_starts=_ramp_starts(rows), force=force.record() if force else None,
                  wall_s=round(time.perf_counter() - started, 1))
    (folder / 'result.json').write_text(json.dumps(result), encoding='utf-8')
    return result


def _ramp_starts(rows):
    """(car, first time on the ramp lane after the warm-up) for each pass of ours down the ramp."""
    out, on = [], {}
    for t, car, lane, *_ in rows:
        if not car.startswith('agent_'):
            continue
        if lane == 'mlk_on_0':
            if car not in on:
                on[car] = t
                if t > WARM_UP_S:
                    out.append((car, t))
        elif car in on and not lane.startswith(':n1_0'):
            del on[car]
    return out


# -------------------------------------------------------------------------------------------------- comparing
def window_score(result, t0, t1):
    """What the rule-vs-trial comparison counts, over passes that start in [t0, t1]: their seconds in the merge
    area (lower is better), trips losing 10 mph or more, and the largest loss."""
    ps = [p for p in result['passes'] if t0 <= p['start'] <= t1]
    return dict(passes=len(ps), area_s=round(sum(p['end'] - p['start'] for p in ps), 1),
                lost10=sum(p['lost_mph'] >= 10. for p in ps), worst=max((p['lost_mph'] for p in ps), default=0.))


def summary(folder):
    folder = Path(folder)
    bases, trials = {}, []
    for f in sorted(folder.glob('*/result.json')):
        r = json.loads(f.read_text())
        (trials if r['force'] else bases.setdefault((r['corridor'], r['seed']), [])).append(r)
    lines, table = [], []
    for r in trials:
        base = bases.get((r['corridor'], r['seed']))
        if not base:
            continue
        b, f = base[0], r['force']
        if f['target'] is None or not f['applied']:
            table.append(dict(corridor=r['corridor'], seed=r['seed'], car=f['car'], shift=f['shift'], applied=False))
            continue
        t0, t1 = f['started'] - 30., min(r['seconds'], b['seconds'])
        sb, sr = window_score(b, t0, t1), window_score(r, t0, t1)
        table.append(dict(corridor=r['corridor'], seed=r['seed'], car=f['car'], shift=f['shift'], applied=True,
                          collisions=r['collisions'] - b['collisions'],
                          d_area_s=round(sr['area_s'] - sb['area_s'], 1), d_lost10=sr['lost10'] - sb['lost10'],
                          d_hard_ours=r['hard_steps_ours'] - b['hard_steps_ours'],
                          d_hard_sumo=r['hard_steps_sumo'] - b['hard_steps_sumo'],
                          passes=(sb['passes'], sr['passes'])))
    applied = [t for t in table if t['applied']]
    better = [t for t in applied if t['collisions'] <= 0 and (t['d_lost10'] < 0 or (t['d_lost10'] == 0 and t['d_area_s'] < -2.))]
    worse = [t for t in applied if t['collisions'] > 0 or t['d_lost10'] > 0 or (t['d_lost10'] == 0 and t['d_area_s'] > 2.)]
    same = [t for t in applied if t not in better and t not in worse]
    out = dict(trials=len(table), applied=len(applied), better=len(better), worse=len(worse), same=len(same),
               table=table)
    (folder / 'summary.json').write_text(json.dumps(out, indent=1))
    return out


def plan(folder, out_jobs, lo, hi):
    jobs = []
    for f in sorted(Path(folder).glob('*/result.json')):
        r = json.loads(f.read_text())
        if r.get('force'):
            continue
        for car, t in r['ramp_starts']:
            if lo <= t <= hi:
                for shift in (1, -1):
                    jobs.append(['trial', dict(corridor=r['corridor'], seed=r['seed'], seconds=r['seconds'], car=car,
                                               at=t, shift=shift, out=str(folder),
                                               name=f"{r['corridor']}-s{r['seed']}-{car}-{t:g}-{'p' if shift > 0 else 'm'}")])
    Path(out_jobs).write_text(json.dumps(jobs, indent=0))
    print(len(jobs), 'trials')


def _job(job):
    kind, kw = job
    if kind == 'trial':
        kw = dict(kw)
        kw['force'] = Forcing(kw.pop('car'), kw.pop('at'), kw.pop('shift'))
    try:
        r = run(**kw)
        return dict(name=kw.get('name'), ok=True, skipped=bool(r.get('skipped')), wall_s=r['wall_s'])
    except Exception as exc:                        # a failed run is reported, never silently dropped
        return dict(name=kw.get('name'), ok=False, error=repr(exc))


def batch(path, workers, limit=None):
    import multiprocessing as mp
    jobs = json.loads(Path(path).read_text())
    done = lambda kw: any((Path(kw.get('out') or OUT) / kw['name'] / f).exists() for f in ('result.json', 'skipped.json'))
    jobs = [j for j in jobs if not done(j[1])]
    if limit:
        jobs = jobs[:limit]
    with mp.get_context('spawn').Pool(workers) as pool:
        for r in pool.imap_unordered(_job, jobs):
            print(json.dumps(r), flush=True)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = p.add_subparsers(dest='cmd', required=True)
    for name in ('base', 'trial'):
        a = sub.add_parser(name)
        a.add_argument('--corridor', default='pasadena')
        a.add_argument('--seed', type=int, default=1)
        a.add_argument('--seconds', type=float, default=180.)
        a.add_argument('--name')
        a.add_argument('--out')
        if name == 'trial':
            a.add_argument('--car', required=True)
            a.add_argument('--at', type=float, required=True)
            a.add_argument('--shift', type=int, choices=(-1, 1), required=True)
    b = sub.add_parser('batch')
    b.add_argument('jobs')
    b.add_argument('--workers', type=int, default=4)
    b.add_argument('--limit', type=int, help='run at most this many of the jobs not yet done')
    q = sub.add_parser('plan', help='trial jobs (both shifts) for every ramp pass of ours in the base runs')
    q.add_argument('folder')
    q.add_argument('out_jobs')
    q.add_argument('--lo', type=float, default=40.)
    q.add_argument('--hi', type=float, default=140.)
    s = sub.add_parser('summary')
    s.add_argument('folder')
    args = p.parse_args(argv)
    if args.cmd == 'base':
        r = run(args.corridor, args.seed, args.seconds, name=args.name, out=args.out)
        print(json.dumps({k: v for k, v in r.items() if k != 'passes'}))
    elif args.cmd == 'trial':
        r = run(args.corridor, args.seed, args.seconds, name=args.name, out=args.out,
                force=Forcing(args.car, args.at, args.shift))
        print(json.dumps({k: v for k, v in r.items() if k != 'passes'}))
    elif args.cmd == 'plan':
        plan(args.folder, args.out_jobs, args.lo, args.hi)
    elif args.cmd == 'batch':
        batch(args.jobs, args.workers, args.limit)
    else:
        s = summary(args.folder)
        print(json.dumps({k: v for k, v in s.items() if k != 'table'}))


if __name__ == '__main__':
    main()
