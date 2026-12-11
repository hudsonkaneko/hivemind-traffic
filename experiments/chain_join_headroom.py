"""Headroom check for an RL join decision (no training): does any forced alternative beat the chain-formation rule?

The question (project chat, December 11, 2026): is the join decision ("is this peer worth catching, when do I
start, when do I give up") worth an RL policy on top of the rule baseline (traffic/chain_formation.py)? As the RL
picker's Stage 0 did for the gap choice: at decision points, force other choices and compare the outcomes with the
rule's own, on fixed seeds, without training anything.

How (one LA sandbox scene, kinematic SUMO, every car one of SUMO's drivers, `--share` of them hivemind):

1. Run the scene with the rule to each decision time, then fork the process once per alternative (`forked`):
   libsumo runs inside this process, so each child starts from an exact copy of SUMO and of every Python object.
   (SUMO's own saveState/loadState was tried first and dropped: restored worlds lost 10-20% of the regular cars'
   distance and had collisions the straight run did not.) `--verify` checks two forked rollouts of the rule match.
2. At each snapshot pick up to `--per-snapshot` decision cars at least `--apart` metres from one another (a 60 s
   rollout cannot carry an effect that far), half of them looking cars with a peer in reach, half approaching cars.
3. For every alternative, in its fork, force that alternative on every decision car at once, and run
   `--horizon` seconds. Each decision car's outcome is measured on its own neighbourhood: the cars within
   `--near` metres of it at the snapshot (`Local`).
   - looking cars: `rule` (whatever the rule does), `null` (the rule, with the car 0.3 m/s slower for one step:
     the noise of a trivial change), `never` (no join for the horizon), `delay15` (the rule 15 s later),
     `second` (the second peer that passes the rule's check), `chase` (the nearest peer within 450 m that fails
     the rule's check only on speed, time or range, with up to 10 mph over flow).
   - approaching cars: `rule` (go on), `null`, `abandon` (give up now), `patient` (no stall or timeout limit).
4. Outcome per decision car and alternative: chain car-seconds of the hivemind cars nearby (linked: the time gap
   to a hivemind car directly ahead at most 1 s), the decision car's own chain seconds, hard-braking onsets of the
   regular cars nearby (-3 m/s^2), and the distance the regular cars nearby drove. An alternative beats the rule
   if its gain in score exceeds the 90th percentile of the `null` alternative's absolute change.

    python experiments/chain_join_headroom.py --share 30 --seed 1 --out outputs/chain-formation/headroom/s30-1
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
import time
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

MPH = .44704


class Local:
    """One decision car's neighbourhood outcome over a rollout."""

    def __init__(self, env, car, hive_set, near_m):
        me = env.states[car]
        r2 = near_m * near_m
        near = [vid for vid, st in env.states.items() if (st['x'] - me['x']) ** 2 + (st['y'] - me['y']) ** 2 <= r2]
        self.car, self.hive_set = car, hive_set
        self.hive = [vid for vid in near if vid in hive_set]
        self.reg = [vid for vid in near if vid not in hive_set]
        self.chain_s = self.own_chain_s = 0.
        self.hard = 0
        self.reg_m = 0.
        self._braking = set()
        self.collided = 0

    def step(self, env, v, sample):
        states = env.states
        for vid in self.reg:
            st = states.get(vid)
            if st is None:
                continue
            self.reg_m += st['speed'] * .1
            if st['acceleration'] <= -3.:
                if vid not in self._braking:
                    self.hard += 1
                self._braking.add(vid)
            else:
                self._braking.discard(vid)
        if getattr(env, 'collisions', None) and env.collisions & (set(self.reg) | set(self.hive)):
            self.collided += 1
        if sample:
            linked = set()
            for h in self.hive:
                st = states.get(h)
                if st is None or st['speed'] < 5.:
                    continue
                leader = v.getLeader(h, 60.)
                if leader and leader[0] in self.hive_set and (leader[1] + 2.5) / st['speed'] <= 1.:
                    linked.add(h)
                    linked.add(leader[0])
            self.chain_s += len(linked & set(self.hive))
            self.own_chain_s += int(self.car in linked)

    def result(self):
        return dict(chain_s=self.chain_s, own_chain_s=self.own_chain_s, reg_hard=self.hard,
                    reg_km=round(self.reg_m / 1000., 4), collided=self.collided, n_reg=len(self.reg),
                    n_hive=len(self.hive))


LOOK_ALTS = ('rule', 'null', 'never', 'delay15', 'second', 'chase')
APPROACH_ALTS = ('rule', 'null', 'abandon', 'patient')


def pick_decisions(layer, env, per_snapshot, apart, rng):
    """Decision cars: looking cars with at least one peer in reach (any verdict within 450 m) and approaching cars,
    spread `apart` metres from each other."""
    from traffic.chain_formation import LOOKING, APPROACHING
    grid = layer._grid()
    looking, approaching = [], []
    for h in layer.hive:
        st, c = env.states.get(h), layer.cars[h]
        if st is None:
            continue
        if c['role'] == LOOKING and env.time >= c['cool']:
            opts = layer.options(h, grid, reach_m=450., count=False)
            if opts:
                looking.append((h, opts, plan(layer, h, opts)))
        elif c['role'] == APPROACHING and env.time - c['since'] > 5.:
            approaching.append((h, None))
    rng.shuffle(looking)
    rng.shuffle(approaching)
    # looking cars the rule sends after a peer first, then cars it holds back that have a peer to chase
    joins = [(h, o) for h, o, pl in looking if pl['rule'] is not None]
    holds = [(h, o) for h, o, pl in looking if pl['rule'] is None and pl['chase'] is not None]
    chosen = []

    def far(h):
        me = env.states[h]
        return all((env.states[o]['x'] - me['x']) ** 2 + (env.states[o]['y'] - me['y']) ** 2 >= apart * apart
                   for o, _, _ in chosen)
    quota = {'joins': per_snapshot // 3, 'holds': per_snapshot // 3, 'approaching': per_snapshot // 3}
    for pool, kind, name in ((joins, 'looking', 'joins'), (holds, 'looking', 'holds'),
                             (approaching, 'approaching', 'approaching')):
        n = 0
        for h, opts in pool:
            if n >= quota[name]:
                break
            if far(h):
                chosen.append((h, kind, opts))
                n += 1
    return chosen


def plan(layer, h, opts):
    """For a looking car: what the rule would pick now, the second pick, and the chase target."""
    rule = layer.choice(h, opts)
    ok = sorted((o for o in opts if o['why'] == 'ok' and (rule is None or o['peer'] != rule['peer'])),
                key=lambda o: (o['catch_s'], o['peer']))
    chase = sorted((o for o in opts if o['why'] in ('too_fast', 'too_slow', 'range') and abs(o['lane_diff']) <= 1
                    and o['shared'] >= o['distance'] + 1500.), key=lambda o: o['distance'])
    return dict(rule=rule and rule['peer'], second=ok[0] if ok else None, chase=chase[0] if chase else None)


def force(layer, env, alt, decisions, plans):
    """Apply alternative `alt` to every decision car of its kind at the decision step. Returns the cars it
    applies to (an alternative that does not exist for a car, e.g. no second peer, is left out)."""
    from traffic.chain_formation import LOOKING
    applied = []
    for h, kind, _ in decisions:
        c = layer.cars[h]
        if alt == 'rule':
            applied.append(h)
        elif alt == 'null':
            st = env.states[h]
            layer.v.setSpeed(h, max(0., st['speed'] - .3))
            layer._null.add(h)
            applied.append(h)
        elif kind == 'looking':
            pl = plans[h]
            if alt == 'never':
                if pl['rule'] is None:
                    continue                     # the rule does not join either: the same choice
                c['cool'] = env.time + 1e9
                applied.append(h)
            elif alt == 'delay15':
                if pl['rule'] is None:
                    continue
                c['cool'] = env.time + 15.
                applied.append(h)
            elif alt in ('second', 'chase'):
                o = pl[alt]
                if o is None or o['peer'] in layer.claimed or layer.cars[h]['role'] != LOOKING:
                    continue
                layer.claim(h, o['peer'], o['flow'], over=None if alt == 'second' else 10. * MPH)
                if alt == 'chase':
                    c['since'] = env.time        # the approach limits still apply
                applied.append(h)
        elif kind == 'approaching':
            if alt == 'abandon':
                layer._release(h)
                applied.append(h)
            elif alt == 'patient':
                c['patient'] = True
                applied.append(h)
    return applied


def rollout(box, layer, alt, decisions, plans, horizon_s, near_m):
    env = box.env
    layer._null = set()
    applied = force(layer, env, alt, decisions, plans)
    locals_ = {h: Local(env, h, layer.hive_set, near_m) for h in applied}
    patient = {h for h in applied if layer.cars[h].get('patient')}
    v = env.conn.vehicle
    for k in range(int(round(horizon_s / .1))):
        if patient:
            for h in patient:                    # no stall or timeout: the clocks are held back
                c = layer.cars[h]
                c['best_t'] = env.time
                c['since'] = env.time
        box.step()
        if k == 0:
            for h in layer._null:
                v.setSpeed(h, -1)
        layer.tick()
        for loc in locals_.values():
            loc.step(env, v, k % 10 == 9)
    for h in patient:
        layer.cars[h].pop('patient', None)
    return {h: loc.result() for h, loc in locals_.items()}


def forked(box, layer, alts, decisions, plans, horizon_s, near_m, jobs, stem):
    """Each alternative in its own forked copy of this process: SUMO (libsumo, in this process) and every Python
    object are copied exactly at the decision step, so the rule's own rollout is the straight run's continuation.
    Returns {alternative: {car: outcome}}."""
    import os
    results, running = {}, {}
    todo = list(alts)
    while todo or running:
        while todo and len(running) < jobs:
            alt = todo.pop(0)
            path = Path(f'{stem}-{alt}.json')
            pid = os.fork()
            if pid == 0:                          # the child: one rollout, its result to a file, then out
                code = 0
                try:
                    res = rollout(box, layer, 'rule' if alt == 'rule_again' else alt, decisions, plans,
                                  horizon_s, near_m)
                    path.write_text(json.dumps(res))
                except BaseException as e:      # noqa: BLE001
                    path.write_text(json.dumps({'error': repr(e)}))
                    code = 1
                os._exit(code)
            running[pid] = (alt, path)
        pid, _ = os.wait()
        alt, path = running.pop(pid)
        res = json.loads(path.read_text()) if path.exists() else {'error': 'no result'}
        if 'error' in res:
            print('rollout failed:', alt, res['error'], flush=True)
            continue
        results[alt] = res
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--share', type=float, default=30.)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--total', type=int, default=2000)
    ap.add_argument('--snapshots', type=float, nargs='+', default=[240., 330., 420., 510.],
                    help='seconds after the start')
    ap.add_argument('--per-snapshot', type=int, default=12)
    ap.add_argument('--apart', type=float, default=1500.)
    ap.add_argument('--horizon', type=float, default=60.)
    ap.add_argument('--near', type=float, default=300.)
    ap.add_argument('--set', nargs='*', default=[], help='chain_formation SETTINGS overrides, key=value')
    ap.add_argument('--verify', action='store_true', help='check two forked rollouts of the rule match')
    ap.add_argument('--jobs', type=int, default=4, help='forked rollouts at once')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    from traffic import la_sandbox as S
    from traffic.chain_formation import ChainLayer
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    settings = {k: float(v) if '.' in v else int(v) for k, v in (x.split('=', 1) for x in a.set)}
    box = S.Sandbox(out / 'scene', total=a.total, ours=0, seed=a.seed, workers=0)
    box.restart(a.total, 0, seed=a.seed)
    env = box.env
    cars = sorted(env.states)
    hive = sorted(random.Random(f'hive:{a.seed}').sample(cars, round(a.share / 100. * len(cars))))
    layer = ChainLayer(env, hive, box.manifest, None if box.routes is None else box.routes['shares'],
                       enabled=True, settings=settings, seed=a.seed)
    layer._null = set()
    rng = random.Random(f'headroom:{a.seed}')
    records, started = [], time.time()
    for n, at in enumerate(sorted(a.snapshots)):
        while env.time - env.start_time < at - 1e-6 or layer.steps % layer.s['search_every_steps'] != 0:
            box.step()
            layer.tick()
        decisions = pick_decisions(layer, env, a.per_snapshot, a.apart, rng)
        plans = {h: plan(layer, h, opts) for h, kind, opts in decisions if kind == 'looking'}
        kinds = {kind for _, kind, _ in decisions}
        alts = sorted(set((LOOK_ALTS if 'looking' in kinds else ()) + (APPROACH_ALTS if 'approaching' in kinds
                                                                          else ())), key=lambda x: x != 'rule')
        if a.verify and n == 0:
            alts = alts + ['rule_again']
        results = forked(box, layer, alts, decisions, plans, a.horizon, a.near, a.jobs, out / f'snap-{n}')
        if a.verify and n == 0:
            same = results['rule'] == results.pop('rule_again')
            print('verify: two forked rollouts of the rule match:', same, flush=True)
            (out / 'verify.json').write_text(json.dumps(dict(same=same), indent=1))
        print(f'snapshot {n} ({at:.0f} s): {len(decisions)} decision cars, {len(alts)} alternatives, '
              f'{time.time() - started:.0f} s', flush=True)
        for h, kind, _ in decisions:
            rec = dict(snapshot=n, t=at, car=h, kind=kind, outcomes={alt: r[h] for alt, r in results.items() if h in r})
            if kind == 'looking':
                pl = plans[h]
                rec['rule_joins'] = pl['rule'] is not None
                rec['has_second'] = pl['second'] is not None
                rec['has_chase'] = pl['chase'] is not None
            records.append(rec)
        (out / 'records.json').write_text(json.dumps(records, indent=1))
    box.close()
    print('done', len(records), 'decisions', round(time.time() - started), 's')


if __name__ == '__main__':
    main()
