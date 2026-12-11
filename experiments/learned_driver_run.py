"""Runs for the learned driver of the LA loop (documentation/learned-driver-goal-v01.md; traffic/learned_driver.py).

    python experiments/learned_driver_run.py ramp --corridor adams --seed 841 --name teach/adams-s841
    python experiments/learned_driver_run.py loop --seed 841 --name teach/loop-s841
    python experiments/learned_driver_run.py ramp ... --network NET.npz [--cars 1] [--probability .7]
    python experiments/learned_driver_run.py batch JOBS.json [--workers 8]
    python experiments/learned_driver_run.py fit OUT.npz SAMPLES.npz [...] [--inputs plain] [--event 5]
    python experiments/learned_driver_run.py widen NET.npz OUT.npz [--inputs scene14-route]
    python experiments/learned_driver_run.py fit OUT.npz SAMPLES.npz [...] --init WIDENED.npz [--split 5] [--thin 4]
    python experiments/learned_driver_run.py score NET.npz SAMPLES.npz [...]
    python experiments/learned_driver_run.py compare RULE_PREFIX NET_PREFIX --seeds 873-888
    python experiments/learned_driver_run.py cost

Every run is SUMO, kinematic, at below-normal priority, under outputs/learned-driver/<name>/:
`result.json` (the measures after the first 30 s, the collisions, who drove), `samples.npz` (what the network is
given and the rule driver's answer at every decision), `cost.json` (the run's wall seconds: the goal's cap is the sum
of these), and the scene's own files (ramp: `trace.json`, `totals.json`; loop: `summary.json`, `traces.npz`).

- **ramp:** one of the four ramp scenes (traffic/la_live.CORRIDORS), as experiments/live_merge_check.py runs Adams:
  1,500 cars, 24 policy cars, 180 s. The slowdown measure is experiments/live_slowdowns.py with the ramp's own
  lengths, read from its network.
- **loop:** the LA sandbox (traffic/la_sandbox.py), as experiments/la_sandbox_check.py runs it: 2,000 cars, 80
  policy cars, 180 s.
- Without `--network` the rule driver drives and its decisions are recorded. With it, the network drives the
  policy cars chosen (`--cars N`: the first N by name; default all) for the share of decisions given
  (`--probability`, in segments of five decisions; default 1), and the rule driver's answer is still recorded at
  every decision. A collision of a car the network may drive ends the run (`stopped: collision`), unless
  `--keep-going` (the rollouts that gather samples: SUMO is run with collisions reported, not acted on).
- **loop, speed only:** `--fast NAMES` turns on pieces of traffic/la_sandbox_fast.py (off by default; `exact` is
  every piece that changes no decision). `--state` also writes state.json (final positions, message counters).
  experiments/learned_driver_same.py compares a run with a piece on against one with it off, row for row.

No project file is edited by a run: the hook is put on the scene's driver object.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
OUT = ROOT / 'outputs/learned-driver'
MPH = 2.2369362920544
WARM_UP_S = 30.
CAP_S = 197000.                # the goal file, section 10


def low_priority():
    """This process at below-normal priority (the helper processes it starts take the same).

    The handle of the current process is a 64-bit value (-1). Passed through ctypes' default int it reached
    SetPriorityClass cut to 32 bits, the call failed without a word and the run stayed at normal priority (found by
    a timing study on December 10, 2026: the run's main process at Normal, its helpers at BelowNormal). The handle
    is now passed whole, as traffic/la_sandbox._helper_start does."""
    if os.name == 'nt':
        kernel = ctypes.windll.kernel32
        kernel.GetCurrentProcess.restype = ctypes.c_void_p
        kernel.SetPriorityClass(ctypes.c_void_p(kernel.GetCurrentProcess()), 0x4000)


def geometry(corridor):
    """A ramp scene's lane lengths and conflict point, from its zipper network."""
    from traffic import la_live, ramp_driver
    cid = la_live.CORRIDORS[corridor][0]
    net, _ = la_live.merge_network(ROOT, cid, 'zipper')
    root = ET.parse(ROOT / net).getroot()
    lanes = {l.get('id'): float(l.get('length')) for l in root.iter('lane')}
    via = {(c.get('from'), c.get('fromLane'), c.get('to'), c.get('toLane')): c.get('via')
           for c in root.iter('connection')}
    after, total = {}, 0.
    for edge in ('sb2', 'sb3', 'sb4', 'sb5'):
        after[edge] = round(total, 1)
        nxt = {'sb2': 'sb3', 'sb3': 'sb4', 'sb4': 'sb5'}.get(edge)
        link = via.get((edge, '0', nxt, '0')) if nxt else None
        total += lanes[f'{edge}_0'] + (lanes[link] if link else 0.)
    ramp_junction, main_junction = via[('mlk_on', '0', 'sb2', '0')], via[('sb1', '0', 'sb2', '0')]
    return dict(corridor=cid, ramp_m=lanes['mlk_on_0'], ramp_junction_m=lanes[ramp_junction], main_m=lanes['sb1_0'],
                main_junction_m=lanes[main_junction], after=after, total_after=round(total, 1),
                conflict_m=ramp_driver.conflict_from_geometry(str(ROOT / net)))


def apply_geometry(C, g):
    """Point experiments/live_merge_check's Adams lengths at this ramp, in this process. The area measured is the
    same 300 m of main road and 180 m of ramp before the conflict point where the ramp scene is long enough, else
    what fits (documentation/merge-slowdowns-v01.md, section 41)."""
    C.RAMP_M, C.JUNCTION_M, C.MAIN_M = g['ramp_m'], g['ramp_junction_m'], g['main_m']
    C.AFTER = dict(g['after'])
    C.CONFLICT_M = g['conflict_m']
    fit = lambda want, have: float(min(want, int(have // 10) * 10))
    C.AREA_MAIN_M = fit(300., g['main_m'] + g['main_junction_m'] - g['conflict_m'])
    C.AREA_RAMP_M = fit(180., g['ramp_m'] + g['ramp_junction_m'] - g['conflict_m'])
    C.AREA_AFTER_M = (fit(250., g['conflict_m'] + g['total_after'] - 20.)
                      if g['conflict_m'] + g['total_after'] < 280. else 250.)


def _hook(args, driver, observation_of, agents, route_of=None):
    from traffic.learned_driver import Hook, Network
    network = Network.load(args.network) if args.network else None
    cars = None
    if network is not None and args.cars is not None:
        cars = sorted(agents, key=lambda a: int(a.rsplit('_', 1)[-1]))[:args.cars]
    return Hook(driver, observation_of, network=network, cars=cars, probability=args.probability, seed=args.seed,
                keep=not args.no_samples, near=args.near, road=args.road, scene=args.scene,
                hand_back=getattr(args, 'hand_back', None), route_of=route_of)


class _Collisions:
    """The contacts SUMO reports, each once, with whether a car the network may drive is in it."""

    def __init__(self, hook):
        self.hook, self.pairs, self.events = hook, set(), []

    def read(self, env):
        mine = False
        for c in env.conn.simulation.getCollisions():
            if (c.collider, c.victim) in self.pairs:
                continue
            self.pairs.add((c.collider, c.victim))
            learned = [car for car in (c.collider, c.victim) if self.hook.network is not None
                       and car.startswith('agent_') and (self.hook.cars is None or car in self.hook.cars)]
            self.events.append(dict(t=round(env.time, 1), collider=c.collider, victim=c.victim, lane=c.lane,
                                    network_cars=learned))
            if self.hook.hand_back is not None:         # which of them the rule driver held at that moment
                self.events[-1]['held_by_rule'] = [car for car in learned if car in self.hook._held]
            mine |= bool(learned)
        return mine


def _who(args, hook):
    who = dict(network=args.network, cars='all' if hook.cars is None else sorted(hook.cars),
               probability=args.probability, decisions=hook.count['decisions'],
               network_decisions=hook.count['network'], lane_differs=hook.count['lane_differs'])
    if hook.hand_back is not None:
        # a HYBRID run: the rule driver kept these decisions (traffic/learned_driver.HAND_BACK)
        by_lane = {}
        for _, _, lane, *_ in hook.handed:
            by_lane[str(lane)] = by_lane.get(str(lane), 0) + 1
        who.update(hybrid=True, hand_back=dict(hook.hand_back), handed_decisions=hook.count['handed'],
                   handed_cars=sorted(hook.handed_cars, key=lambda a: int(a.rsplit('_', 1)[-1])),
                   handed_by_lane=dict(sorted(by_lane.items(), key=lambda kv: -kv[1])),
                   handed_first=hook.handed[0] if hook.handed else None)
    return who


def _finish(out, args, hook, result, wall):
    if hook.keep:
        hook.save(out / 'samples.npz')
    if hook.hand_back is not None:
        # every decision the rule driver kept, also when no samples are: time, car, lane, speed, what the network
        # asked, what the rule driver asked (and was applied)
        (out / 'handed.json').write_text(json.dumps(dict(
            rule=hook.hand_back, columns=['t', 'car', 'lane', 'speed_m_s', 'network_request', 'rule_request'],
            rows=hook.handed)), encoding='utf-8')
    result.update(schema='learned_driver_run_v01', kind='SUMO, kinematic', seed=args.seed, drove=_who(args, hook),
                  wall_s=round(wall, 1))
    (out / 'result.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    (out / 'cost.json').write_text(json.dumps(dict(wall_s=round(wall, 1), command=sys.argv[1:])), encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items() if k not in ('per_car', 'checks')}))


def run_state(scene):
    """What no file of a loop run holds, read once at the run's end (`--state`): every car's final position, the
    environment's message counters, the state of the generator its message draws come from, and what every inbox
    holds, in order. For experiments/learned_driver_same.py: a speed option that left one of these different would
    not show in the per-car log at once."""
    import hashlib
    env = scene.env
    whole, boxes, entries = hashlib.sha256(), {}, 0
    for receiver, box in env.inbox.items():
        own = hashlib.sha256()
        for sender, message in dict.items(box):
            own.update(f'{sender}={json.dumps(message, sort_keys=True, default=repr)};'.encode())
            entries += 1
        boxes[receiver] = [len(box), own.hexdigest()[:16]]
        whole.update(f'{receiver}:{own.hexdigest()};'.encode())
    try:
        generator = env.rng.bit_generator.state
        generator = json.loads(json.dumps(generator, default=repr))
    except Exception as error:                       # not numpy's own generator (a wrapper): say so
        generator = dict(unread=repr(error))
    return dict(schema='learned_driver_state_v01', time=round(float(env.time), 3), steps=int(env.steps),
                positions={name: [s['x'], s['y'], s['lane_id'], s['lane_position'], s['speed']]
                           for name, s in env.states.items()},
                messages={key: int(env.stats.get(key, 0))
                          for key in ('delivered_messages', 'delivered_bytes', 'dropped_messages')},
                generator=generator, inboxes=dict(entries=entries, sha256=whole.hexdigest(), cars=boxes))


def ramp(args):
    os.chdir(ROOT)
    from experiments import live_merge_check as C, live_slowdowns as S
    from traffic import la_live
    g = geometry(args.corridor)
    apply_geometry(C, g)
    out = OUT / args.name
    out.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    scene = la_live.LaPolicyLoop(out / 'run', total=args.total, ours=args.ours, seed=args.seed,
                                 corridor=args.corridor)
    policy = scene.policy
    hook = _hook(args, policy.driver, lambda a: policy.obs[a], policy.P_AGENTS[:args.ours])
    collisions, rows, stopped, overrides, safety, car_steps = _Collisions(hook), [], None, 0, 0, 0
    try:
        for _ in range(int(args.seconds * 10)):
            scene.step()
            env = policy.env
            for car, state in env.states.items():
                rows.append((round(env.time, 1), car, state['lane_id'], round(state['lane_position'], 1),
                             round(state['speed'], 2), round(state.get('acceleration', 0.), 2)))
            if collisions.read(env) and not args.keep_going:
                stopped = 'collision'
                break
        health = {k: v for k, v in dict(policy.health).items() if isinstance(v, (int, float))}
    finally:
        hook.release()
        scene.close()
    wall = time.perf_counter() - started
    (out / 'trace.json').write_text(json.dumps(rows), encoding='utf-8')
    passes = S.measure(rows)
    late = [r for r in rows if r[0] > WARM_UP_S]
    ours = [r for r in late if r[1].startswith('agent_')]
    result = dict(scene='ramp', corridor=args.corridor, total=args.total, ours=args.ours, seconds=args.seconds,
                  stopped=stopped, collisions=collisions.events, collisions_counted=health.get('collisions'),
                  passes=len(passes), ramp_passes=sum(p['road'] == 'ramp' for p in passes),
                  **{f'lost_{k}_mph': sum(p['lost_mph'] >= k for p in passes) for k in (2, 5, 10, 20)},
                  largest_loss_mph=round(max((p['lost_mph'] for p in passes), default=0.), 1),
                  lowest_mph=round(min((p['lowest_mph'] for p in passes), default=0.), 1),
                  hard_brake_steps=sum(1 for r in late if r[5] <= -3.),
                  mean_mph=round(sum(r[4] for r in late) / max(len(late), 1) * MPH, 2),
                  policy_mean_mph=round(sum(r[4] for r in ours) / max(len(ours), 1) * MPH, 2),
                  guard_share=health.get('override_share_ours'),
                  safety_guard_share=health.get('safety_override_share_ours'),
                  area=dict(main_m=C.AREA_MAIN_M, ramp_m=C.AREA_RAMP_M, after_m=C.AREA_AFTER_M))
    (out / 'totals.json').write_text(json.dumps(dict(C.totals(rows), health=health), indent=1), encoding='utf-8')
    _finish(out, args, hook, result, wall)


def loop(args):
    os.chdir(ROOT)
    import numpy as np
    import traffic.la_sandbox as M
    from experiments import la_sandbox_check as K
    out = OUT / args.name
    pieces, Scene = (), M.Sandbox
    if args.fast:
        # speed only (traffic/la_sandbox_fast.py): the scene and its environment are that module's subclasses;
        # without the option that module is not even loaded
        from traffic import la_sandbox_fast as F
        pieces = F.parse(args.fast)
        Scene = F.scene(pieces)
    out.mkdir(parents=True, exist_ok=True)
    box = {}

    class Hooked(Scene):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            box['hook'] = _hook(args, self.driver, lambda agent: self.obs[agent], list(self.env.agents))
            box['collisions'] = _Collisions(box['hook'])
            box['scene'] = self
            box.update(stopped=None, guard=0, safety=0, car_steps=0, steps=0, places=[])

        def step(self):
            states = super().step()
            env = self.env
            box['steps'] += 1
            if args.positions and box['steps'] % 2 == 0:          # every 0.2 s: where every car is, for a clip
                box['places'].append((env.time, {name: (s['x'], s['y']) for name, s in env.states.items()
                                                 if 'x' in s and '#' not in name}))
            if env.time > WARM_UP_S:
                for car, info in (self.last_infos or {}).items():
                    if isinstance(info, dict):
                        causes = info.get('override_causes') or ()
                        box['car_steps'] += 1
                        box['guard'] += bool(info.get('override'))
                        box['safety'] += bool(info.get('override')) and any(c != 'comfort_rate_limit' for c in causes)
            if box['collisions'].read(env) and box['stopped'] is None and not args.keep_going:
                box['stopped'] = 'collision'
                raise _Stopped()
            return states

        def close(self):
            if args.state and 'state' not in box and self.env is not None:
                box['state'] = run_state(self)
            if pieces and 'fast' not in box and self.env is not None:
                box['fast'] = F.used(self)
            super().close()

    started = time.perf_counter()
    original, M.Sandbox = M.Sandbox, Hooked
    summary = None
    try:
        summary = K.check(out, total=args.total, ours=args.ours, seed=args.seed, minutes=args.seconds / 60.,
                          pictures=args.pictures, log=lambda text: print(text, flush=True),
                          workers=getattr(args, 'helpers', None))
    except _Stopped:
        box['scene'].close()
    finally:
        M.Sandbox = original
        if 'hook' in box:
            box['hook'].release()
    wall = time.perf_counter() - started
    hook = box['hook']
    if box.get('places'):
        names = sorted({name for _, frame in box['places'] for name in frame})
        index = {name: k for k, name in enumerate(names)}
        xy = np.full((len(box['places']), len(names), 2), np.nan, np.float32)
        for row, (_, frame) in enumerate(box['places']):
            for name, place in frame.items():
                xy[row, index[name]] = place
        np.savez_compressed(out / 'positions.npz', ids=np.asarray(names), t=np.asarray([t for t, _ in box['places']],
                            np.float32), xy=xy)
    result = dict(scene='loop', total=args.total, ours=args.ours, seconds=args.seconds, stopped=box['stopped'],
                  collisions=box['collisions'].events)
    if pieces:
        # speed only: which pieces of traffic/la_sandbox_fast.py were on (learned_driver_same.py leaves this key out)
        result['fast'] = box.get('fast') or dict(pieces=list(pieces))
    if 'state' in box:
        (out / 'state.json').write_text(json.dumps(box['state']), encoding='utf-8')
    if summary is not None:
        data = np.load(out / 'traces.npz')
        ids = [str(i) for i in data['ids']]
        mine = np.array([i.startswith('agent_') for i in ids])
        first = int(WARM_UP_S * 10)
        speed, accel = data['speed'][first:], data['accel'][first:]
        events = [len(K.runs(accel[:, j] <= K.HARD_BRAKE + 1e-6)) for j in np.flatnonzero(mine)]
        cars = max(int(mine.sum()), 1)
        policy = summary['per_car']['policy']
        result.update(
            checks={name: c['holds'] for name, c in summary['checks'].items()}, checks_hold=summary['holds'],
            contacts=len(summary['contacts']), of_real_time=summary['of_real_time'],
            policy_mean_mph=round(float(speed[:, mine].mean()) * MPH, 2),
            sumo_mean_mph=round(float(speed[:, ~mine].mean()) * MPH, 2),
            guard_steps_a_car=round(box['guard'] / cars, 2), safety_guard_steps_a_car=round(box['safety'] / cars, 2),
            hard_brake_events_a_car=round(sum(events) / cars, 3),
            per_car={k: policy[k] for k in ('median_gap_s', 'least_gap_s', 'merges', 'merge_mph', 'slowest_merge_mph',
                                            'lane_changes', 'gaps_under_half_s', 'longest_stand_s')})
    _finish(out, args, hook, result, wall)


class _Stopped(Exception):
    pass


def batch(args):
    """Run the jobs of a JSON list ([[sub-command, arguments...], ...]) at below-normal priority, `--workers` at a
    time; a loop-scene run counts as `--loop-weight` workers, since it starts helper processes of its own. A job whose
    result.json exists is left alone."""
    jobs = json.loads(Path(args.jobs).read_text(encoding='utf-8'))
    waiting, running, failed, done = [], [], [], 0
    for job in jobs:
        name = job[job.index('--name') + 1]
        if not (OUT / name / 'result.json').exists():
            waiting.append((name, job, args.loop_weight if job[0] == 'loop' else 1))
    print(f'{len(waiting)} of {len(jobs)} jobs to run', flush=True)
    while waiting or running:
        load = sum(weight for *_, weight in running)
        for item in list(waiting):
            name, job, weight = item
            if load + weight <= args.workers or not running:
                (OUT / name).mkdir(parents=True, exist_ok=True)
                log = open(OUT / name / 'run.log', 'w', encoding='utf-8')
                process = subprocess.Popen([sys.executable, str(Path(__file__).resolve())] + job, cwd=ROOT, stdout=log,
                                           stderr=subprocess.STDOUT)
                running.append((process, name, log, weight))
                waiting.remove(item)
                load += weight
        time.sleep(1.)
        for item in list(running):
            process, name, log, _ = item
            if process.poll() is not None:
                running.remove(item)
                log.close()
                done += 1
                if process.returncode:
                    failed.append((name, process.returncode))
    print(f'batch done: {done} run, failed {failed}', flush=True)
    print(json.dumps(cost_table()['total']))


def cost_table():
    """Every run's wall seconds under outputs/learned-driver, and their sum against the cap."""
    rows = []
    for path in sorted(OUT.rglob('cost.json')):
        rows.append((str(path.parent.relative_to(OUT)).replace('\\', '/'),
                     json.loads(path.read_text(encoding='utf-8'))['wall_s']))
    spent = round(sum(w for _, w in rows), 1)
    return dict(rows=rows, total=dict(runs=len(rows), spent_s=spent, cap_s=CAP_S, left_s=round(CAP_S - spent, 1)))


def _seeds(text):
    if '-' in text:
        a, b = text.split('-')
        return list(range(int(a), int(b) + 1))
    return [int(x) for x in text.split(',')]


def compare(args):
    """The pass mark of the goal file, network against rule driver on the same seeds: `PREFIX` is a folder under
    outputs/learned-driver holding `<scene>-s<seed>` runs (scene: adams, centre, pasadena, nwloop, loop)."""
    table, passed = {}, True
    for scene in ('adams', 'centre', 'pasadena', 'nwloop', 'loop'):
        pairs = []
        for seed in _seeds(args.seeds):
            a, b = (OUT / p / f'{scene}-s{seed}' / 'result.json' for p in (args.rule, args.network))
            if a.exists() and b.exists():
                pairs.append((seed, json.loads(a.read_text(encoding='utf-8')), json.loads(b.read_text(encoding='utf-8'))))
        if not pairs:
            continue
        rule_hit = sum(len(r['collisions']) for _, r, _ in pairs)
        net_hit = [(seed, len(n['collisions'])) for seed, r, n in pairs if len(n['collisions']) > len(r['collisions'])]
        row = dict(runs=len(pairs), seeds=[seed for seed, *_ in pairs], rule_collisions=rule_hit,
                   network_collisions=sum(len(n['collisions']) for *_, n in pairs),
                   stopped=[seed for seed, _, n in pairs if n.get('stopped')])
        marks = dict(no_new_collision=not net_hit and not row['stopped'])
        mean = lambda key, which: sum(p[which][key] for p in pairs) / len(pairs)
        if scene == 'loop':
            done = [p for p in pairs if 'policy_mean_mph' in p[2]]
            if done:
                m = lambda key, which: sum(p[which][key] for p in done) / len(done)
                row.update(rule_mph=round(m('policy_mean_mph', 1), 2), network_mph=round(m('policy_mean_mph', 2), 2),
                           rule_guard=round(m('guard_steps_a_car', 1), 2),
                           network_guard=round(m('guard_steps_a_car', 2), 2),
                           rule_hard_brakes=round(m('hard_brake_events_a_car', 1), 3),
                           network_hard_brakes=round(m('hard_brake_events_a_car', 2), 3))
                broken = sorted({name for _, r, n in done for name, holds in r['checks'].items()
                                 if holds and not n['checks'].get(name)})
                row['checks_lost'] = broken
                marks.update(checks=not broken, speed=abs(row['network_mph'] - row['rule_mph']) <= 1.,
                             guard=row['network_guard'] <= 2. * row['rule_guard'],
                             hard_brakes=row['network_hard_brakes'] <= 1.25 * row['rule_hard_brakes'])
            else:
                marks['finished'] = False
        else:
            rule10 = sum(r['lost_10_mph'] for _, r, _ in pairs)
            net10 = sum(n['lost_10_mph'] for *_, n in pairs)
            row.update(rule_passes=sum(r['passes'] for _, r, _ in pairs),
                       network_passes=sum(n['passes'] for *_, n in pairs),
                       rule_lost_10=rule10, network_lost_10=net10, allowed_lost_10=round(1.25 * rule10 + 2., 2),
                       rule_lost_5=sum(r['lost_5_mph'] for _, r, _ in pairs),
                       network_lost_5=sum(n['lost_5_mph'] for *_, n in pairs),
                       rule_mph=round(mean('policy_mean_mph', 1), 2), network_mph=round(mean('policy_mean_mph', 2), 2),
                       rule_guard_share=round(mean('guard_share', 1), 5),
                       network_guard_share=round(mean('guard_share', 2), 5))
            marks['slowdowns'] = net10 <= 1.25 * rule10 + 2.
        row.update(marks=marks, passes_mark=all(marks.values()))
        passed &= row['passes_mark']
        table[scene] = row
    result = dict(rule=args.rule, network=args.network, seeds=args.seeds, scenes=table, pass_mark=passed)
    hybrid = {}
    for folder in sorted((OUT / args.network).glob('*/result.json')):
        drove = json.loads(folder.read_text(encoding='utf-8')).get('drove') or {}
        if drove.get('hybrid'):
            hybrid[folder.parent.name] = dict(rule=(drove.get('hand_back') or {}).get('name'),
                                              handed_decisions=drove.get('handed_decisions'),
                                              decisions=drove.get('decisions'))
    if hybrid:
        # the keys named network_* above are then the HYBRID's (network + hand-back rule), and `pass_mark` is not
        # the goal's pass mark for a learned driver: it says only that the hybrid meets the same numbers on the
        # scenes listed
        result.update(hybrid=True, hybrid_note='network_* figures are of the network WITH a hand-back rule: the rule '
                      'driver kept the decisions counted here. pass_mark is not the goal\'s pass mark.',
                      hybrid_runs=hybrid)
    print(json.dumps(result, indent=1))
    if args.out:
        Path(args.out).write_text(json.dumps(result, indent=1), encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = parser.add_subparsers(dest='command', required=True)
    for name, total, ours in (('ramp', 1500, 24), ('loop', 2000, 80)):
        p = sub.add_parser(name)
        p.add_argument('--name', required=True, help='the run folder under outputs/learned-driver')
        p.add_argument('--seed', type=int, required=True)
        p.add_argument('--seconds', type=float, default=180.)
        p.add_argument('--total', type=int, default=total)
        p.add_argument('--ours', type=int, default=ours)
        p.add_argument('--network', help='a fitted network (.npz); without it the rule driver drives')
        p.add_argument('--cars', type=int, help='the network drives only the first N policy cars')
        p.add_argument('--probability', type=float, default=1., help="the share of a car's decisions it drives")
        p.add_argument('--hand-back', choices=('giveway-v1',),
                       help='a rule that hands some cars back to the rule driver (traffic/learned_driver.HAND_BACK): '
                            'the run is then a HYBRID, network + rule, and its result says so')
        p.add_argument('--no-samples', action='store_true')
        p.add_argument('--keep-going', action='store_true',
                       help='a collision of a network car is recorded and the run goes on (DAgger rollouts)')
        p.add_argument('--near', action='store_true', help='also keep the nearest cars with each sample (slow)')
        p.add_argument('--road', action='store_true', help='also keep the road-ahead inputs with each sample')
        p.add_argument('--scene', action='store_true', help='also keep the scene around the car with each sample')
        if name == 'ramp':
            p.add_argument('--corridor', default='adams', choices=('adams', 'centre', 'pasadena', 'nwloop'))
        else:
            p.add_argument('--pictures', action='store_true')
            p.add_argument('--positions', action='store_true', help='save where every car is every 0.2 s (for a clip)')
            p.add_argument('--fast', metavar='NAMES',
                           help='speed only, off by default (traffic/la_sandbox_fast.py): a comma list of messages, '
                                'merge-distance, own-set, near (none changes a decision; "exact" is all four) and '
                                'no-log (leaves out the per-car log, so not part of "exact")')
            p.add_argument('--helpers', type=int, default=None, metavar='N',
                           help='helper processes of the scene (default: 12, set by the scene; 0: none). Changes no '
                                'decision; fewer helpers make one run slower and leave cores for runs side by side')
            p.add_argument('--state', action='store_true',
                           help="also write state.json at the end: every car's final position, the message counters, "
                                'the message generator and every inbox (for experiments/learned_driver_same.py)')
    b = sub.add_parser('batch')
    b.add_argument('jobs')
    b.add_argument('--workers', type=int, default=8)
    b.add_argument('--loop-weight', type=int, default=8)
    f = sub.add_parser('fit')
    f.add_argument('out')
    f.add_argument('samples', nargs='+')
    f.add_argument('--inputs', default='full')
    f.add_argument('--target', default='change', choices=('change', 'request'))
    f.add_argument('--huber', type=float, default=2.)
    f.add_argument('--wanted', action='store_true', help='fit the first stage (the wanted acceleration) too')
    f.add_argument('--forced', action='store_true', help="fit the main layers on the rule driver's own wanted value")
    f.add_argument('--threads', type=int, default=1, help='CPU threads for the fit')
    f.add_argument('--batch', type=int, default=1024)
    f.add_argument('--ceiling', action='store_true', help="give the main layers the guard's ceiling less the car's acceleration")
    f.add_argument('--aux', type=float, default=0., help="weight of the rule driver's single terms in the first stage")
    f.add_argument('--hidden', default='256,256')
    f.add_argument('--epochs', type=int, default=30)
    f.add_argument('--event', type=float, default=5.)
    f.add_argument('--urgent', type=float, default=1.,
                   help='weight, times --event, where the rule driver brakes 1 m/s2 or more to make room at a merge')
    f.add_argument('--urgent-below', type=float, default=-1.,
                   help='the wanted acceleration at or under which --urgent applies (default -1)')
    f.add_argument('--seed', type=int, default=0)
    f.add_argument('--init', help='a network to go on from (same inputs; see `widen`): its weights and input scaling '
                                  'are the start, and --hidden, --wanted, --ceiling and --aux are taken from it')
    f.add_argument('--rate', type=float, default=1e-3, help='the highest learning rate of the fit')
    f.add_argument('--split', type=float, default=1.,
                   help="weight of the decisions before a split the car's route cares about")
    f.add_argument('--thin', type=int, default=1,
                   help='keep one in N of the decisions that are neither a merge moment nor before a split')
    f.add_argument('--device', default='cpu', help="'cuda' with a PyTorch built for it")
    w = sub.add_parser('widen', help='the same network with the route inputs added, their weights zero')
    w.add_argument('network')
    w.add_argument('out')
    w.add_argument('--inputs', default='scene14-route')
    s = sub.add_parser('score')
    s.add_argument('network')
    s.add_argument('samples', nargs='+')
    c = sub.add_parser('compare')
    c.add_argument('rule')
    c.add_argument('network')
    c.add_argument('--seeds', required=True)
    c.add_argument('--out')
    sub.add_parser('cost')
    args = parser.parse_args(argv)
    if args.command in ('ramp', 'loop'):
        low_priority()
        return ramp(args) if args.command == 'ramp' else loop(args)
    if args.command == 'batch':
        low_priority()
        return batch(args)
    if args.command == 'cost':
        table = cost_table()
        for name, wall in table['rows']:
            print(f'{wall:9.1f}  {name}')
        return print(json.dumps(table['total']))
    if args.command == 'compare':
        return compare(args)
    from traffic import learned_driver as L
    if args.command == 'fit':
        started = time.perf_counter()
        network = L.fit(args.samples, args.out, inputs=args.inputs,
                        hidden=tuple(int(x) for x in args.hidden.split(',')), epochs=args.epochs, event=args.event, urgent=args.urgent, urgent_below=args.urgent_below,
                        seed=args.seed, target=args.target, huber=args.huber, wanted=args.wanted, forced=args.forced,
                threads=args.threads, batch=args.batch, aux=args.aux, ceiling=args.ceiling,
                        init=args.init, rate=args.rate, split=args.split, thin=args.thin, device=args.device)
        print(json.dumps(dict(out=args.out, samples=network.meta['samples'], seconds=round(time.perf_counter() - started, 1))))
    elif args.command == 'widen':
        L.widen(L.Network.load(args.network), args.inputs).save(args.out)
        print(json.dumps(dict(out=args.out, inputs=args.inputs, size=L.input_size(args.inputs))))
    else:
        print(json.dumps(L.score(L.Network.load(args.network), args.samples), indent=1))


if __name__ == '__main__':
    main()
