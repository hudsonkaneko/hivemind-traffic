"""The research atlas's share sweep on the LA sandbox: policy share x arm x seed, scored by fixed-window burden J.

What a cell is (one SUMO run of the whole LA model, traffic/la_sandbox.py):

- **Cohort.** `--total` cars placed from the seed (la_sandbox.place with no policy cars, so the places do not depend
  on the share). Every car, whoever drives it, gets the seed's goal sequence (traffic/goal_legs.py) and its trip is
  its first `--legs` goals. SUMO's cars are routed to their goals by the fastest way (the route teacher); the
  arm's cars by their own driver, their routes kept on their lanes (goal_legs' `early` cars: a car whose lane leads
  off its goal route has missed a split and is routed back, counted).
- **Share p.** Treated cars are a nested random draw (the atlas's assignment): the places that can take a policy car
  (on lanes that go on around the model) are sorted, permuted once per seed, and the first k = floor(pN + .5) are
  treated, N the whole cohort. Nested: every car treated at 25% is treated at 50%. Where fewer places can take a
  policy car than k asks for, all of them are treated and the actual share is reported (`treated_share`).
- **Arms** (what the treated cars are):
    rule        the sandbox's rule driver with its cooperative layer off (calls off, close following off): equally
                tuned rule-only automated cars, no hivemind
    hive        the sandbox's hivemind driver as it is (calls at merges, close following behind talking cars;
                traffic/live_loop.ZIPPER_DRIVER with la_sandbox.CLOSE_FOLLOWING['gap06']), plus `--behaviour`
    hive-quiet  the same driver and `--behaviour`, radios off: every call message lost and every status message
                lost, so close following falls back to the 1.5 s gap. `env.hive_radio_off` is True for the
                behaviour layer, which must drop its own messages when it sees it.
  Share 0 is one run per seed, shared by every arm (no car treated: every arm is the same scene).
- **Score.** traffic/window_burden.py: J over H = `--minutes` from t = 0, unfinished and never-placed cars counted
  through H. Also the goal-leg log (legs.csv, cars.csv) of traffic/goal_legs.py for every car.

The seed is the statistical unit: compare arms and shares within a seed (paired), never pool cars across seeds as if
independent. `report` does that.

    python experiments/share_sweep.py plan  --seeds 10                       # cells and CPU estimate, runs nothing
    python experiments/share_sweep.py run   --seeds 10 --jobs 4 --tag v01    # every cell; skips finished ones
    python experiments/share_sweep.py cell  --seed 1 --share 25 --arm hive --out outputs/share-sweep/x
    python experiments/share_sweep.py report --tag v01
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import random
import statistics
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

SHARES = (0, 25, 50, 100)
ARMS = ('rule', 'hive', 'hive-quiet')
# not a sweep arm: the rule driver exactly as the sandbox ships it, no route layer and no cooperation (the reference
# the smoke test compares safety and comfort against)
PLAIN = 'plain'
SEEDS = 10
MINUTES = 30.
LEGS = 3
TOTAL = 600       # the design's cohort (presets, smoke at 300); 2,000 only for stress runs
SALT = 'share-sweep-v01'
OUT = ROOT / 'outputs' / 'share-sweep'
# cost of one cell, CPU-minutes per simulated minute at 2,000 cars: SUMO-only measured by the goal-legs backend
# (PR 115: 30 measured minutes in about 35 minutes on one core); policy cars measured here (`plan` prints the source)
COST = {'sumo': 35. / 30.}
# measured ms per 0.1 s step at 600 cars, one core each, 3 to 4 runs sharing 4 cores (documentation/share-sweep-v01.md),
# with the fast crossing_deficit; other shares are interpolated by policy-car count, other totals scaled linearly
MS_PER_STEP_600 = {0: 19., 25: 600., 100: 2400.}   # 100%: 2,690 measured before the fast crossing, less 11%

PRESETS = dict(
    # the atlas pilot, cut to fit: 3 shares, 1-leg trips, H from the share-0 runs (90% of trips done)
    pilot=dict(seeds=10, shares=[0, 25, 50], total=600, legs=1, window_minutes=30., finished=.9, alt=.75),
    # the full design: 4 shares (100% is what the places allow: 89% at 600 cars), same window rule
    # the full design: 0/25/50 plus the high shares (80%, and 100% = what the places allow: 89% at 600 cars)
    full=dict(seeds=10, shares=[0, 25, 50, 80, 100], total=600, legs=1, window_minutes=30., finished=.9, alt=.75),
)
COOP = dict(driver_hook='traffic.intent_coop:install', behaviour='traffic.intent_coop:IntentCoopPolicy')
# the route layer's install also turns on the softer following bound for an opening gap (traffic/opening_gap.py,
# documentation/hard-braking-v01.md); traffic.route_guard.OPENING_GAP = False turns it off. The plain arm has neither.


def coop(a):
    return dict(COOP)


# -------------------------------------------------------------------------------------------------- assignment

def nested_treated(eligible, seed, k):
    """The first k of the seed's one permutation of the sorted eligible places (nested across k)."""
    order = sorted(eligible, key=lambda s: int(s.rsplit('_', 1)[1]))
    random.Random(f'{SALT}:assign:{seed}').shuffle(order)
    return order[:min(k, len(order))]


def treated_count(share, total):
    return int(math.floor(share / 100. * total + .5))


def install_placement(S, share, seed, record):
    """Replace la_sandbox.place for one run: the places of a scene with no policy cars, then the nested draw
    marks the treated ones (renamed agent_0 ... in place order, as place names them)."""
    original = S.place

    def place(graph, keep, total, ours, seed_, road_share=None, cars_per_km=None):
        rows = original(graph, keep, total, 0, seed_, road_share=road_share, cars_per_km=cars_per_km)
        on = graph.going_on(keep)
        eligible = [r['slot'] for r in rows if r['lane_id'] in on]
        treated = set(nested_treated(eligible, seed, treated_count(share, total)))
        out, agent = [], 0
        for r in rows:
            if r['slot'] in treated:
                r = dict(r, controlled=True, vehicle_id=f'agent_{agent}', driver_profile=None)
                agent += 1
            out.append(r)
        ramp = getattr(graph, 'ramp_lanes', {}) or {}
        record.update(ranking=nested_treated(eligible, seed, len(eligible)), asked=[dict(slot=r['slot'], edge=r['edge']) for r in out], eligible=len(eligible),
                      treated_slots=sorted(treated),
                      # where each car starts, for the report's ramp vs mainline split (a ramp lane: one that gives
                      # way at a merge, and the lanes leading only to it; SandboxGraph.ramp_lanes)
                      start_group={r['slot']: 'ramp' if r['lane_id'] in ramp else 'mainline' for r in out})
        return out

    S.place = place
    return original


def apply_arm(box, arm):
    """The arm's settings on the sandbox driver, before its first step (the driver reads them when its episode
    starts: traffic/hivemind_driver.RuleExpert._start)."""
    hive = box.driver.hive
    box.env.hive_radio_off = False
    if arm in ('rule', PLAIN):
        hive['calls'] = False
        hive['gaps'] = None
    elif arm == 'hive':
        pass
    elif arm == 'hive-quiet':
        hive['loss'] = 1.                                       # every call message lost
        hive['silent'] = tuple(sorted(box.agents_all))          # ...and no car sends or hears one
        if hive.get('gaps'):
            hive['gaps'] = dict(hive['gaps'], status_loss=1.)   # every status message lost: leaders are 'silent'
        box.env.hive_radio_off = True
    else:
        raise ValueError(f'Unknown arm {arm}')
    return dict(calls=hive.get('calls'), gaps=hive.get('gaps'), loss=hive.get('loss'),
                silent=len(hive.get('silent') or ()))


# -------------------------------------------------------------------------------------------------- one cell

def run_cell(seed, share, arm, out, total=TOTAL, minutes=MINUTES, legs_per_trip=LEGS, behaviour='none',
             warmup_s=120., sample_s=5., exact_rewards=False, driver_hook=None, workers=0, exact_crossing=False, quiet=True):
    from experiments.goal_legs_run import behaviour_for
    from traffic import la_sandbox as S
    from traffic.goal_legs import GoalLegs, RoadMap
    from traffic.window_burden import WindowBurden

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    started = time.time()
    if not exact_crossing:
        from traffic import fast_crossing
        fast_crossing.install()      # bit-identical (tests/test_fast_crossing.py), about 2x on that function
    record = {}
    original = install_placement(S, share, seed, record)
    try:
        k = treated_count(share, total)
        box = S.Sandbox(out / 'scene', total=total, ours=min(k, S.NAMES), seed=seed, workers=workers)
        box.restart(total, min(k, S.NAMES), seed=seed)
    finally:
        S.place = original
    env = box.env
    treated = sorted(box.agents_all)
    arm_settings = apply_arm(box, arm) if treated else dict(note='share 0: no treated car')
    if not exact_rewards:
        skip_unused_reward_work(env)
    if treated:
        # every arm, plain included: an environment bug, not a layer (policy cars held at 45 mph on 60 mph lanes by
        # an entry kilometres ahead; traffic/merge_limit_ahead.py, documentation/readiness-v1.md)
        from traffic import merge_limit_ahead
        merge_limit_ahead.install(box)
    if driver_hook and treated and arm != PLAIN:
        # e.g. the route layer (traffic/route_guard:install) or the route layer with the cooperation layer's
        # wrapper (traffic/intent_coop:install): every policy arm gets it, so arms differ only in cooperation
        import importlib
        module, _, fn = driver_hook.partition(':')
        getattr(importlib.import_module(module), fn)(box)
    placed = sorted(env.states)
    untreated = sorted(set(placed) - set(treated))
    env.committed = set(untreated)                   # SUMO's cars: routed to their goals, not by the sandbox's shares
    roads = RoadMap(env.network, keep=box.manifest['circulating_edges'])
    starts = {r['vehicle_id']: (r['edge'], float(r['position'])) for r in env.sandbox_rows}
    graph, route_rng = env.graph, random.Random(f'goal-legs-lanes:{seed}')

    def lane_router(car, lane_id, plan):
        lane_id = lane_id or env.states[car]['lane_id']
        return graph.lane_route(lane_id, route_rng, env._keep, planned=plan, edges=max(S.ROUTE_EDGES, len(plan)))[0]

    # goals are drawn from (seed, car, leg): a car's id must not depend on the share, so goals go by place
    slot_of = {r['vehicle_id']: r['slot'] for r in env.sandbox_rows}
    legs = SlotGoalLegs(env.conn, roads, placed, seed, out, starts=starts, warmup_s=warmup_s, sample_s=sample_s,
                        early=treated, lane_router=lane_router, slot_of=slot_of, treated=treated)
    env.goal_plan = legs.plan_ahead
    # the cohort: every place asked for; one SUMO refused is a request that never enters
    final = {r['slot']: r for r in env.sandbox_rows}
    rows = [final.get(a['slot'], dict(slot=a['slot'], edge=a['edge'], vehicle_id=f"refused:{a['slot']}"))
            for a in record['asked']]
    # what every comparison of this seed must share (traffic/window_burden.paired refuses a pair that does not)
    import hashlib
    trip_goals = {slot_of[car]: [(g.edge, g.pos) for g in (legs.sequences[car][k] for k in range(legs_per_trip))]
                  for car in placed}
    inputs = dict(seed=seed, total=total, H_s=minutes * 60., legs_per_trip=legs_per_trip,
                  network_sha=hashlib.sha256(Path(env.network).read_bytes()).hexdigest()[:16],
                  places_sha=hashlib.sha256(json.dumps(sorted((a['slot'], a['edge']) for a in record['asked']))
                                            .encode()).hexdigest()[:16],
                  starts_sha=hashlib.sha256(json.dumps(sorted((slot_of[c], *starts[c]) for c in placed))
                                            .encode()).hexdigest()[:16],
                  goals_sha=hashlib.sha256(json.dumps(sorted(trip_goals.items())).encode()).hexdigest()[:16],
                  events='none')
    burden = WindowBurden(rows, placed, treated, legs=legs_per_trip, inputs=inputs,
                          labels=dict(arm=arm if treated else 'none', share=share))
    burden.goals = {slot: g[-1] for slot, g in trip_goals.items()}
    legs.listeners.append(burden.on_leg)
    if arm == 'hive-quiet' and behaviour.endswith(':IntentCoopPolicy'):
        behaviour += 'Silent'      # traffic/intent_coop's radio-off class: same windows and counts, nobody helps
    layer = behaviour_for(behaviour, env, legs, seed) if treated and arm not in ('rule', PLAIN) else None
    if layer is not None and arm == 'hive-quiet':
        layer.comm = False         # any other layer: told its radio is off (and env.hive_radio_off is True)
    from traffic.sweep_safety import FleetSafety
    safety = FleetSafety(env.conn, treated)
    if quiet:
        from traffic import quiet_mode
        quiet_mode.install(box, layer)   # debug output and unread report copies off; driving unchanged
    H = minutes * 60.
    steps = int(round(H / .1))
    setup_s = time.time() - started
    t0 = time.time()
    for _ in range(steps):
        box.step()
        if layer is not None:
            layer.tick()
        t = round(env.time - env.start_time, 1)
        legs.tick(t, env.states)
        burden.tick(t, env.conn)
        safety.tick(t)
    run_s = time.time() - t0
    if layer is not None and hasattr(layer, 'write'):
        from traffic import quiet_mode
        quiet_mode.finish(layer)         # the layer's own summary (intent_coop.json) at the window's end, quiet or not
    score = burden.close(H, out)
    extra = dict(runner='experiments/share_sweep.py', scene='la-sandbox', share=share, arm=arm,
                 behaviour=behaviour if layer is not None else 'none',
                 driver_hook=driver_hook if treated and arm != PLAIN else None,
                 layer_counts=dict(getattr(layer, 'counts', {}) or {}), arm_settings=arm_settings,
                 eligible_places=record['eligible'], minutes=minutes, legs_per_trip=legs_per_trip,
                 setup_s=round(setup_s, 1), run_s=round(run_s, 1), ms_per_step=round(1000. * run_s / steps, 1), workers=workers,
                 fast_crossing=not exact_crossing, quiet=quiet,
                 sumo_collisions_total=int(env.stats.get('collisions', 0)),
                 sumo_teleports=int(env.stats.get('teleports', 0)), safety=safety.summary(),
                 policy_car_log=_policy_log(box), radio=_radio_log(box.driver), burden=score)
    summary = legs.close(t_end=H, extra=extra)
    (out / 'treated.json').write_text(json.dumps(record['treated_slots']) + '\n', encoding='utf-8')
    (out / 'groups.json').write_text(json.dumps(record['start_group'], sort_keys=True) + '\n', encoding='utf-8')
    (out / 'assignment.json').write_text(json.dumps(dict(
        rule='sorted eligible places, random.Random(f"{SALT}:assign:{seed}").shuffle, first k treated', salt=SALT,
        seed=seed, k=len(treated), N=total, ranking=record['ranking'])) + '\n', encoding='utf-8')
    box.close()
    return summary


def skip_unused_reward_work(env):
    """The sweep's one speed-up. Each step the environment works out, for every policy car, the gap plan after the
    step (`_successor_plan`), only to grade a training reward (v04's gap_preparation term, nonzero only for cars on
    a ramp: `merge_agents`). Nothing a driver reads depends on it (tests/test_share_sweep.py checks that a scene
    drives the same with and without). Profiled at 600 cars, 150 policy cars: 55% of a step. Here it is worked
    out for ramp cars only, so their reward terms are as before and every other car's is 0."""
    plan = env._successor_plan

    def successor(agent, state):
        return plan(agent, state) if agent in env.merge_agents else dict(potential=0.)

    env._successor_plan = successor


def _policy_log(box):
    """The sandbox's own car log for the treated cars (traffic/live_carlog.py): what its driver asked for and what the
    environment's guard overrode."""
    log = getattr(box, 'carlog', None)
    if log is None or not box.agents_all or type(log).__name__ == 'NullCarLog':
        return None            # quiet mode (traffic/quiet_mode.py) keeps no per-car log; safety comes from FleetSafety
    c = log.summary()
    keep = ('car_steps', 'hard_brakes', 'jerk_over_10', 'overrides', 'safety_overrides', 'safety_override_share',
            'stopped_free', 'lane_rejected', 'accel_p01_p50_p99', 'jerk_p01_p50_p99')
    return {k: c[k] for k in keep if k in c}


def _radio_log(driver):
    """What the cooperative layer did, to check an arm is what it says: messages by kind, calls opened, and the
    close-following decisions (short gap behind a talking car vs silent)."""
    ch, m = getattr(driver, 'channel', None), getattr(driver, 'measure', None)
    return dict(messages=dict(ch.counts) if ch is not None else None,
                calls=(len(m.calls) + len(m.live)) if m is not None else None,
                close=dict(getattr(driver, '_close_log', {}) or {}))


def _slot_goal_legs():
    from traffic.goal_legs import GoalLegs, GoalSequence

    class SlotGoalLegs(GoalLegs):
        """GoalLegs with every car's goals drawn by its place, not its id (agent_i / sumo_k change with the share),
        and 'kind' telling treated from untreated cars."""

        def __init__(self, conn, roads, hive, seed, out, *, slot_of, treated, **kw):
            self._slot_of, self._treated = slot_of, frozenset(treated)
            super().__init__(conn, roads, hive, seed, out, **kw)
            self.sequences = {car: GoalSequence(roads, seed, slot_of[car], *kw['starts'][car],
                                                min_m=self.sequences[car].min_m, max_m=self.sequences[car].max_m,
                                                notice=getattr(self.sequences[car], 'notice', None))
                              for car in self.sequences}

        def _book(self, car):
            b = super()._book(car)
            b.kind = 'hivemind' if car in self._treated else 'regular'
            return b

    return SlotGoalLegs


def SlotGoalLegs(*a, **kw):
    return _slot_goal_legs()(*a, **kw)


# -------------------------------------------------------------------------------------------------- the sweep

def cells(seeds, shares, arms):
    out = []
    for seed in seeds:
        for share in shares:
            for arm in (('none',) if share == 0 else arms):
                out.append((seed, share, arm))
    return out


def cell_dir(tag, seed, share, arm):
    return OUT / tag / f'seed-{seed:02d}' / f'p{share:03d}' / arm


def estimate(n_cells, minutes, jobs, per_min=None):
    per_min = per_min or COST['sumo']
    cpu_min = n_cells * minutes * per_min
    return dict(cells=n_cells, cpu_hours=round(cpu_min / 60., 1), wall_hours=round(cpu_min / 60. / max(jobs, 1), 1),
                cpu_min_per_sim_min=per_min)


def ms_per_step(share, total):
    """Measured cost (MS_PER_STEP_600), linear in policy cars between the measured shares."""
    pts = sorted(MS_PER_STEP_600.items())
    for (s0, m0), (s1, m1) in zip(pts, pts[1:]):
        if s0 <= share <= s1:
            ms = m0 + (m1 - m0) * (share - s0) / (s1 - s0)
            break
    else:
        ms = pts[-1][1]
    return ms * total / 600.


def cost(cell_list, minutes, total, jobs):
    steps = minutes * 600.
    cpu_s = sum(steps * ms_per_step(share, total) / 1000. for _, share, _ in cell_list)
    return dict(cells=len(cell_list), cpu_hours=round(cpu_s / 3600., 1), jobs=jobs,
                wall_hours=round(cpu_s / 3600. / max(jobs, 1), 1))


def cmd_plan(a):
    c = cells(range(1, a.seeds + 1), a.shares, a.arms)
    print(json.dumps(dict(seeds=a.seeds, shares=a.shares, arms=a.arms, minutes=a.minutes, total=a.total,
                          legs=a.legs, behaviour=a.behaviour, driver_hook=a.driver_hook,
                          **cost(c, a.minutes, a.total, a.jobs),
                          source='MS_PER_STEP_600 (measured; see documentation/share-sweep-v01.md)'), indent=1))


def cmd_preset(a):
    """One command for a whole design: share-0 runs for the window, the window, the sweep at H, the report.
    `--dry-run` prints the steps and the cost and runs nothing."""
    p = dict(PRESETS[a.cmd])
    # overrides: more seeds (the atlas's pilot is 20), or another demand level (cars in the cohort); a demand level
    # gets its own tag, so levels never mix in one report
    for k in ('seeds', 'total'):
        if getattr(a, k, None):
            p[k] = getattr(a, k)
    tag = a.tag or (a.cmd if not getattr(a, 'total', None) else f"{a.cmd}-{p['total']}cars")
    win = argparse.Namespace(tag=f'{tag}-window', seeds=p['seeds'], shares=[0], arms=list(ARMS), total=p['total'],
                             minutes=p['window_minutes'], legs=p['legs'], jobs=a.jobs, behaviour='none',
                             driver_hook=None, finished=p['finished'])
    full = cells(range(1, p['seeds'] + 1), p['shares'], ARMS)
    print(json.dumps(dict(preset=a.cmd, tag=tag, **{k: v for k, v in p.items()},
                          window_step=cost(cells(range(1, p['seeds'] + 1), [0], ARMS), p['window_minutes'],
                                           p['total'], a.jobs),
                          sweep_if_H_10min=cost(full, 10., p['total'], a.jobs),
                          sweep_if_H_20min=cost(full, 20., p['total'], a.jobs)), indent=1), flush=True)
    if a.dry_run:
        return
    cmd_run(win)
    cmd_window(win)
    window = json.loads((OUT / win.tag / 'window.json').read_text())
    H = window['H_minutes']
    if H is None:
        raise SystemExit('No window: some share-0 seed did not finish 90% of trips; run the window step longer')
    sweep = argparse.Namespace(tag=tag, seeds=p['seeds'], shares=p['shares'], arms=list(ARMS), total=p['total'],
                               minutes=float(H), legs=p['legs'], jobs=a.jobs, **coop(a))
    print(json.dumps(dict(H_minutes=H, **cost(full, float(H), p['total'], a.jobs))), flush=True)
    cmd_run(sweep)
    sweep.alt = (round(p['alt'] * H, 2),)
    cmd_report(sweep)


def cmd_cell(a):
    s = run_cell(a.seed, a.share, a.arm, a.out, a.total, a.minutes, a.legs, a.behaviour, sample_s=a.sample_s,
                 exact_rewards=a.exact_rewards, driver_hook=a.driver_hook,
                 workers=a.workers, exact_crossing=a.exact_crossing, quiet=not a.verbose)
    print(json.dumps(s['burden'], indent=1))


def cmd_run(a):
    todo = [c for c in cells(range(1, a.seeds + 1), a.shares, a.arms)
            if not (cell_dir(a.tag, *c) / 'run.json').exists()]
    print(f'{len(todo)} cells to run, {a.jobs} at a time', flush=True)
    if todo:
        prepare_networks()      # once, before cells start in parallel (they would all build the same files at once)
    running = []
    for seed, share, arm in todo:
        while len(running) >= a.jobs:
            running = [p for p in running if p.poll() is None] or running
            if len(running) >= a.jobs:
                time.sleep(5)
        d = cell_dir(a.tag, seed, share, arm)
        d.mkdir(parents=True, exist_ok=True)
        log = open(d / 'cell.log', 'w')
        running.append(subprocess.Popen(
            [sys.executable, str(Path(__file__).resolve()), 'cell', '--seed', str(seed), '--share', str(share),
             '--arm', arm, '--out', str(d), '--total', str(a.total), '--minutes', str(a.minutes),
             '--legs', str(a.legs), '--behaviour', a.behaviour]
            + (['--driver-hook', a.driver_hook] if a.driver_hook else [])
            + (['--verbose'] if getattr(a, 'verbose', False) else []), stdout=log, stderr=subprocess.STDOUT, cwd=ROOT,
            env=dict(os.environ, OMP_NUM_THREADS='1')))
    for p in running:
        p.wait()
    a.alt = ()
    if getattr(a, 'shares', None) and any(s != 0 for s in a.shares):
        cmd_report(a)


def prepare_networks():
    """Build the sandbox's network files (and the derived reference, road model and route shares) once in this
    process. Every cell does this on its own when the files are missing; on a fresh checkout parallel cells would
    write the same files at the same time."""
    from traffic import la_sandbox as S
    S.sandbox_network(ROOT)
    S.priority_reference(ROOT)
    S.road_model_manifest(ROOT)
    S.route_shares(ROOT)


def _trips(d):
    with open(d / 'trips.csv', encoding='utf-8') as f:
        return {r['slot']: float(r['b_s']) for r in csv.DictReader(f)}


def _alt(a, base_dir, cell_dir_, n):
    """D at the second window(s), from the same runs (window_burden.burden_at)."""
    from traffic.window_burden import burden_at
    out = {}
    for m in getattr(a, 'alt', None) or ():
        H = 60. * m
        out[f'D_at_{m:g}min'] = round((burden_at(_rows(base_dir), H) - burden_at(_rows(cell_dir_), H)) / n, 3)
    return out


def _q(xs, q):
    xs = sorted(xs)
    if not xs:
        return None
    i = (len(xs) - 1) * q
    lo = int(math.floor(i))
    return xs[lo] + (xs[min(lo + 1, len(xs) - 1)] - xs[lo]) * (i - lo)


def _rows(d):
    with open(d / 'trips.csv', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def cmd_window(a):
    """The window H, chosen before any treated run (the atlas: from untreated clearance evidence): from the share-0
    runs of a tag (run long, e.g. --minutes 60), the first whole minute by which `--finished` of the trips are done
    in every seed. The sweep then runs at H; the report also scores at `--alt` (a second window) from the same runs."""
    runs = sorted((OUT / a.tag).glob('seed-*/p000/none/trips.csv'))
    if not runs:
        print('No share-0 runs under', OUT / a.tag)
        return
    per_seed = []
    for f in runs:
        done = sorted(float(r['finished_s']) for r in _rows(f.parent) if r['finished_s'] not in ('', None))
        n = len(_rows(f.parent))
        need = math.ceil(a.finished * n)
        per_seed.append(math.ceil(done[need - 1] / 60.) if len(done) >= need else None)
    ok = [m for m in per_seed if m is not None]
    out = dict(tag=a.tag, finished_target=a.finished, seeds=len(per_seed), minutes_by_seed=per_seed,
               H_minutes=max(ok) if len(ok) == len(per_seed) else None,
               note='None: some seed never reached the target within its run; run share 0 longer')
    (OUT / a.tag / 'window.json').write_text(json.dumps(out, indent=1) + '\n', encoding='utf-8')
    print(json.dumps(out, indent=1))


def cell_checks(d):
    """Do one cell's records add up, and was it safe? Returns (row, problems). Read from the cell's own files only."""
    problems = []
    if not (d / 'run.json').exists():
        return dict(cell=str(d.relative_to(OUT)), finished=0), ['no run.json (the cell did not finish: see cell.log)']
    run = json.loads((d / 'run.json').read_text())
    b = run['burden']
    trips = _rows(d)
    with open(d / 'legs.csv', encoding='utf-8') as f:
        legs = list(csv.DictReader(f))
    treated = set(json.loads((d / 'treated.json').read_text()))
    last = run['legs_per_trip'] - 1
    arrived_last = sum(r['leg'] == str(last) and r['status'] == 'arrived' for r in legs)
    finished = sum(r['state'] == 'finished' for r in trips)
    states = b['checks']['states']
    if len(trips) != b['requests']:
        problems.append(f"trips.csv has {len(trips)} rows for {b['requests']} requests")
    if sum(states.values()) != b['requests']:
        problems.append(f"trip states {states} do not add up to {b['requests']} requests")
    if finished != b['completed']:
        problems.append(f"{finished} finished trips in trips.csv, {b['completed']} in burden.json")
    if run['legs_per_trip'] == 1 and arrived_last < finished:
        problems.append(f'{finished} finished trips but only {arrived_last} arrived legs in legs.csv')
    if sum(r['treated'] == '1' for r in trips) != len(treated) or b['treated'] != len(treated):
        problems.append(f"treated cars: {len(treated)} drawn, {b['treated']} in burden.json")
    if not b['checks'].get('J_matches', False) or not b['comparison_valid']:
        problems.append('burden J does not match its parts, or the comparison is not valid')
    safety = run.get('safety') or {}
    collisions = int(safety.get('collisions', run.get('sumo_collisions_total', 0)))
    if collisions or run.get('sumo_collisions_total', 0):
        problems.append(f"{collisions} collisions ({safety.get('collision_events', [])[:3]})")
    if run.get('sumo_teleports', 0) or b.get('teleported', 0):
        problems.append(f"{run.get('sumo_teleports', 0)} teleports")
    stuck = sum((safety.get(k) or {}).get('cars_standing_over_60s', 0) for k in ('hivemind', 'regular'))
    if stuck:
        problems.append(f'{stuck} cars stood still for {LONG_STAND_S:g} s or more without moving (a jam or a deadlock)')
    if run.get('reroute_failures', 0):
        problems.append(f"{run['reroute_failures']} reroute failures")
    hm, rg, pl = safety.get('hivemind', {}), safety.get('regular', {}), run.get('policy_car_log') or {}
    row = dict(cell=str(d.relative_to(OUT)), seed=run['seed'], share=run['share'], arm=run['arm'], finished=1,
               cars=b['requests'], treated=len(treated), trips_done=b['completed'], arrivals=run['arrivals'],
               missed_splits=run['missed_splits'], collisions=collisions, teleports=run.get('sumo_teleports', 0),
               hm_hard_brakes_per_1k=hm.get('hard_brakes_per_1k'), hm_jerk_over_10_per_1k=hm.get('jerk_over_10_per_1k'),
               hm_peak_decel=hm.get('peak_decel_m_s2'),
               reg_hard_brakes_per_1k=rg.get('hard_brakes_per_1k'), reg_jerk_over_10_per_1k=rg.get('jerk_over_10_per_1k'),
               reg_peak_decel=rg.get('peak_decel_m_s2'),
               hm_longest_stand_s=hm.get('longest_stand_s'), reg_longest_stand_s=rg.get('longest_stand_s'),
               cars_standing_over_60s=stuck,
               policy_safety_override_share=pl.get('safety_override_share'),
               coop_asks=(run.get('layer_counts') or {}).get('asks', 0),
               coop_agreed=(run.get('layer_counts') or {}).get('agreed', 0),
               layer_counts=json.dumps(run.get('layer_counts') or {}, sort_keys=True),
               ms_per_step=run.get('ms_per_step'), ok=int(not problems))
    return row, problems


def cmd_check(a):
    """Every cell of a tag: records add up, no collision, no teleport. Writes checks.csv; exit 1 on any problem."""
    rows, bad = [], 0
    for d in sorted((OUT / a.tag).glob('seed-*/p*/*')):
        if not d.is_dir():
            continue
        row, problems = cell_checks(d)
        rows.append(row)
        for p in problems:
            bad += 1
            print(f'PROBLEM {row["cell"]}: {p}')
    if not rows:
        raise SystemExit(f'No cells under {OUT / a.tag}')
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(OUT / a.tag / 'checks.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    show = ('cell', 'trips_done', 'collisions', 'teleports', 'cars_standing_over_60s', 'hm_hard_brakes_per_1k', 'hm_jerk_over_10_per_1k',
            'reg_hard_brakes_per_1k', 'reg_jerk_over_10_per_1k', 'missed_splits', 'ok')
    print(' | '.join(show))
    for r in rows:
        print(' | '.join(str(r.get(k, '')) for k in show))
    print(f"{len(rows)} cells, {bad} problems; written {OUT / a.tag / 'checks.csv'}")
    if bad:
        raise SystemExit(1)


from traffic.sweep_safety import LONG_STAND_S   # noqa: E402

SMOKE = dict(seeds=1, shares=[0, 25, 50], total=300, minutes=3., legs=1)


def cmd_smoke(a):
    """The integration check in one command: one seed, shares 0/25/50, every arm plus the plain rule driver
    (no route layer, no cooperation) as the safety reference, a short window; then the report and the checks.
    Not a result: one seed, a few minutes."""
    p = dict(SMOKE, **{k: v for k, v in vars(a).items() if k in SMOKE and v is not None})
    run = argparse.Namespace(tag=a.tag, seeds=p['seeds'], shares=p['shares'], arms=list(ARMS) + [PLAIN],
                             total=p['total'], minutes=p['minutes'], legs=p['legs'], jobs=a.jobs, **coop(a))
    print(json.dumps(dict(smoke=p, tag=a.tag, arms=run.arms, **coop(a)), indent=1), flush=True)
    cmd_run(run)
    cmd_check(run)


def cmd_report(a):
    """Per seed: each (share, arm) against that seed's share 0 (paired: same cohort, same goals, same H)."""
    from traffic.window_burden import paired
    base_dir = OUT / a.tag
    rows = []
    for seed_dir in sorted(base_dir.glob('seed-*')):
        seed = int(seed_dir.name.split('-')[1])
        b0 = seed_dir / 'p000' / 'none'
        if not (b0 / 'burden.json').exists():
            continue
        base = json.loads((b0 / 'burden.json').read_text())
        t0 = _trips(b0)
        for d in sorted(seed_dir.glob('p*/*')):
            if not (d / 'burden.json').exists():
                continue
            s = json.loads((d / 'burden.json').read_text())
            c = paired(base, s)
            t = _trips(d)
            diff = [t[k] - t0[k] for k in t0]          # same car (place), this cell minus share 0: + is worse
            treated = set(json.loads((d / 'treated.json').read_text())) if (d / 'treated.json').exists() else set()
            groups = json.loads((d / 'groups.json').read_text()) if (d / 'groups.json').exists() else {}

            def worse(keys):
                xs = [t[k] - t0[k] for k in keys]
                return round(sum(x > .5 for x in xs) / len(xs), 4) if xs else None
            rows.append(dict(seed=seed, share=int(d.parent.name[1:]), arm=d.name, treated_share=s['treated_share'],
                             J_s=s['J_s'], J_per_request_s=s['J_per_request_s'], completed=s['completed'],
                             unfinished=s['requests'] - s['completed'], D_s_per_request=round(c['D_s_per_request'], 3),
                             x=round(c['x'], 5), percent=round(c['percent'], 3),
                             b_median_s=round(_q(list(t.values()), .5), 1), b_p90_s=round(_q(list(t.values()), .9), 1),
                             paired_median_s=round(_q(diff, .5), 2), paired_p90_s=round(_q(diff, .9), 2),
                             worse_off=round(sum(x > .5 for x in diff) / len(diff), 4),
                             untreated_worse_off=worse([k for k in t0 if k not in treated]),
                             treated_worse_off=worse([k for k in t0 if k in treated]),
                             ramp_worse_off=worse([k for k in t0 if groups.get(k) == 'ramp']) if groups else None,
                             mainline_worse_off=worse([k for k in t0 if groups.get(k) == 'mainline']) if groups else None,
                             ramp_cars=sum(v == 'ramp' for v in groups.values()) if groups else None,
                             valid=int(s['comparison_valid'] and base['comparison_valid']),
                             **_alt(a, b0, d, s['requests'])))
    if not rows:
        print('No finished cells under', base_dir)
        return
    with open(base_dir / 'cells.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summary = []
    for share, arm in sorted({(r['share'], r['arm']) for r in rows}):
        g = [r for r in rows if r['share'] == share and r['arm'] == arm]
        D = [r['D_s_per_request'] for r in g]
        half = t95(len(D)) * statistics.stdev(D) / math.sqrt(len(D)) if len(D) > 1 else None
        summary.append(dict(share=share, arm=arm, seeds=len(g), D_mean=round(statistics.mean(D), 2),
                            D_sd=round(statistics.stdev(D), 2) if len(D) > 1 else None,
                            D_ci95_low=round(statistics.mean(D) - half, 2) if half is not None else None,
                            D_ci95_high=round(statistics.mean(D) + half, 2) if half is not None else None,
                            b_p90_mean=round(statistics.mean(r['b_p90_s'] for r in g), 1),
                            D_median=round(_q(D, .5), 2), x_mean=round(statistics.mean(r['x'] for r in g), 5),
                            worse_off_mean=round(statistics.mean(r['worse_off'] for r in g), 4),
                            all_valid=all(r['valid'] for r in g)))
    with open(base_dir / 'summary.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    for r in summary:
        print(r)


def t95(n):
    """Two-sided 95% Student-t quantile for n seeds (n - 1 degrees of freedom): the seed is the unit."""
    table = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228,
             11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093,
             20: 2.086, 24: 2.064, 29: 2.045, 39: 2.023, 59: 2.001}
    df = max(n - 1, 1)
    return table.get(df) or table[min((k for k in table if k >= df), default=59)]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)

    def common(p):
        p.add_argument('--total', type=int, default=TOTAL)
        p.add_argument('--minutes', type=float, default=MINUTES, help='the window H, from t = 0')
        p.add_argument('--legs', type=int, default=LEGS, help='goal legs in one trip')
        p.add_argument('--behaviour', default='none', help='module:Class layer for the hive arms (goal_legs_run)')
        p.add_argument('--driver-hook', default=None, help='module:function(box) for every policy arm, e.g. the route '
                       'layer traffic.intent_coop:install')
        p.add_argument('--verbose', action='store_true', help='keep the debug output quiet mode drops: the per-car log '
                       '(policy-cars.jsonl.gz), the cooperation trace and its 30 s rewrites (traffic/quiet_mode.py)')

    def grid(p):
        p.add_argument('--seeds', type=int, default=SEEDS)
        p.add_argument('--shares', type=int, nargs='+', default=list(SHARES))
        p.add_argument('--arms', nargs='+', default=list(ARMS), choices=ARMS + (PLAIN,))
        p.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
        p.add_argument('--tag', default='v01')

    p = sub.add_parser('plan'); common(p); grid(p)
    p.add_argument('--cpu-per-sim-min', type=float, default=None)
    p = sub.add_parser('run'); common(p); grid(p)
    p = sub.add_parser('cell'); common(p)
    p.add_argument('--seed', type=int, required=True)
    p.add_argument('--share', type=int, required=True)
    p.add_argument('--arm', default='hive', choices=ARMS + ('none', PLAIN))
    p.add_argument('--out', required=True)
    p.add_argument('--sample-s', type=float, default=5., help='seconds between position samples of every car')
    p.add_argument('--workers', type=int, default=0, help="the sandbox's helper processes for policy cars' flow "
                   'contexts and gap plans (from 24 policy cars; not exactly the same commands as 0)')
    p.add_argument('--exact-crossing', action='store_true', help='the original crossing_deficit (slower)')
    p.add_argument('--exact-rewards', action='store_true', help='keep the training reward bookkeeping (slow)')
    p = sub.add_parser('report'); p.add_argument('--tag', default='v01')
    p.add_argument('--alt', type=float, nargs='*', default=(), help='second window(s), minutes, at most --minutes')
    for name in PRESETS:
        p = sub.add_parser(name, help=f'the {name} design, start to end (window, sweep, report)')
        p.add_argument('--tag', default=None)
        p.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
        p.add_argument('--dry-run', action='store_true', help='print the steps and the cost, run nothing')
        p.add_argument('--seeds', type=int, default=None, help='seeds (default: the preset\'s 10; the atlas pilot: 20)')
        p.add_argument('--total', type=int, default=None,
                       help='cars in the cohort, i.e. the demand level (default 600; e.g. 400 / 600 / 800 as 3 levels)')
    p = sub.add_parser('check', help='records add up, no collision, no teleport, safety and comfort per cell')
    p.add_argument('--tag', default='v01')
    p = sub.add_parser('smoke', help='integration check: 1 seed, shares 0/25/50, every arm + plain rule, then check')
    p.add_argument('--tag', default='smoke')

    p.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    for k in ('seeds', 'total', 'legs'):
        p.add_argument(f'--{k}', type=int, default=None)
    p.add_argument('--minutes', type=float, default=None)
    p.add_argument('--shares', type=int, nargs='+', default=None)
    p = sub.add_parser('window'); p.add_argument('--tag', default='v01')
    p.add_argument('--finished', type=float, default=.9, help='share of trips done by H in every share-0 seed')
    a = ap.parse_args()
    dict(plan=cmd_plan, run=cmd_run, cell=cmd_cell, report=cmd_report, window=cmd_window, check=cmd_check,
         smoke=cmd_smoke,
         **{name: cmd_preset for name in PRESETS})[a.cmd](a)


if __name__ == '__main__':
    main()
