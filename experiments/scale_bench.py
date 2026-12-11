"""How the LA sandbox scales with the number of policy cars: step time, memory, and how safely the cars drive.

Runs one share-sweep cell (experiments/share_sweep.py run_cell, the same scene, arm, route layer and cooperation
layer) with the sandbox's step wrapped to record, at every 0.1 s step:

- wall time of the step, split into the driver's decisions, the environment's step (observations, gap plans,
  SUMO), the route upkeep (loop_tick + trips) and the rest of the cell (cooperation layer, goal legs, J ledger);
- peak resident memory;
- every car's acceleration, from which hard braking (<= -4.5 m/s^2), jerk (|da/dt| over 10 m/s^3) and standing
  (under 0.1 m/s) are counted, policy cars and SUMO's cars apart;
- SUMO's contacts and teleports.

Nothing it records changes the driving: it reads env.states after the step.

    python experiments/scale_bench.py --total 2000 --share 100 --seconds 30 --out outputs/scale/t2000_p100
"""
import argparse
import hashlib
import json
import resource
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

HARD_BRAKE = -4.5        # m/s^2, the sandbox's own hard-brake line (traffic/live_loop.py)
JERK = 10.               # m/s^3, the car log's jerk line (jerk_over_10)
STAND_MPS = .1
STAND_S = 30.            # the sandbox check's "stood over 30 s"
DT = .1


class Probe:
    def __init__(self):
        self.t = dict(decide=0., env_step=0., routes=0., step_total=0.)
        self.steps = 0
        self.prev_acc = {}
        self.stand = {}
        self.longest_stand = {}
        self.k = {side: dict(car_steps=0, hard_brake=0, jerk_over=0, max_decel=0., max_jerk=0., hard_cars=set(),
                             stood_over=set()) for side in ('policy', 'sumo')}
        self.step_ms = []
        self.contacts = []
        self.seen = set()
        self.digest = hashlib.sha256()     # every car's whole state after every step: identical driving <=> same digest
        self.digests = []

    def record(self, states, ours):
        step = hashlib.sha256(repr(sorted((vid, sorted(s.items())) for vid, s in states.items())).encode())
        self.digests.append(step.hexdigest()[:16])
        self.digest.update(step.digest())
        for vid, s in states.items():
            side = 'policy' if vid in ours else 'sumo'
            k = self.k[side]
            a = s['acceleration']
            k['car_steps'] += 1
            if a <= HARD_BRAKE + 1e-6:
                k['hard_brake'] += 1
                k['hard_cars'].add(vid)
            k['max_decel'] = min(k['max_decel'], a)
            p = self.prev_acc.get(vid)
            if p is not None:
                j = abs(a - p) / DT
                if j > JERK:
                    k['jerk_over'] += 1
                if j > k['max_jerk']:
                    k['max_jerk'] = j
            self.prev_acc[vid] = a
            if s['speed'] < STAND_MPS:
                t = self.stand[vid] = self.stand.get(vid, 0.) + DT
                if t > self.longest_stand.get(vid, 0.):
                    self.longest_stand[vid] = t
                if t > STAND_S:
                    k['stood_over'].add(vid)
            else:
                self.stand[vid] = 0.

    def summary(self, ours):
        out = {}
        for side, k in self.k.items():
            n = max(k['car_steps'], 1)
            out[side] = dict(car_steps=k['car_steps'], hard_brake_steps=k['hard_brake'],
                             hard_brake_per_1000_car_s=round(1000. * k['hard_brake'] / (n * DT), 3),
                             cars_with_hard_brake=len(k['hard_cars']),
                             jerk_over_10_steps=k['jerk_over'],
                             jerk_over_10_per_1000_car_s=round(1000. * k['jerk_over'] / (n * DT), 3),
                             max_decel=round(k['max_decel'], 2), max_jerk=round(k['max_jerk'], 1),
                             cars_stood_over_30s=len(k['stood_over']),
                             longest_stand_s=round(max((t for v, t in self.longest_stand.items()
                                                        if (v in ours) == (side == 'policy')), default=0.), 1))
        return out


def install(S, probe, warm=10):
    original_step = S.Sandbox.step
    clock = time.perf_counter
    env_cls = S.SandboxEnv
    orig_env_step, orig_tick, orig_trips = env_cls.step, env_cls.loop_tick, env_cls.trips

    def env_step(self, actions):
        t0 = clock()
        try:
            return orig_env_step(self, actions)
        finally:
            if probe.steps >= warm:
                probe.t['env_step'] += clock() - t0

    def loop_tick(self):
        t0 = clock()
        try:
            return orig_tick(self)
        finally:
            if probe.steps >= warm:
                probe.t['routes'] += clock() - t0

    def trips(self):
        t0 = clock()
        try:
            return orig_trips(self)
        finally:
            if probe.steps >= warm:
                probe.t['routes'] += clock() - t0

    def step(self):
        t0 = clock()
        result = original_step(self)
        dt = clock() - t0
        probe.steps += 1
        if probe.steps > warm:
            probe.t['step_total'] += dt
            probe.step_ms.append(1000. * dt)
        t1 = clock()
        probe.record(self.env.states, probe.ours)
        if getattr(self.env, 'collisions', None):
            for c in self.env.conn.simulation.getCollisions():
                seen = (c.collider, c.victim, round(c.pos, 1))     # libsumo can hand back an earlier contact again
                if seen in probe.seen:
                    continue
                probe.seen.add(seen)
                probe.contacts.append(dict(t=round(self.env.time, 1), collider=c.collider, victim=c.victim,
                                           type=c.type, lane=c.lane, pos=round(c.pos, 1),
                                           collider_speed=round(c.colliderSpeed, 2), victim_speed=round(c.victimSpeed, 2)))
        if probe.steps % 10 == 0:
            print(f'step {probe.steps} t={self.env.time:.1f} last {1000. * (clock() - t0):.0f} ms', file=sys.stderr, flush=True)
        if probe.steps > warm:
            probe.t['probe'] = probe.t.get('probe', 0.) + clock() - t1
        return result

    env_cls.step, env_cls.loop_tick, env_cls.trips = env_step, loop_tick, trips
    S.Sandbox.step = step


def without(names):
    """Put back the code as it was before each named speed-up (for timing only; tests/test_scale.py shows each
    gives the same answers)."""
    import math
    from traffic import la_sandbox as S, live_loop as L
    from traffic.i110_policy_interface import LaneGraph
    if 'cull' in names:
        S.FAR_MERGE_M = None
    if 'gapplan' in names:
        S.FAST_GAP_PLAN = False
    if 'prefilter' in names:
        S.PAIR_PREFILTER = False
    if 'allowed' in names:
        S.SandboxGraph.allowed = LaneGraph.allowed
    if 'progress' in names:
        S._install_signed_progress = lambda: None
    if 'distances' in names:
        install = L.cache_lane_graph

        def cache_lane_graph(graph):
            fresh = getattr(graph, '_live_cache', None) is None
            install(graph)
            if not fresh:
                return
            search = graph._live_original['distances']

            def distances(lid, position, route, *, forward=True, limit=math.inf):
                if lid not in graph.lanes or not math.isfinite(position) or position < 0:
                    raise ValueError('Unknown lane or invalid front-bumper lane position')
                key = (lid, tuple(route), bool(forward))
                base = graph._live_distances.get(key)
                if base is None:
                    zero = 0. if forward else graph.lanes[lid]['length']
                    base = graph._live_distances[key] = tuple(search(lid, zero, route, forward=forward).items())
                shift = -position if forward else -(graph.lanes[lid]['length'] - position)
                out = {}
                for target, distance in base:
                    value = distance + shift
                    if target == lid or value <= limit:
                        out[target] = value
                return out
            graph.distances = distances
        L.cache_lane_graph = cache_lane_graph
        S.cache_lane_graph = cache_lane_graph


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--total', type=int, default=2000)
    p.add_argument('--share', type=int, default=100)
    p.add_argument('--seconds', type=float, default=30.)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--arm', default='hive')
    p.add_argument('--out', required=True)
    p.add_argument('--plain', action='store_true', help='no route layer, no cooperation layer')
    p.add_argument('--exact-crossing', action='store_true')
    p.add_argument('--without', nargs='*', default=(), choices=('allowed', 'distances', 'progress', 'prefilter', 'gapplan', 'cull'),
                   help='turn off speed-ups of scale-stress-v01 for a before/after timing (driving is the same)')
    p.add_argument('--workers', type=int, default=0, help="the sandbox's helper processes (la_sandbox.WORKERS)")
    p.add_argument('--no-lane-claims', action='store_true', help='la_sandbox.LANE_CLAIMS off (driving as before it)')
    a = p.parse_args()
    without(a.without)
    if a.no_lane_claims:
        from traffic import la_sandbox
        la_sandbox.LANE_CLAIMS = False

    from experiments import share_sweep as SW
    from traffic import la_sandbox as S
    probe = Probe()
    probe.ours = set()
    install(S, probe)
    orig_restart = S.Sandbox.restart

    def restart(self, *args, **kw):
        r = orig_restart(self, *args, **kw)
        probe.ours = set(self.agents_all)
        probe.env = self.env
        return r
    S.Sandbox.restart = restart

    hook = None if a.plain else 'traffic.intent_coop:install'
    beh = 'none' if a.plain else 'traffic.intent_coop:IntentCoopPolicy'
    wall = time.time()
    summary = SW.run_cell(a.seed, a.share, a.arm, a.out, total=a.total, minutes=a.seconds / 60., legs_per_trip=1,
                          behaviour=beh, driver_hook=hook, exact_crossing=a.exact_crossing,
                          workers=a.workers)
    wall = time.time() - wall
    run = json.loads((Path(a.out) / 'run.json').read_text())
    n = max(len(probe.step_ms), 1)
    ms = sorted(probe.step_ms)
    cell_ms = run['ms_per_step']
    bench = dict(total=a.total, share=a.share, policy_cars=len(probe.ours), seconds=a.seconds, seed=a.seed,
                 arm=a.arm, layers=not a.plain, without=list(a.without), setup_s=run['setup_s'],
                 ms_per_step_cell=cell_ms,
                 ms_per_step_sandbox=round(sum(probe.step_ms) / n, 1),
                 ms_p50=round(ms[len(ms) // 2], 1) if ms else None, ms_p95=round(ms[int(.95 * len(ms))], 1) if ms else None,
                 split_ms=dict(decide=round(1000. * (probe.t['step_total'] - probe.t['env_step'] - probe.t['routes']) / n, 1),
                               env_step=round(1000. * probe.t['env_step'] / n, 1),
                               routes=round(1000. * probe.t['routes'] / n, 1),
                               outside_sandbox=round(cell_ms - sum(probe.step_ms) / n - 1000. * probe.t.get('probe', 0.) / n, 1),
                               probe=round(1000. * probe.t.get('probe', 0.) / n, 1)),
                 ms_per_policy_car=round(cell_ms / max(len(probe.ours), 1), 2),
                 real_time_factor=round(100. / cell_ms, 3),
                 peak_rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024., 0),
                 contacts=run['sumo_collisions_total'], teleports=run['sumo_teleports'],
                 safety=probe.summary(probe.ours), contact_events=probe.contacts,
                 loop={k: v for k, v in getattr(probe.env, '_loop', {}).items() if isinstance(v, int)},
                 lane_claims=S.LANE_CLAIMS, workers=a.workers, wall_s=round(wall, 1),
                 cull_counts=dict(__import__('traffic.far_merge_cull', fromlist=['COUNTS']).COUNTS),
                 pair_counts=dict(__import__('traffic.pair_prefilter', fromlist=['COUNTS']).COUNTS),
                 driving_sha=probe.digest.hexdigest()[:32], steps_hashed=len(probe.digests))
    (Path(a.out) / 'driving_digests.txt').write_text('\n'.join(probe.digests) + '\n')
    (Path(a.out) / 'bench.json').write_text(json.dumps(bench, indent=1) + '\n')
    print(json.dumps(bench, indent=1))


if __name__ == '__main__':
    main()
