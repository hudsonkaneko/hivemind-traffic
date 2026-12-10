"""The learned driver (or its teacher) at an LA ramp with PhysX moving the policy cars: the test the user asked for
after the SUMO goal (documentation/learned-driver-goal-v01.md, sections 14 and 18). PHYSICS for the policy cars,
SUMO for every other car; not part of the SUMO goal and nothing here is tuned on its confirmation sets.

    python experiments/learned_driver_physics.py --corridor adams --seed 873 --name physics/rule-adams-s873
    python experiments/learned_driver_physics.py --corridor adams --seed 873 --name physics/d10-adams-s873 \
        --network outputs/learned-driver/nets/d10-wide.npz
    python experiments/learned_driver_physics.py --corridor adams --seed 873 --name physics/check-ideal \
        --controller ideal --seconds 20            # code check: SUMO only, no Isaac, NOT physics

What is 3D and what is 2D: the 24 policy cars are PhysX vehicles on the 3D LA road (the rounded copy by default),
tracked by the physics server's C3 controller (traffic/live_physics.py, scripts/live_physics_server.py, unchanged).
Everything that decides stays 2D, as in SUMO: each step a car's pose is mapped back to a lane and a position along
it, and the environment's guard, the rule driver's cooperative layer and the network read only that.

The scene differs from the physics runs made before (documentation/ramp-driver-v01.md): `--merge zipper` (default)
gives the merge node and the teacher `rule:hivemind-v20-ramp` of the SUMO scene the network was fitted in, which
had not been driven in physics; `--merge priority` is the setup those runs used (driver v09-ramp).
`--profiles live` (default) gives SUMO's cars the SUMO scene's driver settings; `benchmark` the physics runs'.
`--put-backs physics` (default) keeps the physics scene's put-backs (no wait for room); `sumo` switches on the
waits the SUMO scene has, which had not been run in physics either. One Isaac process at a time.

traffic/live_physics.py was written before the zipper merge and is not edited here, so three things are carried
by classes of this file (found by reading, December 10, 2026; the stock physics scene has the first fault too):
the corridor loop is told which network gives the yield entries (`entries_from`), the physics lane graph can be
rebuilt by traffic/la_live.declare_ramp_entries, and the physics server is handed the corridor's network as cut
(the rounded road's manifest is pinned to it; only the merge node's type differs in the zipper copy).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
import time
from functools import partial
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from experiments import learned_driver_run as R            # noqa: E402

PHYSX_BODY_M = (5.0, 2.21)    # the vehicle package's body (length, width); the SUMO shadow's front bumper is its front
SUMO_BODY_M = (4.8, 1.8)      # SUMO's cars: traffic/highway_v05_demand's length, SUMO's default width
NEAR_M = 9.                   # two cars whose front points are farther apart than this are not measured
NOT_GUARD = {'native_realization_unattributed', 'emergency_braking_observed', 'native_lane_request_refused',
             'native_lane_maneuver_interrupted'}        # recorded with an override, but not the guard changing a command
MADE = []                     # physics servers started by this process, closed if the scene fails while being built


def scene_class(merge, profiles, put_backs):
    """traffic.live_physics' LA physics scene with the merge node, SUMO driver settings and put-backs chosen here.
    New classes only: no file under traffic/ is changed."""
    import traffic.live_physics as LP
    from traffic.la_live import LaPolicyLoop
    from traffic.live_loop import LIVE_MERGE_PROFILES, LiveLoop
    base = LP.la_physics_loop_class()

    class Graph(LP.PhysicalEgoLaneGraph):
        """Can be rebuilt from (network, through lanes) alone, as declare_ramp_entries rebuilds a lane graph to read
        the yield entries of the corridor as cut; the environment itself still passes both keywords."""

        def __init__(self, network, through_lanes, *, physical=(), maneuvering=lambda agent: False):
            super().__init__(network, through_lanes, physical=physical, maneuvering=maneuvering)

    LP.PhysicalEgoLaneGraph = Graph        # LivePhysicsEnv looks the name up in its module when it is built

    class Waiting(LP._LazyFleetEnv):
        put_back_wait = True               # the SUMO scene's put-backs (traffic/live_loop.py)

    class Entries(LiveLoop):
        """Sits between LivePhysicsLoop and LiveLoop: LivePhysicsLoop.__init__ does not pass `entries_from` on."""

        def __init__(self, out, **kwargs):
            super().__init__(out, entries_from=self._entries_from, **kwargs)

    class Fleet(LP.LivePhysicsLoop, Entries):
        human_profiles = LIVE_MERGE_PROFILES if profiles == 'live' else None

        def __init__(self, out, *, owner, entries_from=None, **kwargs):
            self._entries_from = entries_from
            super().__init__(out, physics=min(owner.physics_count, int(kwargs.get('ours', 1))),
                             fleet=owner.shared_fleet, controller=owner.physics_controller, road=owner.physics_road,
                             **kwargs)
            self.own_fleet = False

        def _make_fleet(self, env):
            if self.controller == 'ideal' or self.entries_reference is None:
                fleet = super()._make_fleet(env)
            else:                          # the corridor as cut: the road's manifest is pinned to that network
                network = Path(self.entries_reference)
                manifest = network.parent / 'corridor-manifest.json'
                pinned = json.loads(LP.road_files(self.road, network, manifest)[1].read_text(encoding='utf-8'))
                if pinned.get('network_sha256') != hashlib.sha256(network.read_bytes()).hexdigest():
                    raise SystemExit(f'the road manifest for {self.road} does not belong to {network}')
                fleet = LP.FleetDriver(self.out_path / 'physics', network=network, manifest=manifest,
                                       slots=self.physics_count, controller=self.controller, road=self.road)
            MADE.append(fleet)
            return fleet

        def restart(self, total, ours, seed=None):
            if put_backs != 'sumo':
                return super().restart(total, ours, seed)
            base_pool, original = self.base, self.base.env_for

            def env_for(cfg, row, directory, env_class=None, **extra):
                return original(cfg, row, directory, env_class=Waiting, **extra)
            base_pool.env_for = env_for
            try:
                return super().restart(total, ours, seed)
            finally:
                base_pool.env_for = original

    class Scene(base):
        merge_node = merge

        def restart(self, total, ours, seed=None):
            self._LiveLoop = partial(Fleet, owner=self)
            result = LaPolicyLoop.restart(self, total, ours, seed)
            self.shared_fleet = self.policy.fleet
            return result

    return Scene


def _body(pose, physx):
    """A car's body rectangle from its SUMO pose (x, y of the front bumper's centre, angle clockwise from north)."""
    x, y, angle = pose
    length, width = PHYSX_BODY_M if physx else SUMO_BODY_M
    fx, fy = math.sin(math.radians(angle)), math.cos(math.radians(angle))        # forward
    sx, sy = fy, -fx                                                             # to the right
    return [(x - a * fx + b * sx, y - a * fy + b * sy)
            for a, b in ((0., -width / 2), (0., width / 2), (length, width / 2), (length, -width / 2))]


def _apart(p, q):
    """Distance between two rectangles (m); 0 when they overlap."""
    def point_segment(px, py, ax, ay, bx, by):
        dx, dy = bx - ax, by - ay
        t = max(0., min(1., ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy or 1.)))
        return math.hypot(px - ax - t * dx, py - ay - t * dy)

    separated = False
    for poly in (p, q):                    # a separating axis along an edge normal: they do not overlap
        for i in range(4):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % 4]
            nx, ny = by - ay, ax - bx
            a, b = [nx * x + ny * y for x, y in p], [nx * x + ny * y for x, y in q]
            separated |= max(a) < min(b) or max(b) < min(a)
    if not separated:
        return 0.
    return min(min(point_segment(px, py, *b[i], *b[(i + 1) % 4]) for px, py in a for i in range(4))
               for a, b in ((p, q), (q, p)))


def clearance(poses, physics_cars):
    """Least body-to-body distance for every pair with a policy car in it, from the poses SUMO holds (a PhysX car's
    shadow is put at its measured pose each step). SUMO's own collision report covers a smaller box than the PhysX
    body and SUMO's cars have no colliders in PhysX, so this is the check on 'no collision' under physics."""
    kinds = {'ours-ours': dict(least_m=None, touching_steps=0), 'ours-sumo': dict(least_m=None, touching_steps=0)}
    closest = []
    for t, cars in poses:
        mine = [c for c in cars if c.startswith('agent_')]
        for a in mine:
            ax, ay, _ = cars[a]
            for b, (bx, by, _) in cars.items():
                if b == a or (b.startswith('agent_') and b < a) or abs(ax - bx) > NEAR_M or abs(ay - by) > NEAR_M:
                    continue
                d = _apart(_body(cars[a], a in physics_cars), _body(cars[b], b in physics_cars))
                k = kinds['ours-ours' if b.startswith('agent_') else 'ours-sumo']
                k['least_m'] = d if k['least_m'] is None else min(k['least_m'], d)
                k['touching_steps'] += d <= 0.
                if d < .5:
                    closest.append((round(d, 3), t, a, b))
    for k in kinds.values():
        k['least_m'] = None if k['least_m'] is None else round(k['least_m'], 3)
    pairs = {}
    for d, t, a, b in closest:             # each pair once, at its closest
        if (a, b) not in pairs or d < pairs[a, b][0]:
            pairs[a, b] = (d, t)
    kinds['pairs_under_half_m'] = [dict(cars=[a, b], least_m=d, t=t)
                                   for (a, b), (d, t) in sorted(pairs.items(), key=lambda kv: kv[1])][:40]
    return kinds


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--corridor', required=True, choices=('adams', 'centre', 'pasadena', 'nwloop'))
    p.add_argument('--seed', type=int, required=True)
    p.add_argument('--name', required=True, help='run folder under outputs/learned-driver')
    p.add_argument('--network', help='a fitted network (.npz); without it the rule driver drives')
    p.add_argument('--seconds', type=float, default=180.)
    p.add_argument('--total', type=int, default=1500)
    p.add_argument('--ours', type=int, default=24)
    p.add_argument('--merge', default='zipper', choices=('zipper', 'priority'))
    p.add_argument('--profiles', default='live', choices=('live', 'benchmark'))
    p.add_argument('--put-backs', default='physics', choices=('physics', 'sumo'))
    p.add_argument('--road', default='smooth')
    p.add_argument('--controller', default='c3', help="'ideal': exact commands, no Isaac (a code check, not physics)")
    p.add_argument('--bias-start', default='carry', choices=('zero', 'carry'))
    p.add_argument('--keep-going', action='store_true', help='do not end the run at a collision of a network car')
    args = p.parse_args(argv)
    os.chdir(ROOT)
    R.low_priority()
    from experiments import live_merge_check as C, live_slowdowns as S
    import traffic.live_physics as LP
    from traffic.live_loop import DRIVER, ZIPPER_DRIVER
    g = R.geometry(args.corridor)
    R.apply_geometry(C, g)
    out = R.OUT / args.name
    if out.exists():
        p.error('use a fresh run folder')
    out.mkdir(parents=True)
    LP.BIAS_START = args.bias_start
    started = time.perf_counter()
    scene = policy = hook = None
    collisions, rows, poses, stopped, failure, health = None, [], [], None, None, {}
    guard, seen_infos = dict(decisions=0, overrides=0, guard=0, guard_not_comfort=0), None
    counts, driver_name, conflict, put_back, physics_cars, setup_s = {}, None, None, {}, set(), None
    try:
        scene = scene_class(args.merge, args.profiles, args.put_backs)(
            out / 'run', total=args.total, ours=args.ours, seed=args.seed, physics=args.ours,
            controller=args.controller, road=args.road, corridor=args.corridor)
        policy = scene.policy
        wanted = ZIPPER_DRIVER if args.merge == 'zipper' else DRIVER
        entries = getattr(policy.env.graph, 'yield_entries', None) or {}
        wrong = [] if policy.driver_name == wanted else [f'driver {policy.driver_name}, not {wanted}']
        if args.merge == 'zipper' and not (entries and all(e.get('zipper') for e in entries.values())):
            wrong.append('no yield entries declared on the zipper network')
        if bool(policy.env.put_back_wait) != (args.put_backs == 'sumo'):
            wrong.append(f'put_back_wait is {policy.env.put_back_wait}')
        if wrong:
            raise RuntimeError('not the scene asked for: ' + '; '.join(wrong))
        physics_cars = set(policy.P_AGENTS[:args.ours]) if args.controller != 'ideal' else set()
        hook_args = argparse.Namespace(network=args.network, cars=None, probability=1., seed=args.seed,
                                       no_samples=False, near=False, road=False, scene=True)
        hook = R._hook(hook_args, policy.driver, lambda a: policy.obs[a], policy.P_AGENTS[:args.ours])
        collisions = R._Collisions(hook)
        setup_s = time.perf_counter() - started
        print(f'scene ready in {setup_s:.1f} s: driver {policy.driver_name}, entries {sorted(entries)}, '
              f'put_back_wait {policy.env.put_back_wait}, fleet {policy.fleet.describe()}', flush=True)
        for k in range(int(args.seconds * 10)):
            scene.step()
            env = policy.env
            t = round(env.time, 1)
            for car, state in env.states.items():
                rows.append((t, car, state['lane_id'], round(state['lane_position'], 1),
                             round(state['speed'], 2), round(state.get('acceleration', 0.), 2)))
            poses.append((t, {car: (state['x'], state['y'], state['angle']) for car, state in env.states.items()}))
            infos = getattr(env, 'last_infos', None)
            if infos and infos is not seen_infos:           # one dict per decision step; an unchanged one is stale
                seen_infos = infos
                for info in infos.values():
                    causes = set(info.get('override_causes') or ()) - NOT_GUARD
                    guard['decisions'] += 1
                    guard['overrides'] += bool(info.get('override'))
                    guard['guard'] += bool(info.get('override') and causes)
                    guard['guard_not_comfort'] += bool(info.get('override') and causes - {'comfort_rate_limit'})
            if collisions.read(env) and not args.keep_going:
                stopped = 'collision'
                break
            if k % 100 == 0:
                print(f't={k / 10:.1f} counts={dict(policy.counts)} wall={time.perf_counter() - started:.1f} s',
                      flush=True)
        health = {k: v for k, v in dict(policy.health).items() if isinstance(v, (int, float))}
    except BaseException:                   # reported; the physics server is still closed below
        import traceback
        failure = traceback.format_exc()
        print(failure, flush=True)
    finally:
        if policy is not None:
            counts, driver_name = dict(policy.counts), getattr(policy, 'driver_name', None)
            conflict = (getattr(policy.driver, 'ramp', None) or {}).get('conflict_m')
            loop_state = getattr(getattr(policy, 'env', None), '_loop', None) or {}
            put_back = {k: v for k, v in loop_state.items() if isinstance(v, int) and not isinstance(v, bool)}
        if hook is not None:
            hook.release()
        try:
            if policy is not None and getattr(policy, 'log_file', None) is not None:
                policy.log_file.flush()
            if scene is not None:
                scene.close()
            else:                           # the scene failed while it was being built: close what was started
                for fleet in MADE:
                    fleet.close()
        except BaseException:
            import traceback
            failure = (failure or '') + '\nclose: ' + traceback.format_exc()
    wall = time.perf_counter() - started
    if failure:
        for log in sorted((out / 'run').glob('corridor/physics/isaac-server.log')):
            print(f'--- last lines of {log}', *log.read_text(encoding='utf-8', errors='replace').splitlines()[-25:],
                  sep='\n', flush=True)
    (out / 'trace.json').write_text(json.dumps(rows), encoding='utf-8')
    passes = S.measure(rows)
    # the SUMO measure drops a pass when a row lands on a 0.3 m junction lane inside the area (about 3 in 10 at
    # Adams, in SUMO runs too); the `whole` counts skip such rows, the plain ones stay comparable with SUMO results
    whole = S.measure([r for r in rows if not (r[2].startswith(':') and C.place(r[2], r[3])[0] is None)])
    whole_mine = [q for q in whole if q['ours']]
    late = [r for r in rows if r[0] > R.WARM_UP_S]
    ours = [r for r in late if r[1].startswith('agent_')]
    on_road = {}
    for r in ours:
        on_road[r[0]] = on_road.get(r[0], 0) + 1
    fleet_sizes = [on_road.get(t, 0) for t in sorted({r[0] for r in late})]
    mine = [q for q in passes if q['ours']]
    decisions = max(counts.get('decisions', 0), 1)
    ideal = args.controller == 'ideal'
    result = dict(schema='learned_driver_physics_v03',
                  kind=('CODE CHECK, not physics: exact commands, SUMO only' if ideal
                        else 'PhysX policy cars, SUMO other cars'),
                  scene='ramp', corridor=args.corridor, seed=args.seed, total=args.total, ours=args.ours,
                  seconds=args.seconds, simulated_s=rows[-1][0] if rows else 0., merge=args.merge,
                  profiles=args.profiles, put_backs=args.put_backs, road=args.road, controller=args.controller,
                  bias_start=args.bias_start, driver=driver_name, network=args.network, stopped=stopped,
                  failure=failure, collisions=collisions.events if collisions else None,
                  collisions_counted=health.get('collisions'),
                  clearance=clearance([q for q in poses if q[0] > R.WARM_UP_S], physics_cars),
                  clearance_whole_run=clearance(poses, physics_cars),
                  passes=len(passes), ramp_passes=sum(q['road'] == 'ramp' for q in passes),
                  **{f'lost_{k}_mph': sum(q['lost_mph'] >= k for q in passes) for k in (2, 5, 10, 20)},
                  ours_passes=len(mine),
                  **{f'ours_lost_{k}_mph': sum(q['lost_mph'] >= k for q in mine) for k in (5, 10, 20)},
                  passes_whole=len(whole), ramp_passes_whole=sum(q['road'] == 'ramp' for q in whole),
                  **{f'lost_{k}_mph_whole': sum(q['lost_mph'] >= k for q in whole) for k in (2, 5, 10, 20)},
                  ours_passes_whole=len(whole_mine),
                  **{f'ours_lost_{k}_mph_whole': sum(q['lost_mph'] >= k for q in whole_mine) for k in (5, 10, 20)},
                  largest_loss_mph_whole=round(max((q['lost_mph'] for q in whole), default=0.), 1),
                  lowest_mph_whole=round(min((q['lowest_mph'] for q in whole), default=0.), 1),
                  largest_loss_mph=round(max((q['lost_mph'] for q in passes), default=0.), 1),
                  lowest_mph=round(min((q['lowest_mph'] for q in passes), default=0.), 1),
                  hard_brake_steps=sum(1 for r in late if r[5] <= -3.),
                  ours_hard_brake_steps=sum(1 for r in ours if r[5] <= -3.),
                  mean_mph=round(sum(r[4] for r in late) / max(len(late), 1) * R.MPH, 2),
                  policy_mean_mph=round(sum(r[4] for r in ours) / max(len(ours), 1) * R.MPH, 2),
                  override_share=health.get('override_share_ours'),     # every override: PhysX tracking flags and the guard
                  guard_share=round(guard['guard'] / max(guard['decisions'], 1), 5),   # the guard changed the command
                  guard_not_comfort_share=round(guard['guard_not_comfort'] / max(guard['decisions'], 1), 5),
                  guard_counts=guard, physics_counts=counts,
                  flag_share=round(counts.get('flags', 0) / decisions, 5),
                  stalled_share=round(counts.get('stalls', 0) / decisions, 5),
                  put_back=put_back,
                  policy_cars_on_road=dict(mean=round(sum(fleet_sizes) / max(len(fleet_sizes), 1), 2),
                                           least=min(fleet_sizes, default=0)),
                  conflict_m=conflict, conflict_expected_m=g.get('conflict_m') if isinstance(g, dict) else None,
                  area=dict(main_m=C.AREA_MAIN_M, ramp_m=C.AREA_RAMP_M, after_m=C.AREA_AFTER_M),
                  setup_s=None if setup_s is None else round(setup_s, 1), wall_s=round(wall, 1),
                  drove=dict(network=args.network, decisions=hook.count['decisions'] if hook else 0,
                             network_decisions=hook.count['network'] if hook else 0))
    (out / 'result.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    (out / 'cost.json').write_text(json.dumps(dict(wall_s=round(wall, 1), command=sys.argv[1:])), encoding='utf-8')
    if hook is not None:
        hook.save(out / 'samples.npz')
    print(json.dumps({k: v for k, v in result.items() if k != 'failure'}))
    return 1 if failure else 0


if __name__ == '__main__':
    raise SystemExit(main())
