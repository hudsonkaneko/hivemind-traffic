"""The learned driver (or its teacher) at an LA ramp with PhysX moving the policy cars: the test the user asked for
after the SUMO goal (documentation/learned-driver-goal-v01.md, section 14). PHYSICS for the policy cars, SUMO for
every other car; not part of the SUMO goal and nothing here is tuned on its confirmation sets.

    python experiments/learned_driver_physics.py --corridor adams --seed 873 --name physics/rule-adams-s873
    python experiments/learned_driver_physics.py --corridor adams --seed 873 --name physics/d6-adams-s873 \
        --network outputs/learned-driver/nets/d6-wide.npz

What is 3D and what is 2D: the 24 policy cars are PhysX vehicles on the 3D LA road (the rounded copy by default),
tracked by the physics server's C3 controller (traffic/live_physics.py, scripts/live_physics_server.py, unchanged).
Everything that decides stays 2D, as in SUMO: each step a car's pose is mapped back to a lane and a position along
it, and the environment's guard, the rule driver's cooperative layer and the network read only that.

The scene differs from the physics runs made before (documentation/ramp-driver-v01.md): `--merge zipper` (default)
gives the merge node and the teacher `rule:hivemind-v20-ramp` of the SUMO scene the network was fitted in, which
had not been driven in physics; `--merge priority` is the setup those runs used (driver v09-ramp).
`--profiles live` (default) gives SUMO's cars the SUMO scene's driver settings; `benchmark` the physics runs'.
Put-backs stay as the physics scene has them. One Isaac process at a time.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from functools import partial
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from experiments import learned_driver_run as R            # noqa: E402


def scene_class(merge, profiles):
    """traffic.live_physics' LA physics scene with the merge node and SUMO driver settings chosen here. New classes
    only: nothing in traffic/ is changed."""
    import traffic.live_physics as LP
    from traffic.la_live import LaPolicyLoop
    from traffic.live_loop import LIVE_MERGE_PROFILES
    base = LP.la_physics_loop_class()

    class Fleet(LP.LivePhysicsLoop):
        human_profiles = LIVE_MERGE_PROFILES if profiles == 'live' else None

        def __init__(self, out, *, owner, **kwargs):
            super().__init__(out, physics=min(owner.physics_count, int(kwargs.get('ours', 1))),
                             fleet=owner.shared_fleet, controller=owner.physics_controller, road=owner.physics_road,
                             **kwargs)
            self.own_fleet = False

    class Scene(base):
        merge_node = merge

        def restart(self, total, ours, seed=None):
            self._LiveLoop = partial(Fleet, owner=self)
            result = LaPolicyLoop.restart(self, total, ours, seed)
            self.shared_fleet = self.policy.fleet
            return result

    return Scene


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
    p.add_argument('--road', default='smooth')
    p.add_argument('--controller', default='c3')
    p.add_argument('--bias-start', default='carry', choices=('zero', 'carry'))
    p.add_argument('--keep-going', action='store_true', help='do not end the run at a collision of a network car')
    args = p.parse_args(argv)
    args.cars, args.probability, args.no_samples, args.near, args.road_input = None, 1., False, False, False
    os.chdir(ROOT)
    R.low_priority()
    from experiments import live_merge_check as C, live_slowdowns as S
    import traffic.live_physics as LP
    R.apply_geometry(C, R.geometry(args.corridor))
    out = R.OUT / args.name
    if out.exists():
        p.error('use a fresh run folder')
    out.mkdir(parents=True)
    LP.BIAS_START = args.bias_start
    started = time.perf_counter()
    scene = scene_class(args.merge, args.profiles)(out / 'run', total=args.total, ours=args.ours, seed=args.seed,
                                                   physics=args.ours, controller=args.controller, road=args.road,
                                                   corridor=args.corridor)
    policy = scene.policy
    hook_args = argparse.Namespace(network=args.network, cars=None, probability=1., seed=args.seed, no_samples=False,
                                   near=False, road=False, scene=True)
    hook = R._hook(hook_args, policy.driver, lambda a: policy.obs[a], policy.P_AGENTS[:args.ours])
    setup_s = time.perf_counter() - started
    collisions, rows, stopped, failure = R._Collisions(hook), [], None, None
    try:
        for k in range(int(args.seconds * 10)):
            scene.step()
            env = policy.env
            for car, state in env.states.items():
                rows.append((round(env.time, 1), car, state['lane_id'], round(state['lane_position'], 1),
                             round(state['speed'], 2), round(state.get('acceleration', 0.), 2)))
            if collisions.read(env) and not args.keep_going:
                stopped = 'collision'
                break
            if k % 100 == 0:
                print(f't={k / 10:.1f} counts={dict(policy.counts)} wall={time.perf_counter() - started:.1f} s',
                      flush=True)
        health = {k: v for k, v in dict(policy.health).items() if isinstance(v, (int, float))}
    except Exception:                       # reported; the physics server is still closed below
        import traceback
        failure, health = traceback.format_exc(), {}
        print(failure, flush=True)
    finally:
        counts, driver_name = dict(policy.counts), getattr(policy, 'driver_name', None)
        hook.release()
        try:
            if getattr(policy, 'log_file', None) is not None:
                policy.log_file.flush()
            scene.close()
        except Exception:
            import traceback
            failure = (failure or '') + '\nclose: ' + traceback.format_exc()
    wall = time.perf_counter() - started
    (out / 'trace.json').write_text(json.dumps(rows), encoding='utf-8')
    passes = S.measure(rows)
    late = [r for r in rows if r[0] > R.WARM_UP_S]
    ours = [r for r in late if r[1].startswith('agent_')]
    decisions = max(counts.get('decisions', 0), 1)
    result = dict(schema='learned_driver_physics_v01', kind='PhysX policy cars, SUMO other cars', scene='ramp',
                  corridor=args.corridor, seed=args.seed, total=args.total, ours=args.ours, seconds=args.seconds,
                  merge=args.merge, profiles=args.profiles, road=args.road, controller=args.controller,
                  driver=driver_name, network=args.network, stopped=stopped, failure=failure,
                  collisions=collisions.events, collisions_counted=health.get('collisions'),
                  passes=len(passes), ramp_passes=sum(q['road'] == 'ramp' for q in passes),
                  **{f'lost_{k}_mph': sum(q['lost_mph'] >= k for q in passes) for k in (2, 5, 10, 20)},
                  largest_loss_mph=round(max((q['lost_mph'] for q in passes), default=0.), 1),
                  policy_mean_mph=round(sum(r[4] for r in ours) / max(len(ours), 1) * R.MPH, 2),
                  guard_share=health.get('override_share_ours'), physics_counts=counts,
                  flag_share=round(counts.get('flags', 0) / decisions, 5),
                  stalled_share=round(counts.get('stalls', 0) / decisions, 5),
                  setup_s=round(setup_s, 1), wall_s=round(wall, 1),
                  drove=dict(network=args.network, decisions=hook.count['decisions'],
                             network_decisions=hook.count['network']))
    (out / 'result.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    hook.save(out / 'samples.npz')
    print(json.dumps({k: v for k, v in result.items() if k != 'failure'}))
    return 1 if failure else 0


if __name__ == '__main__':
    raise SystemExit(main())
