"""Smoke test of physics cars in the live LA scene (traffic/live_physics.py): run, measure, summarise.

Runs traffic.live_physics.la_physics_loop_class() (the LA model's Adams corridor with the driver rule:hivemind-v05
and the whole model's SUMO background) for --seconds of simulated time with the first --physics cars of ours driven
by PhysX in Isaac Sim (scripts/live_physics_server.py), unrendered except for the --still requests. Not a benchmark
row, no ledger, no held-out row: a code-and-behaviour check of the physics link.

--controller ideal swaps Isaac Sim for traffic.live_physics.IdealFleet (exact commands, NOT physics): an uncharged
check of the SUMO side alone. --corridor-only runs the corridor's LiveLoop without the whole-model background.

usage (traffic python, from the checkout root):
  python scripts/live_physics_smoke.py --out outputs/live-physics/smoke-01 --physics 1 --ours 1 --seconds 60
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def percentile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(round(q * (len(ordered) - 1))))]


def stats(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return dict(n=len(values), mean=round(statistics.fmean(values), 4), p50=round(percentile(values, .5), 4),
                p95=round(percentile(values, .95), 4), max=round(max(values), 4))


def summarise(path):
    cars, steps = [], []
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        row = json.loads(line)
        (steps if 'step' in row else cars).append(row)
    per_agent = {}
    for r in cars:
        per_agent.setdefault(r['agent'], []).append(r)
    n = len(cars)
    causes = {}
    for r in cars:
        for c in r['causes']:
            causes[c] = causes.get(c, 0) + 1
    off_ground = sum(not all(r['on_ground']) for r in cars)
    out = dict(
        car_decisions=n, cars=len(per_agent),
        speed=stats([r['speed'] for r in cars]),
        abs_accel=stats([abs(r['accel']) for r in cars]),
        abs_accel_error=stats([abs(r['accel'] - r['accel_cmd']) for r in cars]),
        abs_jerk=stats([abs(r['jerk']) for r in cars if r['jerk'] is not None]),
        abs_lateral_error_m=stats([r['max_abs_lateral_error_m'] for r in cars]),
        shadow_error_m=stats([r['shadow_error_m'] for r in cars]),
        realization_flags=sum(r['flag'] for r in cars),
        realization_flag_fraction=round(sum(r['flag'] for r in cars) / n, 4) if n else None,
        overrides=sum(r['override'] for r in cars),
        override_fraction=round(sum(r['override'] for r in cars) / n, 4) if n else None,
        override_causes=dict(sorted(causes.items(), key=lambda kv: -kv[1])),
        stalls=sum(r['stalled'] for r in cars),
        stalled_cars=sorted({r['agent'] for r in cars if r['stalled']}),
        slow_with_leader=sum(r['speed'] < .5 and not r['stalled'] for r in cars),
        decisions_any_wheel_off_ground=off_ground,
        saturated_decisions=sum(r['saturated_ticks'] > 0 for r in cars),
        max_abs_pitch_rad=max((abs(r['pitch']) for r in cars), default=None),
        max_abs_roll_rad=max((abs(r['roll']) for r in cars), default=None),
        ground_shapes=sorted({g for r in cars for g in r['ground']}),
        step_wall_s=stats([s['step']['wall_s'] for s in steps]),
        physics_advance_wall_s=stats([(s['step']['physics'] or {}).get('wall_s') for s in steps]),
        physics_step_s=stats([(s['step']['physics'] or {}).get('physics_step_s') for s in steps]),
        physics_control_s=stats([(s['step']['physics'] or {}).get('control_s') for s in steps]),
        physics_cars_per_step=stats([s['step']['cars'] for s in steps]))
    out['per_car'] = {a: dict(decisions=len(rs), flags=sum(r['flag'] for r in rs), overrides=sum(r['override'] for r in rs),
                              stalls=sum(r['stalled'] for r in rs), max_abs_jerk=max((abs(r['jerk']) for r in rs if r['jerk'] is not None), default=None),
                              max_abs_lateral_error_m=max(r['max_abs_lateral_error_m'] for r in rs),
                              min_speed=min(r['speed'] for r in rs), max_speed=max(r['speed'] for r in rs))
                      for a, rs in sorted(per_agent.items(), key=lambda kv: int(kv[0].split('_')[1]))}
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--physics', type=int, required=True)
    parser.add_argument('--ours', type=int, default=None)
    parser.add_argument('--total', type=int, default=2000)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--controller', default='c3')
    parser.add_argument('--bias-start', default='zero', choices=('zero', 'carry'),
                        help="the physics server's controller force bias for a placed car (scripts/live_physics_server.py)")
    parser.add_argument('--road', default='model',
                        help="'model' (the LA model as built), 'smooth' (highway_usd/la_10_110_smooth, all four corridors' "
                             "slope breaks rounded: scripts/build_la_smooth_road.py) or a directory of such a build")
    parser.add_argument('--corridor', default='adams', choices=('adams', 'pasadena', 'centre', 'nwloop'),
                        help='which LA corridor the policy drives (traffic/la_live.CORRIDORS)')
    parser.add_argument('--corridor-only', action='store_true')
    parser.add_argument('--corridor-total', type=int, default=80)
    parser.add_argument('--still', action='append', default=[],
                        help='SECONDS:NAME[:behind:height:ahead:side] a chase still of the first physics car on the road')
    parser.add_argument('--still-seq', action='append', default=[],
                        help='START:END:EVERY:PREFIX:AGENT[:behind:height:ahead:side] chase stills of one car every '
                             'EVERY seconds (frame sequences for visual checks); skipped while the car is not driven')
    parser.add_argument('--still-fixed', action='append', default=[],
                        help='START:END:EVERY:PREFIX:ex:ey:ez:tx:ty:tz stills from a fixed camera (eye, target in m)')
    args = parser.parse_args(argv)
    out = args.out.resolve()
    if not out.is_relative_to(ROOT / 'outputs') or out.exists():
        parser.error('Use a fresh output directory under outputs/')
    out.mkdir(parents=True)
    ours = args.ours if args.ours is not None else args.physics
    import traffic.live_physics as live_physics
    from traffic.live_physics import LivePhysicsLoop, la_physics_loop_class
    live_physics.BIAS_START = args.bias_start
    started = time.perf_counter()
    if args.corridor_only:
        from traffic.la_live import CORRIDORS, corridor_network
        corridor, row, _ = CORRIDORS[args.corridor]
        scene = LivePhysicsLoop(out / 'corridor', total=args.corridor_total, ours=ours, seed=args.seed,
                                backend='traci', row=row, network=corridor_network(ROOT, corridor), physics=args.physics, controller=args.controller,
                                road=args.road)
        loop = scene
    else:
        scene = la_physics_loop_class()(out, total=args.total, ours=ours, seed=args.seed, physics=args.physics,
                                        controller=args.controller, road=args.road, corridor=args.corridor)
        loop = scene.policy
    setup_s = time.perf_counter() - started
    stills = {}
    for spec in args.still:
        parts = spec.split(':')
        view = dict(name=parts[1])
        for key, value in zip(('behind', 'height', 'ahead', 'side'), parts[2:]):
            view[key] = float(value)
        stills[int(round(float(parts[0]) * 10))] = view
    for spec in args.still_seq + args.still_fixed:
        parts = spec.split(':')
        start, end, every = (int(round(float(x) * 10)) for x in parts[:3])
        for k in range(start, end + 1, max(1, every)):
            view = dict(name=f'{parts[3]}-{k / 10:06.1f}')
            if spec in args.still_fixed:
                values = [float(x) for x in parts[4:10]]
                view.update(eye=values[:3], target=values[3:], camera='fixed')
            else:
                view['agent'] = parts[4]
                for key, value in zip(('behind', 'height', 'ahead', 'side'), parts[5:]):
                    view[key] = float(value)
            stills[k] = view
    steps = int(round(args.seconds * 10))
    shots, failure = [], None
    t_run = time.perf_counter()
    try:
        for k in range(steps):
            if k in stills and loop.fleet is not None and loop.fleet.active():
                frame = scene.frame()
                agent = stills[k].get('agent') or sorted(loop.fleet.active(), key=lambda a: int(a.split('_')[1]))[0]
                if agent not in loop.fleet.active():
                    shots.append(dict(step=k, agent=agent, skipped='not driven'))
                    scene.step()
                    continue
                target = next((c for c in frame['cars'] if c[0] == agent), None)
                background = []
                if target is not None:
                    for c in frame['cars']:
                        if c[0] in loop.fleet.active() or math.hypot(c[1] - target[1], c[2] - target[2]) > 250.:
                            continue
                        background.append(dict(id=c[0], x=c[1], y=c[2], z=c[3], angle=c[4], length=5., width=1.8))
                if stills[k].get('camera') == 'fixed':
                    target = None
                    background = [dict(id=c[0], x=c[1], y=c[2], z=c[3], angle=c[4], length=5., width=1.8)
                                  for c in frame['cars'] if c[0] not in loop.fleet.active()
                                  and math.hypot(c[1] - stills[k]['target'][0], c[2] - stills[k]['target'][1]) < 250.]
                loop.fleet.request_still(dict(stills[k], agent=agent), background)
                shots.append(dict(step=k, agent=agent, background=len(background)))
            scene.step()
            if loop.fleet is not None and loop.fleet.still:
                shots[-1]['file'] = loop.fleet.still
            if k % 100 == 0:
                h = scene.health
                print(f't={k / 10:.1f} physics cars={len(loop.fleet.active()) if loop.fleet else 0} '
                      f'counts={loop.counts} collisions={h.get("collisions")} wall={time.perf_counter() - t_run:.1f} s',
                      flush=True)
    except Exception as error:      # reported, then the server is closed
        import traceback
        failure = traceback.format_exc()
        print(failure, flush=True)
    run_s = time.perf_counter() - t_run
    health = dict(scene.health)
    server_report = None
    try:
        if loop.log_file is not None:
            loop.log_file.flush()
        fleet = loop.fleet
        scene.close()
        server_report = getattr(fleet, 'last_report', None)
    except Exception:
        import traceback
        failure = (failure or '') + '\nclose: ' + traceback.format_exc()
    summary = dict(schema='live_physics_smoke_v01', args={k: str(v) for k, v in vars(args).items()},
                   motion=('PhysX (Isaac Sim) for agent_0..agent_{n-1}; SUMO for every other car'
                           if args.controller != 'ideal' else 'IdealFleet: exact commands, NOT physics'),
                   setup_s=round(setup_s, 1), run_wall_s=round(run_s, 1), sim_seconds=args.seconds,
                   realtime_factor=round(args.seconds / run_s, 3) if run_s else None, health=health,
                   counts=loop.counts, stills=shots, failure=failure)
    log = loop.out_path / 'physics-cars.jsonl'
    if log.exists():
        summary['metrics'] = summarise(log)
    report_path = loop.out_path / 'physics' / 'isaac' / 'fleet-report.json'
    if report_path.exists():
        summary['server'] = json.loads(report_path.read_text(encoding='utf-8'))
    (out / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps({k: v for k, v in summary.items() if k not in ('server',)}, indent=1)[:6000])
    return 1 if failure else 0


if __name__ == '__main__':
    sys.exit(main())
