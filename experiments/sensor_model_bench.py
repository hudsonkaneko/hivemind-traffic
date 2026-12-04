"""Time the cheap sensor model (traffic/sensor_model.py) and the tracker with memory (traffic/sensor_tracker.py)
on the whole LA model: every car senses and tracks each step.

Two ways to run it, both with the traffic environment's Python:

    sumo    SUMO only, no window, no policy: steps the whole model and times each part live. `--save-poses` also
            keeps every step's poses, so the same traffic can be timed again without SUMO.
                python experiments/sensor_model_bench.py --out outputs/sensor-model/bench-01 --total 2000 --seconds 30
    replay  no SUMO: times the sweep, the detection draws and the tracker on saved poses (`--poses`), for the v01
            code (a copy of the earlier module, `--baseline-model`/`--baseline-tracker`) and the current code, and
            checks that the two sweeps agree.
                python experiments/sensor_model_bench.py replay --poses outputs/sensor-model/bench-04/poses.npz \
                    --out outputs/sensor-model/bench-04/replay.json

Writes a JSON summary.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def poses(conn):
    """Every car's box centre, yaw and size from SUMO."""
    from traffic import sensor_model as S
    v = conn.vehicle
    ids = list(v.getIDList())
    raw = np.array([(*v.getPosition3D(i), v.getAngle(i), v.getLength(i), v.getWidth(i), v.getSpeed(i)) for i in ids],
                   float).reshape(-1, 7)
    x, y, yaw = S.from_sumo(raw[:, 0], raw[:, 1], raw[:, 3], raw[:, 4])
    return ids, x, y, raw[:, 2], yaw, raw[:, 4], raw[:, 5], raw[:, 6]


def stat(rows, key):
    values = np.array([r[key] for r in rows], float)
    return dict(mean=round(float(values.mean()), 3), p95=round(float(np.percentile(values, 95)), 3),
                max=round(float(values.max()), 3))


def run_sumo(args):
    from traffic import sensor_model as S
    from traffic import sensor_tracker as T
    from traffic.la_live import LaLive
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    model = S.Detection.load(ROOT / args.fit) if (ROOT / args.fit).is_file() else S.Detection()
    scene = LaLive(out / 'sumo', total=args.total, ours=0, seed=args.seed)
    rows, saved = [], []
    tracker, number = (T.FleetTrackerV2() if args.tracker == 'v2' else T.FleetTracker()), {}
    try:
        for _ in range(int(args.warm * 10)):
            scene.step()
        for step in range(int(args.seconds * 10)):
            t0 = time.perf_counter()
            scene.step()
            t1 = time.perf_counter()
            ids, x, y, z, yaw, length, width, speed = poses(scene.conn)
            t2 = time.perf_counter()
            sweep = S.scan(x, y, z, yaw, length, width)
            t3 = time.perf_counter()
            seen = S.detect(sweep, model, seed=args.seed, step=step)
            t4 = time.perf_counter()
            # the tracker with memory, for every car: a stable integer per car, its own velocity, the measured points
            stable = np.array([number.setdefault(i, len(number)) for i in ids], np.int64)
            px, py = T.points(seen, x, y)
            tracks = tracker.update(step * .1, stable, speed * np.cos(yaw), speed * np.sin(yaw), seen['ego'], px, py)
            t5 = time.perf_counter()
            if args.save_poses:
                saved.append((stable, x, y, z, yaw, length, width, speed))
            per_car = np.bincount(sweep['ego'], minlength=len(ids))
            rows.append(dict(cars=len(ids), sumo_ms=1e3 * (t1 - t0), poses_ms=1e3 * (t2 - t1),
                             scan_ms=1e3 * (t3 - t2), detect_ms=1e3 * (t4 - t3), track_ms=1e3 * (t5 - t4),
                             tracks_reported=int(tracks['confirmed'].sum()),
                             tracks_on_memory=int((tracks['confirmed'] & (tracks['coasted_s'] > 1e-9)).sum()),
                             rays=sweep['rays'],
                             pairs_seen=int(len(sweep['ego'])), pairs_detected=int(len(seen['ego'])),
                             seen_per_car_mean=float(per_car.mean()), seen_per_car_max=int(per_car.max()),
                             hidden_pairs=int((sweep['hits'] < sweep['span']).sum())))
    finally:
        scene.close()
    if saved:
        starts = np.r_[0, np.cumsum([len(s[0]) for s in saved])]
        cols = [np.concatenate([s[k] for s in saved]) for k in range(8)]
        np.savez_compressed(Path(args.save_poses), starts=starts, car=cols[0], x=cols[1], y=cols[2], z=cols[3],
                            yaw=cols[4], length=cols[5], width=cols[6], speed=cols[7])
    summary = dict(what='cheap sensor model, every car sensing every 0.1 s step, whole LA model, SUMO only',
                   total_asked=args.total, steps=len(rows), seed=args.seed, settings=S.SETTINGS,
                   detection=model.source, tracker=args.tracker, poses_saved=args.save_poses,
                   **{k: stat(rows, k) for k in rows[0]})
    (out / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    print(json.dumps(summary, indent=1))


def _module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def run_replay(args):
    """The same saved traffic through the v01 code and the current code, step by step, timed separately."""
    from traffic import sensor_model as S
    from traffic import sensor_tracker as T
    d = np.load(args.poses)
    steps = len(d['starts']) - 1 if args.steps is None else min(args.steps, len(d['starts']) - 1)
    model = S.Detection.load(ROOT / args.fit)
    baseline_fit = S.Detection.load(ROOT / args.baseline_fit)
    import os
    summary_machine = dict(cpu_count=os.cpu_count())
    variants = []
    if args.baseline_model:
        old_s = _module(args.baseline_model, 'sensor_model_v01')
        old_t = _module(args.baseline_tracker, 'sensor_tracker_v01')
        variants.append(('v01 sweep + v01 tracker', old_s.scan, dict(), lambda: old_t.FleetTracker(), None))
    variants.append(('v02 sweep, 1 process + v01 tracker', S.scan, dict(), lambda: T.FleetTracker(), None))
    variants.append(('v02 sweep, 1 process + v02 tracker', S.scan, dict(), lambda: T.FleetTrackerV2(), None))
    for workers in args.workers:
        variants.append((f'v02 sweep, {workers} processes + v02 tracker', None, dict(), lambda: T.FleetTrackerV2(),
                         workers))
    if args.occlusion:
        variants.append((f'v02 sweep with 72 occlusion sectors, {args.workers[-1]} processes + v02 tracker', None,
                         dict(sectors=72), lambda: T.FleetTrackerV2(), args.workers[-1]))
    results, reference = [], {}
    from traffic.sensor_pool import SweepPool
    for name, scan, extra, make, workers in variants:
        pool = SweepPool(workers) if workers else None
        if pool is not None:
            scan = pool.scan
            a, b = int(d['starts'][0]), int(d['starts'][1])
            scan(*(d[k][a:b] for k in ('x', 'y', 'z', 'yaw', 'length', 'width')))     # start the processes
        tracker, rows, mismatched = make(), [], 0
        for step in range(steps):
            a, b = int(d['starts'][step]), int(d['starts'][step + 1])
            car, x, y, z, yaw, length, width, speed = (d[k][a:b] for k in ('car', 'x', 'y', 'z', 'yaw', 'length',
                                                                             'width', 'speed'))
            t0 = time.perf_counter()
            sweep = scan(x, y, z, yaw, length, width, **extra)
            t1 = time.perf_counter()
            seen = S.detect(sweep, baseline_fit if name.startswith('v01') else model, seed=1, step=step)
            t2 = time.perf_counter()
            px, py = T.points(seen, x, y)
            extra_track = dict(ego_x=x, ego_y=y) if isinstance(tracker, T.FleetTrackerV2) else {}
            tracks = tracker.update(step * .1, car, speed * np.cos(yaw), speed * np.sin(yaw), seen['ego'], px, py,
                                    **extra_track)
            t3 = time.perf_counter()
            key = np.lexsort((sweep['target'], sweep['ego']))
            fingerprint = np.c_[sweep['ego'][key], sweep['target'][key], sweep['hits'][key], sweep['span'][key],
                                sweep['expected'][key], np.round(sweep['range_m'][key], 6)]
            if step not in reference:
                reference[step] = fingerprint
            elif fingerprint.shape != reference[step].shape or not np.array_equal(fingerprint, reference[step]):
                mismatched += 1
            rows.append(dict(cars=len(x), scan_ms=1e3 * (t1 - t0), detect_ms=1e3 * (t2 - t1),
                             track_ms=1e3 * (t3 - t2), total_ms=1e3 * (t3 - t0),
                             pairs_seen=int(len(sweep['ego'])), tracks_reported=int(tracks['confirmed'].sum())))
        if pool is not None:
            pool.close()
        row = dict(variant=name, steps=steps, sweeps_differing_from_first_variant=mismatched,
                   **{k: stat(rows, k) for k in rows[0]})
        results.append(row)
        print(json.dumps(dict(variant=name, mismatched=mismatched, scan=row['scan_ms']['mean'],
                              track=row['track_ms']['mean'], total=row['total_ms']['mean'])), flush=True)
    summary = dict(what='sweep + detection + tracker on saved SUMO poses (whole LA model), every car sensing',
                   poses=Path(args.poses).as_posix(), fit=model.source, baseline_fit=baseline_fit.source, machine=summary_machine,
                   note='times are wall-clock per 0.1 s step on this machine, other work running alongside',
                   results=results)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(summary, indent=1), encoding='utf-8')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', nargs='?', default='sumo', choices=('sumo', 'replay'))
    parser.add_argument('--out', required=True)
    parser.add_argument('--total', type=int, default=2000)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--warm', type=float, default=10., help='simulated seconds before timing starts')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--fit', default='documentation/evidence/sensor-model-v01/detection-fit-v02.json',
                        help='the fitted detection numbers (experiments/sensor_calibration.py fit)')
    parser.add_argument('--tracker', default='v1', choices=('v1', 'v2'))
    parser.add_argument('--save-poses', help='sumo: keep every step\'s poses in this .npz')
    parser.add_argument('--poses', help='replay: poses saved by --save-poses')
    parser.add_argument('--steps', type=int, help='replay: only the first N steps')
    parser.add_argument('--workers', type=int, nargs='*', default=[2, 4, 8], help='replay: sweep processes to time')
    parser.add_argument('--occlusion', action='store_true', help='replay: also time the occlusion sectors')
    parser.add_argument('--baseline-model', help='replay: a copy of the v01 traffic/sensor_model.py')
    parser.add_argument('--baseline-tracker', help='replay: a copy of the v01 traffic/sensor_tracker.py')
    parser.add_argument('--baseline-fit', default='documentation/evidence/sensor-model-v01/detection-fit-v02.json',
                        help='replay: the detection fit the v01 code is timed with')
    args = parser.parse_args()
    (run_replay if args.mode == 'replay' else run_sumo)(args)


if __name__ == '__main__':
    main()
