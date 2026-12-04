"""Time the cheap sensor model (traffic/sensor_model.py) and the tracker with memory (traffic/sensor_tracker.py)
on the whole LA model in SUMO: every car senses and tracks each step.

SUMO only, no window, no policy. Writes a JSON summary. Run with the traffic environment's Python:
    python experiments/sensor_model_bench.py --out outputs/sensor-model/bench-01 --total 2000 --seconds 30
"""
from __future__ import annotations

import argparse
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    parser.add_argument('--total', type=int, default=2000)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--warm', type=float, default=10., help='simulated seconds before timing starts')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--fit', default='documentation/evidence/sensor-model-v01/detection-fit-v02.json',
                        help='the fitted detection numbers (experiments/sensor_calibration.py fit)')
    args = parser.parse_args()
    from traffic import sensor_model as S
    from traffic import sensor_tracker as T
    from traffic.la_live import LaLive
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    model = S.Detection.load(ROOT / args.fit) if (ROOT / args.fit).is_file() else S.Detection()
    scene = LaLive(out / 'sumo', total=args.total, ours=0, seed=args.seed)
    rows = []
    tracker, number = T.FleetTracker(), {}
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

    def stat(key):
        values = np.array([r[key] for r in rows], float)
        return dict(mean=round(float(values.mean()), 3), p95=round(float(np.percentile(values, 95)), 3),
                    max=round(float(values.max()), 3))
    summary = dict(what='cheap sensor model, every car sensing every 0.1 s step, whole LA model, SUMO only',
                   total_asked=args.total, steps=len(rows), seed=args.seed, settings=S.SETTINGS,
                   detection=model.source, tracker=T.SETTINGS,
                   **{k: stat(k) for k in rows[0]})
    (out / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    main()
