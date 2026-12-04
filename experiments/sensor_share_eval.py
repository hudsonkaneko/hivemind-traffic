"""Does sharing tracks between our cars (traffic/sensor_share.py) help them know the cars around them?

Replays saved SUMO poses of the whole LA model (experiments/sensor_model_bench.py --save-poses; no SUMO is run here).
A share of the cars is ours; each of ours senses with the cheap model (fit as given), tracks with FleetTrackerV2,
and then, if sharing, adds the tracks of our cars within reach. For each of our cars and each step it scores the
other cars (not ours: ours report themselves) within 60 m and 120 m: known if a track lies within 2 m of the car's
outline. A track with no car within 2 m (of any car, ours included) is on no car.

Everything is the cheap model on SUMO poses: no RTX lidar, no physics, no driver. What the model gets wrong
(documentation/sensor-model-v02.md) it gets wrong here too.

    python experiments/sensor_share_eval.py --poses outputs/sensor-model/bench-04/poses.npz \
        --fit outputs/sensor-model/fit-v03/detection-fit-v03.json --out outputs/sensor-model/share-01.json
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

ON_CAR_M = 2.


def outline_distance(px, py, cx, cy, yaw, length, width):
    dx, dy = px[:, None] - cx[None], py[:, None] - cy[None]
    c, s = np.cos(yaw)[None], np.sin(yaw)[None]
    along, across = dx * c + dy * s, -dx * s + dy * c
    return np.hypot(np.maximum(np.abs(along) - length[None] / 2., 0.), np.maximum(np.abs(across) - width[None] / 2., 0.))


def run(d, fit, share, seed, steps, warm, pool, reach):
    from traffic import sensor_model as S
    from traffic import sensor_tracker as T
    from traffic.sensor_share import share_tracks
    rng = np.random.default_rng(seed)
    all_cars = np.unique(d['car'])
    ours = set(rng.choice(all_cars, size=max(1, int(round(share * len(all_cars)))), replace=False).tolist())
    tracker = T.FleetTrackerV2()
    tally = {k: np.zeros(4) for k in ('own', 'shared')}     # known 60 m, cars 60 m, known 120 m, cars 120 m
    ghosts = {k: np.zeros(2) for k in ('own', 'shared')}    # tracks on no car, tracks
    fuse_ms, cars_ours = [], []
    for step in range(steps):
        a, b = int(d['starts'][step]), int(d['starts'][step + 1])
        car, x, y, z, yaw, length, width, speed = (d[k][a:b] for k in ('car', 'x', 'y', 'z', 'yaw', 'length', 'width',
                                                                         'speed'))
        mine = np.array([c in ours for c in car], bool)
        egos = np.flatnonzero(mine)
        sweep = pool.scan(x, y, z, yaw, length, width, egos=egos)
        seen = S.detect(sweep, fit, seed=seed, step=step, ids=car)
        px, py = T.points(seen, x, y)
        slot = np.full(len(car), -1)
        slot[egos] = np.arange(len(egos))
        vx, vy = speed * np.cos(yaw), speed * np.sin(yaw)
        tracks = tracker.update(step * .1, car[egos], vx[egos], vy[egos], slot[seen['ego']], px, py,
                                ego_x=x[egos], ego_y=y[egos])
        t0 = time.perf_counter()
        fused = share_tracks(tracks, x[egos], y[egos], dict(reach_m=reach))
        fuse_ms.append(1e3 * (time.perf_counter() - t0))
        if step < warm:
            continue
        cars_ours.append(len(egos))
        conf = tracks['confirmed']
        views = dict(own=(tracks['ego_index'][conf], tracks['x'][conf], tracks['y'][conf]),
                     shared=(fused['ego_index'], fused['x'], fused['y']))
        # score a sample of our cars each step (all of them at small shares)
        sample = egos if len(egos) <= 200 else np.sort(rng.choice(egos, 200, replace=False))
        for name, (holder, tx, ty) in views.items():
            order = np.argsort(holder, kind='stable')
            count = np.bincount(holder, minlength=len(egos))
            start = np.cumsum(count) - count
            for e in sample:
                k = slot[e]
                idx = order[start[k]:start[k] + count[k]]
                dist = np.hypot(x - x[e], y - y[e])
                near = (dist <= 120.) & ~mine & (np.abs(z - z[e]) <= 2.5)
                cand = np.flatnonzero(dist <= reach + 150.)     # every car a received track could lie on
                if len(idx):
                    dd = outline_distance(tx[idx], ty[idx], x[cand], y[cand], yaw[cand], length[cand], width[cand])
                    on = np.zeros(len(car), bool)
                    on[cand[(dd <= ON_CAR_M).any(0)]] = True
                    ghosts[name] += ((dd.min(1) > ON_CAR_M).sum(), len(idx))
                else:
                    on = np.zeros(len(car), bool)
                close = near & (dist <= 60.)
                tally[name] += (int((on & close).sum()), int(close.sum()), int((on & near).sum()), int(near.sum()))
    return dict(share=share, our_cars_mean=round(float(np.mean(cars_ours)), 1),
                **{name: dict(known_within_60m=round(v[0] / max(v[1], 1), 4), cars_within_60m=int(v[1]),
                              known_within_120m=round(v[2] / max(v[3], 1), 4), cars_within_120m=int(v[3]),
                              tracks_on_no_car=round(ghosts[name][0] / max(ghosts[name][1], 1), 4))
                   for name, v in tally.items()},
                fuse_ms=dict(mean=round(float(np.mean(fuse_ms)), 2), p95=round(float(np.percentile(fuse_ms, 95)), 2)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--poses', required=True)
    parser.add_argument('--fit', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--shares', type=float, nargs='*', default=[.05, .25, .5])
    parser.add_argument('--steps', type=int, default=300)
    parser.add_argument('--warm', type=int, default=20, help='steps before scoring starts')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--reach', type=float, default=300.)
    parser.add_argument('--workers', type=int, default=4)
    args = parser.parse_args()
    from traffic import sensor_model as S
    from traffic.sensor_pool import SweepPool
    d = np.load(args.poses)
    fit = S.Detection.load(ROOT / args.fit)
    steps = min(args.steps, len(d['starts']) - 1)
    results = []
    with SweepPool(args.workers) as pool:
        for share in args.shares:
            row = run(d, fit, share, args.seed, steps, args.warm, pool, args.reach)
            results.append(row)
            print(json.dumps(row), flush=True)
    summary = dict(what='our cars sharing tracks by message, cheap model on saved SUMO poses (whole LA model)',
                   poses=Path(args.poses).as_posix(), fit=fit.source, steps=steps, warm_steps=args.warm,
                   seed=args.seed, reach_m=args.reach, on_car_m=ON_CAR_M, results=results)
    Path(args.out).write_text(json.dumps(summary, indent=1), encoding='utf-8')


if __name__ == '__main__':
    main()
