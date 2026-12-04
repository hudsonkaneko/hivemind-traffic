"""Fit the cheap sensor model (traffic/sensor_model.py) to an RTX lidar on hero cars. Three steps:

    record   (traffic Python)  SUMO, whole LA model: the cars around a few hero cars, every 0.1 s
    capture  (Isaac's Python)  scripts/sensor_calibration_capture.py replays that recording with an RTX lidar on
                               each hero car and saves every scan's returns
    fit      (traffic Python)  counts the lidar's returns on each car, compares them with what the cheap model
                               says for the same cars at the same moment, and fits the model's numbers

The user, December 3, 2026: "i like the ideas from 3 both the calibration to fit into simulate lidar and the cheap
model and the performance savings. start working on that."

Everything is a kinematic replay of SUMO positions; no physics, no policy, nothing trained. The lidar is the light
profile of the September work (scripts/cooperative_lidar_drive.py: Example_Rotary cut to 32 emitters, 7,200 Hz
firing, world-frame output), 1.8 m above the road at the car's middle.

    python experiments/sensor_calibration.py record --out outputs/sensor-model/calib-01
    C:/isaacsim/python.bat scripts/sensor_calibration_capture.py --run outputs/sensor-model/calib-01
    python experiments/sensor_calibration.py fit --run outputs/sensor-model/calib-01
    python experiments/sensor_calibration.py fit --run outputs/sensor-model/calib-02 --use FIT.json   (a check: no refit)
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

KEEP_M = 260.            # cars this close to a hero car are recorded (the model's reach is 120 m)
MIN_RETURNS = 3          # the tracker forms an object from 3 points (traffic/lidar_tracking.py, min_points)
BODY_BAND_M = (.3, 2.2)  # returns this far above the road at a car count as on the car
MARGIN_M = .25           # a return this far outside a car's outline still counts as on it


# --- record ----------------------------------------------------------------------------------------------------------
def record(args):
    from traffic.la_live import LaLive
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    scene = LaLive(out / 'sumo', total=args.total, ours=0, seed=args.seed)
    try:
        for _ in range(int(args.warm * 10)):
            scene.step()
        v = scene.conn.vehicle
        ids = list(v.getIDList())
        xy = np.array([v.getPosition(i) for i in ids])
        z = np.array([v.getPosition3D(i)[2] for i in ids])
        near = ((np.hypot(xy[:, None, 0] - xy[None, :, 0], xy[:, None, 1] - xy[None, :, 1]) < 120.)
                & (np.abs(z[:, None] - z[None, :]) < 2.5)).sum(1) - 1
        heroes = []
        for index in np.argsort(-near):                   # the busiest spots, at least 500 m apart
            if all(np.hypot(*(xy[index] - xy[h])) > 500. for h in heroes):
                heroes.append(int(index))
            if len(heroes) == args.heroes:
                break
        hero_ids = [ids[h] for h in heroes]
        number = {}
        rows, starts = [], [0]
        for step in range(int(args.seconds * 10) + 1):
            now = [i for i in v.getIDList()]
            pose = {i: (*v.getPosition3D(i), v.getAngle(i), v.getLength(i), v.getWidth(i), v.getSpeed(i))
                    for i in now}
            if any(h not in pose for h in hero_ids):
                raise RuntimeError('A hero car left the road')
            for i, p in pose.items():
                if any(math.hypot(p[0] - pose[h][0], p[1] - pose[h][1]) <= KEEP_M for h in hero_ids):
                    rows.append((number.setdefault(i, len(number)), *p))
            starts.append(len(rows))
            scene.step()
        health = dict(scene.health)
    finally:
        scene.close()
    data = np.array(rows, float)
    names = [None] * len(number)
    for name, k in number.items():
        names[k] = name
    np.savez_compressed(out / 'recording.npz', car=data[:, 0].astype(np.int32), x=data[:, 1], y=data[:, 2],
                        z=data[:, 3], angle=data[:, 4], length=data[:, 5], width=data[:, 6], speed=data[:, 7],
                        starts=np.array(starts), heroes=np.array([number[h] for h in hero_ids]))
    summary = dict(what='SUMO recording for the sensor calibration (kinematic, whole LA model)', total=args.total,
                   seed=args.seed, warm_s=args.warm, seconds=args.seconds, steps=len(starts) - 1, dt=.1,
                   heroes=hero_ids, hero_neighbours_at_start=[int(near[h]) for h in heroes], cars=names,
                   keep_m=KEEP_M, collisions=health.get('collisions'), teleports=health.get('teleports'))
    (out / 'recording.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    print(json.dumps({k: v for k, v in summary.items() if k != 'cars'}, indent=1))


def load_recording(run):
    run = Path(run)
    d = np.load(run / 'recording.npz')
    return d, json.loads((run / 'recording.json').read_text(encoding='utf-8'))


def step_rows(d, step):
    a, b = int(d['starts'][step]), int(d['starts'][step + 1])
    return {k: d[k][a:b] for k in ('car', 'x', 'y', 'z', 'angle', 'length', 'width', 'speed')}


# --- fit -------------------------------------------------------------------------------------------------------------
def _returns_on_cars(points, hero, before, after):
    """How many lidar returns fall on each car. `before` and `after` are the cars' poses at the two ends of the
    scan's 0.1 s; a car's outline is taken at both and at the middle, since the car moves while the lidar turns.
    Returns {car: count}."""
    from traffic import sensor_model as S
    counts = {}
    index_after = {int(c): i for i, c in enumerate(after['car'])}
    for i, car in enumerate(before['car']):
        car = int(car)
        j = index_after.get(car)
        if j is None or car == hero:
            continue
        length, width = before['length'][i], before['width'][i]
        inside = np.zeros(len(points), bool)
        for f in (0., .5, 1.):
            x = before['x'][i] + f * (after['x'][j] - before['x'][i])
            y = before['y'][i] + f * (after['y'][j] - before['y'][i])
            z = before['z'][i] + f * (after['z'][j] - before['z'][i])
            turn = ((after['angle'][j] - before['angle'][i] + 180.) % 360.) - 180.
            cx, cy, yaw = S.from_sumo(x, y, before['angle'][i] + f * turn, length)
            dx, dy = points[:, 0] - cx, points[:, 1] - cy
            along, across = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
            inside |= ((np.abs(along) <= length / 2 + MARGIN_M) & (np.abs(across) <= width / 2 + MARGIN_M)
                       & (points[:, 2] >= z + BODY_BAND_M[0]) & (points[:, 2] <= z + BODY_BAND_M[1]))
        counts[car] = int(inside.sum())
    return counts


def _logistic(X, y, iterations=80):
    """y in {0, 1} against the columns of X: P = 1 / (1 + exp(-X w)). Newton steps with a small ridge."""
    w = np.zeros(X.shape[1])
    w[1] = 1.
    for _ in range(iterations):
        p = 1. / (1. + np.exp(-X @ w))
        weight = np.maximum(p * (1. - p), 1e-9)
        step = np.linalg.solve((X * weight[:, None]).T @ X + 1e-6 * np.eye(len(w)), X.T @ (y - p))
        w += step
        if np.abs(step).max() < 1e-9:
            break
    return w


def fit(args):
    from traffic import sensor_model as S
    run = Path(args.run)
    d, info = load_recording(run)
    scans = np.load(run / 'scans.npz')
    capture = json.loads((run / 'capture.json').read_text(encoding='utf-8'))
    rows = []
    for k in range(0 if args.reuse else len(scans['scan_step'])):
        step, hero = int(scans['scan_step'][k]) + args.offset, int(scans['scan_hero'][k])
        if step < 0 or step + 1 >= len(d['starts']) - 1 or (args.every > 1 and k % args.every):
            continue
        points = scans['xyz'][int(scans['starts'][k]):int(scans['starts'][k + 1])].astype(float)
        before, after = step_rows(d, step), step_rows(d, step + 1)
        measured = _returns_on_cars(points, hero, before, after)
        # the cheap model for the same cars, at the middle of the scan
        common = [c for c in before['car'] if int(c) in set(map(int, after['car']))]
        bi = {int(c): i for i, c in enumerate(before['car'])}
        ai = {int(c): i for i, c in enumerate(after['car'])}
        mid = {key: np.array([(before[key][bi[int(c)]] + after[key][ai[int(c)]]) / 2. for c in common])
               for key in ('x', 'y', 'z', 'length', 'width', 'speed')}
        angle = np.array([before['angle'][bi[int(c)]] + (((after['angle'][ai[int(c)]] - before['angle'][bi[int(c)]]
                                                         + 180.) % 360.) - 180.) / 2. for c in common])
        x, y, yaw = S.from_sumo(mid['x'], mid['y'], angle, mid['length'])
        me = [int(c) for c in common].index(hero)
        sweep = S.scan(x, y, mid['z'], yaw, mid['length'], mid['width'], egos=[me])
        model = {int(common[t]): (int(h), int(sp), float(r), float(e)) for t, h, sp, r, e in
                 zip(sweep['target'], sweep['hits'], sweep['span'], sweep['range_m'], sweep['expected'])}
        for i, car in enumerate(common):
            car = int(car)
            if car == hero or abs(mid['z'][i] - mid['z'][me]) > S.SETTINGS['deck_dz_m']:
                continue
            distance = float(math.hypot(x[i] - x[me], y[i] - y[me]))
            if distance > S.SETTINGS['range_m'] + 10.:
                continue
            hits, span, model_range, expected = model.get(car, (0, 0, float('nan'), 0.))
            ahead = (x[i] - x[me]) * math.cos(yaw[me]) + (y[i] - y[me]) * math.sin(yaw[me])
            left = -(x[i] - x[me]) * math.sin(yaw[me]) + (y[i] - y[me]) * math.cos(yaw[me])
            heading = math.degrees(((yaw[i] - yaw[me] + math.pi) % (2 * math.pi)) - math.pi)
            rows.append(dict(step=step, hero=hero, car=car, distance_m=round(distance, 2), hits=hits, span=span,
                             ahead_m=round(float(ahead), 2), left_m=round(float(left), 2),
                             dz_m=round(float(mid['z'][i] - mid['z'][me]), 2), heading_deg=round(heading, 1),
                             model_range_m=model_range, returns=int(measured.get(car, 0)),
                             expected=expected))
    if args.reuse:
        table = dict(np.load(run / 'pairs.npz'))          # the sightings of an earlier `fit` on this run
        rows = table['step']
    else:
        if not rows:
            raise RuntimeError('No scans matched the recording')
        table = {k: np.array([r[k] for r in rows], float) for k in rows[0]}
        np.savez_compressed(run / f'pairs{args.tag}.npz', **table)
    detected = table['returns'] >= MIN_RETURNS
    seen = table['hits'] > 0
    # 1. returns per expected return (cars the model sees, with returns)
    both = seen & (table['returns'] > 0)
    scale = float(np.median(table['returns'][both] / table['expected'][both])) if both.any() else float('nan')
    # 2. detection against log expected returns
    #    'range' adds the nearest hit's range: at the same expected returns the lidar detects fewer cars far away
    columns = [np.ones(int(seen.sum())), np.log(np.maximum(table['expected'][seen] * scale, 1e-3))]
    if args.form == 'range':
        columns.append(table['model_range_m'][seen])
    w = _logistic(np.column_stack(columns), detected[seen].astype(float))
    b = float(w[1])
    midpoint = float(math.exp(-w[0] / b)) if b else float('nan')
    fitted = S.Detection(midpoint_returns=midpoint, slope=b, returns_scale=scale, fitted=True,
                         range_slope=float(w[2]) if args.form == 'range' else 0., hold_steps=args.hold,
                         source=f'{run.as_posix()} ({len(rows)} car sightings, RTX lidar light profile)')
    refit = fitted
    if args.use:
        # a check on a recording the fit has not seen: the saved numbers are scored as they are, and this
        # recording's own fit is reported beside them only to show how far the two are apart
        fitted = S.Detection.load(args.use)
        scale = fitted.returns_scale
    predicted = fitted.probability(table['expected'], table['model_range_m'])
    predicted[~seen] = 0.
    refit_predicted = refit.probability(table['expected'], table['model_range_m'])
    refit_predicted[~seen] = 0.
    base = float(detected.mean())

    def by_expected(lo, hi):
        m = (table['expected'] >= lo) & (table['expected'] < hi)
        if not m.any():
            return None
        return dict(expected=f'{lo:g} or more' if hi > 1e8 else f'{lo:g}-{hi:g}', sightings=int(m.sum()), lidar_detected=round(float(detected[m].mean()), 3),
                    model_probability=round(float(predicted[m].mean()), 3))

    def by_range(lo, hi):
        m = (table['distance_m'] >= lo) & (table['distance_m'] < hi)
        if not m.any():
            return None
        return dict(range=f'{lo}-{hi} m', sightings=int(m.sum()), lidar_detected=round(float(detected[m].mean()), 3),
                    model_seen=round(float(seen[m].mean()), 3), model_probability=round(float(predicted[m].mean()), 3),
                    lidar_returns_median=float(np.median(table['returns'][m])),
                    model_expected_median=round(float(np.median(table['expected'][m] * scale)), 1))
    agree_seen = float((seen == detected).mean())
    hidden = table['hits'] < table['span']
    summary = dict(
        what='cheap sensor model fitted to the RTX lidar (kinematic replay of SUMO on the LA model)',
        run=run.as_posix(), offset=args.offset, lidar_returns_on_cars=int(table['returns'].sum()), sightings=len(rows), scans=int(len(scans['scan_step'])),
        heroes=info['heroes'], lidar=capture.get('lidar'), detection_rule=f'{MIN_RETURNS} returns or more on the car',
        fit=dict(returns_scale=round(fitted.returns_scale, 4), midpoint_returns=round(fitted.midpoint_returns, 3),
                 slope=round(fitted.slope, 3), range_slope_per_m=round(fitted.range_slope, 5),
                 hold_steps=fitted.hold_steps),
        held_out=dict(fit_used=Path(args.use).as_posix(), fit_source=fitted.source,
                      this_recording_own_fit=dict(returns_scale=round(refit.returns_scale, 4),
                                                  midpoint_returns=round(refit.midpoint_returns, 3),
                                                  slope=round(refit.slope, 3),
                                                  range_slope_per_m=round(refit.range_slope, 5)),
                      brier_with_own_fit=round(float(((refit_predicted - detected) ** 2).mean()), 4),
                      log_return_correlation=round(float(np.corrcoef(
                          np.log(table['expected'][both]), np.log(table['returns'][both]))[0, 1]), 4)
                      if both.sum() > 2 else None) if args.use else None,
        lidar_detected_overall=round(base, 4), model_probability_overall=round(float(predicted.mean()), 4),
        brier_constant_rate=round(base * (1. - base), 4),
        by_expected=[r for r in (by_expected(lo, hi) for lo, hi in
                                 ((0., .5), (.5, 2.), (2., 3.), (3., 5.), (5., 10.), (10., 30.), (30., 1e9))) if r],
        agreement=dict(model_sees_equals_lidar_detects=round(agree_seen, 4),
                       lidar_detects_but_model_blind=int((detected & ~seen).sum()),
                       model_sees_but_lidar_misses=int((seen & ~detected).sum()),
                       brier_fitted=round(float(((predicted - detected) ** 2).mean()), 4)),
        occlusion=dict(partly_hidden_sightings=int((hidden & seen).sum()),
                       lidar_detected_when_model_fully_hidden=round(float(detected[~seen].mean()), 4)
                       if (~seen).any() else None),
        by_range=[r for r in (by_range(lo, lo + 20) for lo in range(0, 120, 20)) if r])
    if not args.use:
        fitted.save(run / f'detection-fit{args.tag}.json')
    (run / f'fit{args.tag}.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    print(json.dumps(summary, indent=1))


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='command', required=True)
    r = sub.add_parser('record')
    r.add_argument('--out', required=True)
    r.add_argument('--total', type=int, default=2000)
    r.add_argument('--heroes', type=int, default=3)
    r.add_argument('--warm', type=float, default=20.)
    r.add_argument('--seconds', type=float, default=30.)
    r.add_argument('--seed', type=int, default=1)
    f = sub.add_parser('fit')
    f.add_argument('--run', required=True)
    f.add_argument('--offset', type=int, default=0,
                   help='a scan saved after step k is compared with the poses of steps k+offset to k+offset+1')
    f.add_argument('--every', type=int, default=1, help='use every Nth scan (a quick look)')
    f.add_argument('--tag', default='')
    f.add_argument('--reuse', action='store_true', help='take the sightings from this run\'s pairs.npz')
    f.add_argument('--form', choices=('returns', 'range'), default='range',
                   help="the detection curve: on expected returns alone (v01) or with the range as well (v02)")
    f.add_argument('--hold', type=int, default=1,
                   help='steps a detection draw is held, written into the fit (chosen with sensor_tracker_eval.py)')
    f.add_argument('--use', help='score this saved detection-fit.json on the run instead of fitting (a held-out check)')
    args = parser.parse_args()
    (record if args.command == 'record' else fit)(args)


if __name__ == '__main__':
    main()
