"""Score the tracker with memory (traffic/sensor_tracker.py) on the sensor calibration recordings. Two steps:

    extract  for every (hero car, car, scan): where the RTX lidar measured the car, where the cheap sensor model
             puts it, and where it really was. Slow (it sorts every scan's returns onto cars); saved once.
    score    runs the tracker on the lidar's detections and on the cheap model's detections for several memory
             times, and compares what the hero car then knows with the truth.

The user, December 3, 2026: "do avs usually get object permanence", then "Yes, build tracker".

Everything is a kinematic replay of SUMO positions on the LA model: no physics, no policy, nothing trained. The
tracker never reads a car's identity; identities are used here only to score it.

    python experiments/sensor_tracker_eval.py extract --run outputs/sensor-model/calib-02
    python experiments/sensor_tracker_eval.py score --run outputs/sensor-model/calib-02 \
        --fit documentation/evidence/sensor-model-v01/detection-fit-v02.json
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

from experiments.sensor_calibration import BODY_BAND_M, MARGIN_M, MIN_RETURNS, load_recording, step_rows  # noqa: E402

DT = .1
ON_CAR_M = 2.          # a track this close to a car's outline counts as on that car
MEMORIES_S = (0., .5, 1., 2., 3.)
COAST_S = ((0., .5), (.5, 1.), (1., 2.), (2., 3.))   # time on memory, for "is the track still on its car"
BRAKING_MS2 = 1.5      # a car decelerating at least this hard (true, over 0.4 s) is braking
KEYS = ('step', 'hero', 'car', 'x', 'y', 'vx', 'vy', 'yaw', 'length', 'width', 'ego_x', 'ego_y', 'ego_vx', 'ego_vy',
        'distance_m', 'returns', 'lidar_x', 'lidar_y', 'expected', 'model_x', 'model_y')


# --- extract ---------------------------------------------------------------------------------------------------------
def _lidar_on_cars(points, me_xy, before, after, cars):
    """For each car: how many returns fall on it, and the measured point (nearest return's range along the bearing
    of the returns' middle, from the sensor). Same outline test as the calibration's count."""
    from traffic import sensor_model as S
    bi = {int(c): i for i, c in enumerate(before['car'])}
    ai = {int(c): i for i, c in enumerate(after['car'])}
    out = {}
    for car in cars:
        i, j = bi[car], ai[car]
        length, width = before['length'][i], before['width'][i]
        inside = np.zeros(len(points), bool)
        turn = ((after['angle'][j] - before['angle'][i] + 180.) % 360.) - 180.
        for f in (0., .5, 1.):
            x = before['x'][i] + f * (after['x'][j] - before['x'][i])
            y = before['y'][i] + f * (after['y'][j] - before['y'][i])
            z = before['z'][i] + f * (after['z'][j] - before['z'][i])
            cx, cy, yaw = S.from_sumo(x, y, before['angle'][i] + f * turn, length)
            dx, dy = points[:, 0] - cx, points[:, 1] - cy
            along, across = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
            inside |= ((np.abs(along) <= length / 2 + MARGIN_M) & (np.abs(across) <= width / 2 + MARGIN_M)
                       & (points[:, 2] >= z + BODY_BAND_M[0]) & (points[:, 2] <= z + BODY_BAND_M[1]))
        n = int(inside.sum())
        if not n:
            out[car] = (0, math.nan, math.nan)
            continue
        d = points[inside, :2] - me_xy
        nearest = float(np.hypot(d[:, 0], d[:, 1]).min())
        bearing = math.atan2(float(d[:, 1].mean()), float(d[:, 0].mean()))
        out[car] = (n, me_xy[0] + nearest * math.cos(bearing), me_xy[1] + nearest * math.sin(bearing))
    return out


def extract(args):
    from traffic import sensor_model as S
    run = Path(args.run)
    d, info = load_recording(run)
    scans = np.load(run / 'scans.npz')
    rows = []
    for k in range(len(scans['scan_step'])):
        step, hero = int(scans['scan_step'][k]), int(scans['scan_hero'][k])
        if step < 0 or step + 1 >= len(d['starts']) - 1:
            continue
        points = scans['xyz'][int(scans['starts'][k]):int(scans['starts'][k + 1])].astype(float)
        before, after = step_rows(d, step), step_rows(d, step + 1)
        after_cars = set(map(int, after['car']))
        common = [int(c) for c in before['car'] if int(c) in after_cars]
        bi = {int(c): i for i, c in enumerate(before['car'])}
        ai = {int(c): i for i, c in enumerate(after['car'])}
        mid = {key: np.array([(before[key][bi[c]] + after[key][ai[c]]) / 2. for c in common])
               for key in ('x', 'y', 'z', 'length', 'width', 'speed')}
        angle = np.array([before['angle'][bi[c]] + (((after['angle'][ai[c]] - before['angle'][bi[c]] + 180.) % 360.)
                                                    - 180.) / 2. for c in common])
        x, y, yaw = S.from_sumo(mid['x'], mid['y'], angle, mid['length'])
        # the car's velocity over the scan, from the two recorded poses (SUMO's speed is along the lane)
        xb, yb, _ = S.from_sumo(*(np.array([before[key][bi[c]] for c in common]) for key in ('x', 'y', 'angle', 'length')))
        xa, ya, _ = S.from_sumo(*(np.array([after[key][ai[c]] for c in common]) for key in ('x', 'y', 'angle', 'length')))
        vx, vy = (xa - xb) / DT, (ya - yb) / DT
        me = common.index(hero)
        near = [c for i, c in enumerate(common) if c != hero
                and abs(mid['z'][i] - mid['z'][me]) <= S.SETTINGS['deck_dz_m']
                and math.hypot(x[i] - x[me], y[i] - y[me]) <= S.SETTINGS['range_m'] + 10.]
        measured = _lidar_on_cars(points, np.array([x[me], y[me]]), before, after, near)
        sweep = S.scan(x, y, mid['z'], yaw, mid['length'], mid['width'], egos=[me])
        model = {common[t]: (float(e), float(x[me] + r * math.cos(b)), float(y[me] + r * math.sin(b)))
                 for t, r, b, e in zip(sweep['target'], sweep['range_m'], sweep['bearing'], sweep['expected'])}
        index = {c: i for i, c in enumerate(common)}
        for car in near:
            i = index[car]
            n, lx, ly = measured[car]
            expected, mx, my = model.get(car, (0., math.nan, math.nan))
            rows.append((step, hero, car, x[i], y[i], vx[i], vy[i], yaw[i], mid['length'][i], mid['width'][i],
                         x[me], y[me], vx[me], vy[me], math.hypot(x[i] - x[me], y[i] - y[me]), n, lx, ly,
                         expected, mx, my))
    table = np.array(rows, float)
    np.savez_compressed(run / 'tracker-input.npz', **{key: table[:, i] for i, key in enumerate(KEYS)})
    print(json.dumps(dict(run=run.as_posix(), sightings=len(rows), heroes=info['heroes'],
                          lidar_detected=round(float((table[:, KEYS.index('returns')] >= MIN_RETURNS).mean()), 4))))


# --- score -----------------------------------------------------------------------------------------------------------
def outline_distance(px, py, cx, cy, yaw, length, width):
    """Distance from a point to a car's outline (0 inside)."""
    dx, dy = px - cx, py - cy
    along, across = dx * np.cos(yaw) + dy * np.sin(yaw), -dx * np.sin(yaw) + dy * np.cos(yaw)
    return np.hypot(np.maximum(np.abs(along) - length / 2., 0.), np.maximum(np.abs(across) - width / 2., 0.))


def run_tracker(t, hero, detected, px, py, settings, version='v1', rate=None):
    """One hero car's sightings through the tracker. Returns, per step, the confirmed tracks and the sightings.
    `rate`: a radar range rate per sighting (NaN where none), passed to the v2 tracker."""
    from traffic import sensor_model as S
    from traffic.sensor_tracker import FleetTracker, FleetTrackerV2
    tracker = FleetTrackerV2(settings) if version == 'v2' else FleetTracker(settings)
    reach = S.SETTINGS['range_m']
    m = t['hero'] == hero
    steps = np.unique(t['step'][m]).astype(int)
    out = []
    for step in range(int(steps.min()), int(steps.max()) + 1):
        rows = np.flatnonzero(m & (t['step'] == step))
        if not len(rows):                                  # the hero car is always recorded; keep time moving
            continue
        seen = rows[detected[rows]]
        extra = {}
        if version == 'v2':
            extra = dict(ego_x=[t['ego_x'][rows[0]]], ego_y=[t['ego_y'][rows[0]]],
                         det_range_rate=None if rate is None else rate[seen])
        tracks = tracker.update(step * DT, ids=[hero], vx=[t['ego_vx'][rows[0]]], vy=[t['ego_vy'][rows[0]]],
                                det_ego=np.zeros(len(seen), int), det_x=px[seen], det_y=py[seen],
                                det_tag=t['car'][seen].astype(int), **extra)
        # scored: reported tracks inside the sensor's reach (a car further off is not among the sightings)
        inside = tracks['confirmed'] & (np.hypot(tracks['x'] - t['ego_x'][rows[0]], tracks['y'] - t['ego_y'][rows[0]])
                                        <= reach)
        out.append((rows, {k: v[inside] for k, v in tracks.items() if isinstance(v, np.ndarray)}))
    return out


def measure(t, frames, detected):
    """What the hero car knows against the truth, over all its steps."""
    n = len(t['step'])
    known = np.zeros(n, bool)                             # a confirmed track lies on this car
    coasted = np.zeros(n, bool)                           # ... and it is running on memory, not a fresh detection
    speed_track = np.full(n, np.nan)                      # the track's speed along the car's heading (3+ hits)
    sigma = np.full(n, np.nan)                            # the track's own speed standard deviation (v2)
    position, speed, ghosts, tracks, switches = [], [], 0, 0, 0
    last_id = {}
    holds = np.zeros((len(COAST_S), 3), int)              # running on memory: on its own car, another car, no car
    for rows, tr in frames:
        tracks += len(tr['x'])
        if not len(tr['x']):
            continue
        d = outline_distance(tr['x'][:, None], tr['y'][:, None], t['x'][rows][None, :], t['y'][rows][None, :],
                             t['yaw'][rows][None, :], t['length'][rows][None, :], t['width'][rows][None, :])
        nearest_car = d.argmin(1)
        on = d[np.arange(len(tr['x'])), nearest_car] <= ON_CAR_M
        ghosts += int((~on).sum())                        # a track with no car under it
        own = on & (t['car'][rows][nearest_car].astype(int) == tr['tag'])
        for b, (lo, hi) in enumerate(COAST_S):
            c = (tr['coasted_s'] > lo + 1e-9) & (tr['coasted_s'] <= hi + 1e-9)
            holds[b] += (int((c & own).sum()), int((c & on & ~own).sum()), int((c & ~on).sum()))
        best = d.argmin(0)                                # for each car, its nearest track
        near = d[best, np.arange(len(rows))] <= ON_CAR_M
        known[rows[near]] = True
        coasted[rows[near]] = tr['coasted_s'][best[near]] > 1e-9
        position.extend(d[best[near], np.arange(len(rows))[near]])
        sure = tr['hits'][best[near]] >= 3               # a speed needs a few detections to mean anything
        speed.extend(np.hypot(tr['vx'][best[near]] - t['vx'][rows[near]], tr['vy'][best[near]] - t['vy'][rows[near]])
                     [sure])
        r = rows[near][sure]
        k = best[near][sure]
        speed_track[r] = tr['vx'][k] * np.cos(t['yaw'][r]) + tr['vy'][k] * np.sin(t['yaw'][r])
        if 'speed_sigma_ms' in tr:
            sigma[r] = tr['speed_sigma_ms'][k]
        for car, track_id in zip(t['car'][rows[near]].astype(int), tr['id'][best[near]]):
            key = (int(t['hero'][rows[0]]), car)
            if key in last_id and last_id[key] != track_id:
                switches += 1
            last_id[key] = track_id
    return known, coasted, np.array(position), np.array(speed), ghosts, tracks, switches, holds, speed_track, sigma


def truth_motion(t):
    """Each sighting's true speed along the car's heading and its acceleration (central difference over 0.4 s of
    the recorded poses, per hero car and car), and whether the car is ahead of the hero car in its direction of
    travel (a leader: within 80 m ahead, 5 m to either side, heading within 30 degrees)."""
    speed = t['vx'] * np.cos(t['yaw']) + t['vy'] * np.sin(t['yaw'])
    accel = np.full(len(speed), np.nan)
    order = np.lexsort((t['step'], t['car'], t['hero']))
    h, c, st, v = t['hero'][order], t['car'][order], t['step'][order], speed[order]
    k = 2
    ok = (h[2 * k:] == h[:-2 * k]) & (c[2 * k:] == c[:-2 * k]) & (st[2 * k:] - st[:-2 * k] == 2 * k)
    a = np.full(len(v), np.nan)
    a[k:-k][ok] = (v[2 * k:][ok] - v[:-2 * k][ok]) / (2 * k * DT)
    accel[order] = a
    hero_heading = np.arctan2(t['ego_vy'], t['ego_vx'])
    dx, dy = t['x'] - t['ego_x'], t['y'] - t['ego_y']
    along = dx * np.cos(hero_heading) + dy * np.sin(hero_heading)
    across = -dx * np.sin(hero_heading) + dy * np.cos(hero_heading)
    turn = np.abs((t['yaw'] - hero_heading + np.pi) % (2 * np.pi) - np.pi)
    moving = np.hypot(t['ego_vx'], t['ego_vy']) > 1.
    leader = moving & (along > 0) & (along <= 80.) & (np.abs(across) <= 5.) & (turn <= np.radians(30.))
    return speed, accel, leader


def latency(t, known, within=80., after_s=1.):
    """For each (hero car, car) that comes within `within` metres after the first `after_s` seconds and was not
    known before: seconds from then until a track lies on it."""
    order = np.lexsort((t['step'], t['car'], t['hero']))
    h, c, st, dist = (t[k][order] for k in ('hero', 'car', 'step', 'distance_m'))
    kn = known[order]
    first_step = t['step'].min()
    split = np.flatnonzero((np.diff(h) != 0) | (np.diff(c) != 0)) + 1
    out = []
    for a, b in zip(np.r_[0, split], np.r_[split, len(h)]):
        close = np.flatnonzero(dist[a:b] <= within)
        if not len(close) or st[a + close[0]] < first_step + after_s / DT:
            continue
        i = a + close[0]
        if kn[a:i].any():                                  # already known further out
            continue
        later = np.flatnonzero(kn[i:b])
        out.append((st[i + later[0]] - st[i]) * DT if len(later) else np.inf)
    return np.array(out, float)


def model_points(t, fit, seed, noisy):
    """The cheap model's measured point for every sighting: its nearest range along the car's bearing, with the
    fit's range and bearing errors drawn as `sensor_model.detect` draws them when `noisy`."""
    from traffic import sensor_model as S
    if not noisy:
        return t['model_x'], t['model_y']
    r = np.hypot(t['model_x'] - t['ego_x'], t['model_y'] - t['ego_y'])
    b = np.arctan2(t['model_y'] - t['ego_y'], t['model_x'] - t['ego_x'])
    range_noise, bearing_noise = fit.noise(seed, t['step'].astype(np.int64), t['hero'].astype(np.uint64),
                                           t['car'].astype(np.uint64))
    r = r + fit.range_bias_m + fit.range_sigma_m * range_noise
    b = b + fit.bearing_sigma_rad * bearing_noise
    return t['ego_x'] + r * np.cos(b), t['ego_y'] + r * np.sin(b)


def radar_rates(t, seed, settings):
    """A simulated radar range rate per sighting (traffic/sensor_radar.py): the true rate along the line of sight
    from the hero car to the car, with the radar's noise, where the radar reaches; NaN elsewhere."""
    from traffic import sensor_radar as R
    return R.range_rate(t['ego_x'], t['ego_y'], t['ego_vx'], t['ego_vy'], t['x'], t['y'], t['vx'], t['vy'],
                        seed=seed, step=t['step'].astype(np.int64), ego=t['hero'].astype(np.uint64),
                        target=t['car'].astype(np.uint64), settings=settings)


def score(args):
    from traffic import sensor_model as S
    from traffic import sensor_tracker as T
    run = Path(args.run)
    info = json.loads((run / 'recording.json').read_text(encoding='utf-8'))
    t = dict(np.load(run / 'tracker-input.npz'))
    fit = S.Detection.load(args.fit)
    for item in args.model_set:
        key, value = item.split('=')
        setattr(fit, key, type(getattr(fit, key))(value))
    lidar = t['returns'] >= MIN_RETURNS
    p = fit.probability(t['expected'], np.hypot(t['model_x'] - t['ego_x'], t['model_y'] - t['ego_y']))
    p[t['expected'] <= 0] = 0.
    if args.hold:
        fit.hold_steps = args.hold
    model = fit.uniform(args.seed, t['step'].astype(np.int64), t['hero'].astype(np.uint64),
                        t['car'].astype(np.uint64)) < p
    mx, my = model_points(t, fit, args.seed, args.noise)
    sources = dict(lidar=(lidar, t['lidar_x'], t['lidar_y']), model=(model, mx, my))
    sources = {k: v for k, v in sources.items() if k in args.sources}
    bands = ((0, 20), (20, 40), (40, 60), (60, 80), (80, 100), (100, 120))
    heroes = np.unique(t['hero']).astype(int)
    true_speed, true_accel, leader = truth_motion(t)
    braking = np.isfinite(true_accel) & (true_accel <= -BRAKING_MS2)
    rate = radar_rates(t, args.seed, None) if args.radar else None

    # do misses come in runs? (the earlier claim "five scans give about 99%" assumed they do not)
    runs = {}
    for name, (detected, _, _) in sources.items():
        order = np.lexsort((t['step'], t['car'], t['hero']))
        same = (np.diff(t['hero'][order]) == 0) & (np.diff(t['car'][order]) == 0) & (np.diff(t['step'][order]) == 1)
        now, before = detected[order][1:][same], detected[order][:-1][same]
        rows = []
        for lo, hi in bands:
            band = (t['distance_m'][order][1:][same] >= lo) & (t['distance_m'][order][1:][same] < hi)
            if band.sum() < 50 or (~before[band]).sum() < 20:
                continue
            miss = float((~now[band]).mean())
            rows.append(dict(range=f'{lo}-{hi} m', miss=round(miss, 3),
                             miss_after_a_miss=round(float((~now[band & ~before]).mean()), 3),
                             miss_after_a_detection=round(float((~now[band & before]).mean()), 3)
                             if (band & before).any() else None))
        runs[name] = rows

    defaults = T.SETTINGS_V2 if args.tracker == 'v2' else T.SETTINGS
    base = dict(defaults)
    for item in args.set:
        key, value = item.split('=')
        base[key] = type(defaults[key])(value)
    results = []
    for name, (detected, px, py) in sources.items():
        for memory in args.memories:
            settings = dict(base, memory_s=memory)
            known = np.zeros(len(lidar), bool)
            coasted = np.zeros(len(lidar), bool)
            speed_track = np.full(len(lidar), np.nan)
            sigma = np.full(len(lidar), np.nan)
            position, speed, ghosts, tracks, switches = [], [], 0, 0, 0
            holds = np.zeros((len(COAST_S), 3), int)
            for hero in heroes:
                frames = run_tracker(t, hero, detected, px, py, settings, args.tracker, rate)
                k, c, pe, se, g, n, sw, h, st, sg = measure(t, frames, detected)
                known |= k
                coasted |= c
                have = np.isfinite(st)
                speed_track[have], sigma[have] = st[have], sg[have]
                position.append(pe)
                speed.append(se)
                ghosts, tracks, switches, holds = ghosts + g, tracks + n, switches + sw, holds + h
            position, speed = np.concatenate(position), np.concatenate(speed)
            error = speed_track - true_speed                # positive: the track thinks the car is faster
            def errors(mask):
                e = error[mask & np.isfinite(error)]
                if not len(e):
                    return None
                out = dict(sightings=int(len(e)), median_signed=round(float(np.median(e)), 2),
                           median_abs=round(float(np.median(np.abs(e))), 2),
                           p95_abs=round(float(np.percentile(np.abs(e), 95)), 2))
                z = (e / sigma[mask & np.isfinite(error)])
                if np.isfinite(z).any():
                    out['within_2_sigma'] = round(float((np.abs(z[np.isfinite(z)]) <= 2.).mean()), 3)
                return out
            late = latency(t, known)
            row = dict(detections=name, tracker=args.tracker, memory_s=memory,
                       detected_this_scan=round(float(detected.mean()), 4),
                       known=round(float(known.mean()), 4), known_on_memory=round(float(coasted.mean()), 4),
                       tracks=tracks, ghost_tracks=ghosts, ghost_share=round(ghosts / max(tracks, 1), 4),
                       track_changes=switches,
                       on_memory=[dict(coasted_s=f'{lo:g}-{hi:g}', tracks=int(h.sum()),
                                       on_its_car=round(float(h[0] / max(h.sum(), 1)), 3),
                                       on_another_car=round(float(h[1] / max(h.sum(), 1)), 3),
                                       on_no_car=round(float(h[2] / max(h.sum(), 1)), 3))
                                  for (lo, hi), h in zip(COAST_S, holds) if h.sum()],
                       position_error_m=dict(median=round(float(np.median(position)), 2),
                                             p95=round(float(np.percentile(position, 95)), 2)) if len(position) else None,
                       speed_error_ms=dict(median=round(float(np.median(speed)), 2),
                                           p95=round(float(np.percentile(speed, 95)), 2)) if len(speed) else None,
                       speed_along_heading=dict(all=errors(np.ones(len(error), bool)),
                                                braking=errors(braking), braking_leaders=errors(braking & leader),
                                                leaders=errors(leader)),
                       first_known_within_80m=dict(cars=int(len(late)),
                                                   median_s=round(float(np.median(late)), 2) if len(late) else None,
                                                   over_0_5_s=round(float((late > .5 + 1e-9).mean()), 3) if len(late) else None,
                                                   over_1_s=round(float((late > 1. + 1e-9).mean()), 3) if len(late) else None),
                       by_range=[dict(range=f'{lo}-{hi} m',
                                      detected_this_scan=round(float(detected[b].mean()), 3),
                                      known=round(float(known[b].mean()), 3))
                                 for lo, hi in bands
                                 for b in [(t['distance_m'] >= lo) & (t['distance_m'] < hi)] if b.any()])
            results.append(row)
            print(json.dumps({k: v for k, v in row.items() if k not in ('by_range', 'on_memory')}), flush=True)
    summary = dict(what='tracker with memory on the calibration recording (kinematic replay of SUMO on the LA model)',
                   run=run.as_posix(), heroes=info['heroes'], sightings=int(len(lidar)), fit=fit.source,
                   seed=args.seed, tracker_version=args.tracker, tracker=base, hold_steps=fit.hold_steps,
                   model_noise=dict(applied=bool(args.noise), range_sigma_m=fit.range_sigma_m,
                                    bearing_sigma_rad=fit.bearing_sigma_rad),
                   radar=bool(args.radar), on_car_m=ON_CAR_M, braking_ms2=BRAKING_MS2,
                   braking_sightings=int(braking.sum()), braking_leader_sightings=int((braking & leader).sum()),
                   detection_rule=f'lidar: {MIN_RETURNS} returns or more on the car; model: a draw from the fitted curve',
                   misses_in_a_row=runs, results=results)
    (run / f'tracker{args.tag}.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')


def jitter(t, px, py, detected, bands):
    """How much a car's measured point moves from one scan to the next, beyond the car's own motion: per range band,
    the spread (interquartile range / 1.349) of the change, along and across the line of sight."""
    order = np.lexsort((t['step'], t['car'], t['hero']))
    o = {k: t[k][order] for k in ('hero', 'car', 'step', 'x', 'y', 'ego_x', 'ego_y', 'distance_m')}
    px, py, ok = px[order], py[order], detected[order] & np.isfinite(px[order])
    same = (np.diff(o['hero']) == 0) & (np.diff(o['car']) == 0) & (np.diff(o['step']) == 1) & ok[1:] & ok[:-1]
    rx, ry = px - o['x'], py - o['y']                     # the point relative to the car's middle
    ux, uy = o['x'] - o['ego_x'], o['y'] - o['ego_y']
    norm = np.maximum(np.hypot(ux, uy), 1e-9)
    ux, uy = ux / norm, uy / norm
    dx, dy = np.diff(rx), np.diff(ry)
    along, across = dx * ux[1:] + dy * uy[1:], -dx * uy[1:] + dy * ux[1:]
    spread = lambda v: float(np.subtract(*np.percentile(v, [75, 25])) / 1.349) if len(v) > 30 else math.nan
    out = []
    for lo, hi in bands:
        b = same & (o['distance_m'][1:] >= lo) & (o['distance_m'][1:] < hi)
        out.append(dict(range=f'{lo}-{hi} m', pairs=int(b.sum()), along=round(spread(along[b]), 4),
                        across=round(spread(across[b]), 4)))
    return out


def noise(args):
    """Choose the cheap model's point errors (range and bearing) so that its points jitter from scan to scan as
    much as the RTX lidar's do, on this run; or, with --use, score a saved choice on another run."""
    from traffic import sensor_model as S
    run = Path(args.run)
    t = dict(np.load(run / 'tracker-input.npz'))
    fit = S.Detection.load(args.fit)
    bands = ((0, 20), (20, 40), (40, 60), (60, 80), (80, 100), (100, 120))
    lidar = jitter(t, t['lidar_x'], t['lidar_y'], t['returns'] >= MIN_RETURNS, bands)
    model_seen = np.isfinite(t['model_x'])                # the model's point where it sees the car at all

    def cost(range_sigma, bearing_sigma):
        fit.range_sigma_m, fit.bearing_sigma_rad = range_sigma, bearing_sigma
        mx, my = model_points(t, fit, args.seed, True)
        model = jitter(t, mx, my, model_seen, bands)
        total = sum((m['along'] - l['along']) ** 2 + (m['across'] - l['across']) ** 2
                    for m, l in zip(model, lidar) if not math.isnan(l['along']))
        return total, model
    if args.use:
        used = S.Detection.load(args.use)
        chosen = (used.range_sigma_m, used.bearing_sigma_rad)
        grid = [chosen, (0., 0.)]
    else:
        grid = [(r, b) for r in (0., .02, .04, .06, .08, .1) for b in (0., .001, .0015, .002, .0025, .003, .004)]
    rows = []
    for r, b in grid:
        total, model = cost(r, b)
        rows.append(dict(range_sigma_m=r, bearing_sigma_rad=b, squared_difference=round(total, 5), model=model))
    best = min(rows, key=lambda row: row['squared_difference']) if not args.use else rows[0]
    summary = dict(what="the cheap model's point jitter against the RTX lidar's (kinematic replay of SUMO on the LA model)",
                   run=run.as_posix(), lidar=lidar, chosen=best, without_noise=next(
                       row for row in rows if row['range_sigma_m'] == 0. and row['bearing_sigma_rad'] == 0.),
                   searched=None if args.use else [{k: v for k, v in row.items() if k != 'model'} for row in rows])
    (run / f'noise{args.tag}.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    print(json.dumps(dict(lidar=lidar, chosen={k: v for k, v in best.items()}), indent=1))
    if args.fit_out:
        fit.range_sigma_m, fit.bearing_sigma_rad = best['range_sigma_m'], best['bearing_sigma_rad']
        fit.source += f'; point errors chosen on {run.as_posix()} by experiments/sensor_tracker_eval.py noise'
        Path(args.fit_out).parent.mkdir(parents=True, exist_ok=True)
        fit.save(args.fit_out)


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='command', required=True)
    e = sub.add_parser('extract')
    e.add_argument('--run', required=True)
    s = sub.add_parser('score')
    s.add_argument('--run', required=True)
    s.add_argument('--fit', default='documentation/evidence/sensor-model-v01/detection-fit-v02.json')
    s.add_argument('--seed', type=int, default=0)
    s.add_argument('--tag', default='')
    s.add_argument('--hold', type=int, help='hold the model draw this many steps instead of the fit file value')
    s.add_argument('--set', nargs='*', default=[], metavar='KEY=VALUE', help='tracker settings to change')
    s.add_argument('--tracker', default='v1', choices=('v1', 'v2'))
    s.add_argument('--memories', type=float, nargs='*', default=list(MEMORIES_S))
    s.add_argument('--sources', nargs='*', default=['lidar', 'model'], choices=('lidar', 'model'))
    s.add_argument('--noise', action='store_true', help="draw the fit's range and bearing errors on the model's point")
    s.add_argument('--model-set', nargs='*', default=[], metavar='KEY=VALUE', help='Detection fields to change')
    s.add_argument('--radar', action='store_true', help='pass a simulated radar range rate to the v2 tracker')
    n = sub.add_parser('noise')
    n.add_argument('--run', required=True)
    n.add_argument('--fit', default='documentation/evidence/sensor-model-v01/detection-fit-v02.json')
    n.add_argument('--seed', type=int, default=0)
    n.add_argument('--tag', default='')
    n.add_argument('--use', help='a fit file whose point errors to score here, without choosing')
    n.add_argument('--fit-out', help='write the fit with the chosen point errors here')
    args = parser.parse_args()
    dict(extract=extract, score=score, noise=noise)[args.command](args)


if __name__ == '__main__':
    main()
