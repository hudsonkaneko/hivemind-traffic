"""A tracker with memory for every sensing car: what a car still knows about the cars around it when a scan misses
them or another car hides them.

The user, December 3, 2026: "do avs usually get object permanence", then "Yes, build tracker".

The cheap sensor model (traffic/sensor_model.py) answers "what is detected in this scan". On its own a car would
forget a neighbour the moment it is missed or hidden. This sits between the sensor and the driver: each sensing car
keeps a list of tracks, and a track that gets no detection is carried forward on its last speed for `memory_s`
before it is dropped.

What it does, for all sensing cars in one pass each 0.1 s step:

- **Predict.** Every track moves by its speed times the step.
- **Associate by position only.** A detection goes to the nearest predicted track of the same sensing car within
  `gate_m` (the September tracker's 4 m, traffic/lidar_tracking.py), nearest pairs first, one detection per track.
  A track seen once has no speed of its own yet, so its gate is `new_gate_m`. The tracker never reads which car a
  detection came from; `det_tag` is carried along untouched so a test can score the result.
- **Update.** An alpha-beta filter: the position moves `alpha` of the way to the detection, the speed changes by
  `beta` times the miss over the time since the track was last seen.
- **Start.** A detection with no track starts one, with the sensing car's own speed as its first guess (the cars
  around a car mostly move as it does). On its second detection its speed becomes the move between the two. It is
  reported only once it has `confirm_hits` detections.
- **Remember.** A track with no detection is kept, moving at its last speed, until it has gone `memory_s` without
  one. `coasted_s` says how long it has been running on memory.

What it assumes and does not do:

- The sensing car knows its own position and speed exactly (its odometry).
- A detection is one point: the nearest return's range along the bearing of the car's middle. No outline, no
  heading, no size.
- No reasoning about what is hidden: a track in plain view that gets no detection is kept as long as one behind a
  truck.
- A track on memory moves in a straight line at its last speed. A car that brakes, speeds up or follows a curve
  leaves it behind, which is why the memory is short.

Arrays throughout; one call handles every sensing car.
"""
from __future__ import annotations

import numpy as np

SETTINGS = dict(
    gate_m=4.,          # a detection this close to a predicted track is that track (the September tracker's value)
    new_gate_m=7.,      # ... for a track seen once, whose speed is still the sensing car's own
    memory_s=1.,        # a track is carried this long without a detection (see below)
    confirm_hits=2,     # detections before a track is reported
    alpha=.7,           # share of the miss the position takes
    beta=.2,            # share of the miss the speed takes
    beta_new=1.,        # ... on a track's second detection: the speed is then the move between the two detections
)
# alpha, beta, beta_new and memory_s were chosen on the first calibration recording's RTX lidar detections
# (outputs/sensor-model/calib-01, December 3, 2026) and then checked on the second. Tracks running on memory were
# still on their own car 96% of the time in the first 0.5 s, 78% from 0.5 to 1 s, 51% from 1 to 2 s and 23% from
# 2 to 3 s, so the memory is 1 s. documentation/sensor-tracker-v01.md has the tables.

_FIELDS = dict(ego=np.int64, id=np.int64, x=float, y=float, vx=float, vy=float, seen=float, born=float,
               hits=np.int64, tag=np.int64)


def points(sweep, x, y):
    """The measured points of a sweep or of `sensor_model.detect`'s output, in world coordinates: the nearest
    return's range along the bearing, from each sensing car's position."""
    r = sweep.get('measured_range_m', sweep['range_m'])
    b = sweep.get('measured_bearing', sweep['bearing'])    # with bearing noise (sensor_model v02), if drawn
    ego = sweep['ego']
    return np.asarray(x, float)[ego] + r * np.cos(b), np.asarray(y, float)[ego] + r * np.sin(b)


def _match(det, trk, distance, n_det, n_trk):
    """Nearest pairs first, each detection and each track used once. `det`, `trk`: candidate pairs. (v02: the first
    pair of each detection and of each track is found by writing positions in reverse, not by sorting; the result
    is the same.)"""
    order = np.argsort(distance, kind='stable')
    det, trk = det[order], trk[order]
    det_done, trk_done = np.zeros(n_det, bool), np.zeros(n_trk, bool)
    first_det, first_trk = np.empty(n_det, np.int64), np.empty(n_trk, np.int64)
    out_det, out_trk = [], []
    while len(det):
        position = np.arange(len(det))
        first_det[det[::-1]] = position[::-1]              # the last write wins: each one's first (nearest) pair
        first_trk[trk[::-1]] = position[::-1]
        take = (first_det[det] == position) & (first_trk[trk] == position)
        out_det.append(det[take])
        out_trk.append(trk[take])
        det_done[det[take]] = True
        trk_done[trk[take]] = True
        left = ~(det_done[det] | trk_done[trk])
        det, trk = det[left], trk[left]
    if not out_det:
        return np.zeros(0, int), np.zeros(0, int)
    return np.concatenate(out_det), np.concatenate(out_trk)


class FleetTracker:
    """Tracks for every sensing car. `update` takes one step's detections and returns every track still held."""

    def __init__(self, settings=None):
        self.s = dict(SETTINGS, **(settings or {}))
        self.time = None
        self.next_id = 1
        self.tracks = {k: np.zeros(0, dtype) for k, dtype in _FIELDS.items()}

    def update(self, time, ids, vx, vy, det_ego, det_x, det_y, det_tag=None):
        """time: seconds, increasing. ids: a stable integer for each sensing car present now. vx, vy: their own
        velocities (a new track's first guess). det_ego: for each detection, the index into `ids` of the car that
        made it. det_x, det_y: the measured points, world metres. det_tag: any integer to carry along (tests use
        the true car). Returns arrays over the tracks held after this step: ego (the stable id), ego_index, id,
        x, y, vx, vy, coasted_s, age_s, hits, confirmed, tag."""
        s, a = self.s, self.tracks
        time = float(time)
        if self.time is not None and time <= self.time:
            raise ValueError('time must increase')
        dt = 0. if self.time is None else time - self.time
        ids = np.asarray(ids, np.int64)
        if len(np.unique(ids)) != len(ids):
            raise ValueError('ids must be unique')
        vx, vy = np.asarray(vx, float), np.asarray(vy, float)
        det_ego = np.asarray(det_ego, np.int64)
        det_x, det_y = np.asarray(det_x, float), np.asarray(det_y, float)
        det_tag = np.full(len(det_ego), -1, np.int64) if det_tag is None else np.asarray(det_tag, np.int64)
        eps = 1e-9

        # tracks of cars that left, and tracks too old to take a detection, go; the rest move on their speed
        order = np.argsort(ids, kind='stable')
        if len(ids):
            slot = np.clip(np.searchsorted(ids[order], a['ego']), 0, len(ids) - 1)
            keep = (ids[order][slot] == a['ego']) & (time - a['seen'] <= s['memory_s'] + dt + eps)
        else:
            slot, keep = np.zeros(len(a['ego']), int), np.zeros(len(a['ego']), bool)
        a = {k: v[keep] for k, v in a.items()}
        ego_index = order[slot[keep]] if len(ids) else np.zeros(0, int)
        a['x'] = a['x'] + a['vx'] * dt
        a['y'] = a['y'] + a['vy'] * dt

        # candidate pairs: each detection against the tracks of its own sensing car
        n_det, n_trk = len(det_ego), len(a['ego'])
        matched_det, matched_trk = np.zeros(0, int), np.zeros(0, int)
        if n_det and n_trk:
            by_ego = np.argsort(ego_index, kind='stable')
            count = np.bincount(ego_index, minlength=len(ids))
            start = np.cumsum(count) - count
            per_det = count[det_ego]
            pair_det = np.repeat(np.arange(n_det), per_det)
            offset = np.arange(int(per_det.sum())) - np.repeat(np.cumsum(per_det) - per_det, per_det)
            pair_trk = by_ego[start[det_ego][pair_det] + offset]
            distance = np.hypot(det_x[pair_det] - a['x'][pair_trk], det_y[pair_det] - a['y'][pair_trk])
            gate = np.where(a['hits'][pair_trk] < 2, s['new_gate_m'], s['gate_m'])
            near = distance <= gate
            matched_det, matched_trk = _match(pair_det[near], pair_trk[near], distance[near], n_det, n_trk)

        # matched tracks take the detection
        if len(matched_trk):
            m, d = matched_trk, matched_det
            since = np.maximum(time - a['seen'][m], eps)
            rx, ry = det_x[d] - a['x'][m], det_y[d] - a['y'][m]
            beta = np.where(a['hits'][m] < 2, s['beta_new'], s['beta'])
            a['x'][m] += s['alpha'] * rx
            a['y'][m] += s['alpha'] * ry
            a['vx'][m] += beta * rx / since
            a['vy'][m] += beta * ry / since
            a['seen'][m] = time
            a['hits'][m] += 1
            a['tag'][m] = det_tag[d]

        # a detection with no track starts one, at the sensing car's own speed
        fresh = np.ones(n_det, bool)
        fresh[matched_det] = False
        n_new = int(fresh.sum())
        if n_new:
            new = dict(ego=ids[det_ego[fresh]], id=np.arange(self.next_id, self.next_id + n_new, dtype=np.int64),
                       x=det_x[fresh], y=det_y[fresh], vx=vx[det_ego[fresh]], vy=vy[det_ego[fresh]],
                       seen=np.full(n_new, time), born=np.full(n_new, time), hits=np.ones(n_new, np.int64),
                       tag=det_tag[fresh])
            a = {k: np.concatenate([a[k], new[k].astype(_FIELDS[k])]) for k in a}
            ego_index = np.concatenate([ego_index, det_ego[fresh]])
            self.next_id += n_new

        # a track that has gone `memory_s` without a detection is dropped
        keep = time - a['seen'] <= s['memory_s'] + eps
        a = {k: v[keep] for k, v in a.items()}
        self.tracks, self.time = a, time
        return dict(ego=a['ego'].copy(), ego_index=ego_index[keep], id=a['id'].copy(), x=a['x'].copy(),
                    y=a['y'].copy(), vx=a['vx'].copy(), vy=a['vy'].copy(), coasted_s=time - a['seen'],
                    age_s=time - a['born'], hits=a['hits'].copy(), confirmed=a['hits'] >= s['confirm_hits'],
                    tag=a['tag'].copy())


# --- v02 -------------------------------------------------------------------------------------------------------------
SETTINGS_V2 = dict(
    gate_m=4.,          # as v01
    new_gate_m=7.,      # as v01
    memory_s=1.,        # as v01
    confirm_hits=2,     # as v01
    sigma_m=.1,         # measurement noise of a detected point, metres, at range 0 ...
    sigma_bearing=.0025,  # ... plus this many radians times the range (the RTX lidar's point moves across the line
                        #   of sight by about 0.0023 rad from scan to scan: documentation/sensor-model-v02.md)
    jerk=1.,            # process noise: white jerk, (m/s^3)^2 per second
    accel_tau_s=10.,    # a track's acceleration fades with this time constant (a braking car stops braking)
    coast_accel_tau_s=1.,  # ... and with this one while the track is on memory (no detection last step)
    init_speed_sigma=8.,  # uncertainty of a new track's first speed guess (the sensing car's own speed), m/s
    init_accel_sigma=1.,  # ... and of its acceleration (0), m/s^2
    max_accel=9.,       # an estimated acceleration is held within this, m/s^2
    heading_speed=2.,   # above this speed a track's direction of travel is taken as known (it cannot reverse)
    range_rate_sigma=.15,  # radar range rate noise, m/s (used only when range rates are passed)
)
# v02 is a Kalman filter, not an alpha-beta filter. Per track and per axis the state is position, speed and
# acceleration; both axes share one covariance (the same model, the same noise), which keeps it to six numbers a
# track. The settings above were chosen on the first calibration recording and checked on the second
# (documentation/sensor-model-v02.md).

_FIELDS_V2 = dict(ego=np.int64, id=np.int64, x=float, y=float, vx=float, vy=float, ax=float, ay=float, p00=float,
                  p01=float, p02=float, p11=float, p12=float, p22=float, hx=float, hy=float, seen=float, born=float,
                  hits=np.int64,
                  tag=np.int64)


def _index_of(ids, wanted):
    """For each of `wanted`, its index in `ids` (unique integers), or -1. A lookup table when the ids are small
    numbers, as car counters are; a sorted search otherwise."""
    if not len(ids):
        return np.full(len(wanted), -1, np.int64)
    low, high = int(min(ids.min(), wanted.min(initial=0))), int(max(ids.max(), wanted.max(initial=0)))
    if low >= 0 and high < 8 * len(ids) + 1_000_000:
        table = np.full(high + 1, -1, np.int64)
        table[ids] = np.arange(len(ids))
        return table[wanted]
    order = np.argsort(ids, kind='stable')
    slot = np.clip(np.searchsorted(ids[order], wanted), 0, len(ids) - 1)
    return np.where(ids[order][slot] == wanted, order[slot], -1)


def _no_reverse(a):
    """Cut the part of each track's speed that points against its known direction of travel; for a track brought to
    rest that way, cut the part of its acceleration that points backwards too (braking is not cut while it moves)."""
    along = a['vx'] * a['hx'] + a['vy'] * a['hy']
    back = np.minimum(along, 0.)
    a['vx'] = a['vx'] - back * a['hx']
    a['vy'] = a['vy'] - back * a['hy']
    stopped = along <= 0.
    pull = np.where(stopped, np.minimum(a['ax'] * a['hx'] + a['ay'] * a['hy'], 0.), 0.)
    a['ax'] = a['ax'] - pull * a['hx']
    a['ay'] = a['ay'] - pull * a['hy']


def _candidates(det_key, det_x, det_y, trk_key, trk_x, trk_y, cell):
    """Detection-track pairs of the same sensing car (`det_key`, `trk_key`: its index) that may lie within `cell`
    of each other: the track is in the detection's strip of three `cell`-wide columns along x, and within `cell` in
    y. Two sorted searches per call, whatever the cell."""
    if not len(det_x) or not len(trk_x):
        return np.zeros(0, int), np.zeros(0, int)
    x0 = min(det_x.min(), trk_x.min())
    cols = int((max(det_x.max(), trk_x.max()) - x0) // cell) + 3
    tk = trk_key.astype(np.int64) * cols + ((trk_x - x0) // cell).astype(np.int64) + 1
    order = np.argsort(tk, kind='stable')
    sorted_key = tk[order]
    dk = det_key.astype(np.int64) * cols + ((det_x - x0) // cell).astype(np.int64) + 1
    det_order = np.argsort(dk)                             # sorted queries search faster
    dk = dk[det_order]
    start = np.searchsorted(sorted_key, dk - 1, 'left')    # the three columns are contiguous keys
    count = np.searchsorted(sorted_key, dk + 1, 'right') - start
    total = int(count.sum())
    if not total:
        return np.zeros(0, int), np.zeros(0, int)
    det = np.repeat(det_order, count)
    trk = order[np.repeat(start, count) + np.arange(total) - np.repeat(np.cumsum(count) - count, count)]
    near = np.abs(det_y[det] - trk_y[trk]) <= cell
    return det[near], trk[near]


class FleetTrackerV2:
    """Tracks for every sensing car, v02 (December 4, 2026). The same steps as `FleetTracker` (predict, associate by
    position, update, start, remember) with a Kalman filter in place of the alpha-beta filter:

    - **A track has an acceleration.** Per axis the state is position, speed and acceleration, and the acceleration
      fades with `accel_tau_s`. A braking car is followed without the speed lag of v01's fixed share of the miss.
    - **It knows how sure it is.** The output adds each track's acceleration (`ax`, `ay`), the standard deviation
      of its position (`pos_sigma_m`) and of each speed component (`speed_sigma_ms`). A track on memory grows less
      sure each step; a driver can trust it less.
    - **Range-aware noise.** With `ego_x`, `ego_y` passed, a far detection counts less: its noise is `sigma_m` plus
      `sigma_bearing` times its range.
    - **Optional radar range rate.** `det_range_rate`, one per detection (NaN where none): the rate at which the
      range to the detected car changes, as a radar's Doppler channel measures it. It updates the track's speed
      along the line of sight (see `traffic/sensor_radar.py` for the radar's assumptions).
    - **A track cannot reverse.** Once a track has moved faster than `heading_speed`, its direction of travel is
      kept; a speed or acceleration against it (a braking car's track overshooting zero, or noise on a stopped car)
      is cut to zero. Cars on these roads do not drive backwards.
    - **Faster association:** detections and tracks are put in cells as large as the widest gate, so each detection
      is compared only with tracks of the same sensing car in the cells around it.

    Positions are taken as the same measured point as v01 (the nearest return along the car's bearing).
    """

    def __init__(self, settings=None):
        self.s = dict(SETTINGS_V2, **(settings or {}))
        self.time = None
        self.next_id = 1
        self.tracks = {k: np.zeros(0, dtype) for k, dtype in _FIELDS_V2.items()}

    def update(self, time, ids, vx, vy, det_ego, det_x, det_y, det_tag=None, ego_x=None, ego_y=None,
               det_range_rate=None):
        """As FleetTracker.update. Extra inputs: ego_x, ego_y (the sensing cars' positions, for range-aware noise
        and the radar's line of sight) and det_range_rate. Extra outputs: ax, ay, pos_sigma_m, speed_sigma_ms."""
        s, a = self.s, self.tracks
        time = float(time)
        if self.time is not None and time <= self.time:
            raise ValueError('time must increase')
        dt = 0. if self.time is None else time - self.time
        ids = np.asarray(ids, np.int64)
        if len(np.unique(ids)) != len(ids):
            raise ValueError('ids must be unique')
        vx, vy = np.asarray(vx, float), np.asarray(vy, float)
        det_ego = np.asarray(det_ego, np.int64)
        det_x, det_y = np.asarray(det_x, float), np.asarray(det_y, float)
        det_tag = np.full(len(det_ego), -1, np.int64) if det_tag is None else np.asarray(det_tag, np.int64)
        eps = 1e-9
        if ego_x is not None:
            ex, ey = np.asarray(ego_x, float), np.asarray(ego_y, float)
            det_range = np.hypot(det_x - ex[det_ego], det_y - ey[det_ego])
        else:
            det_range = np.zeros(len(det_ego))
        noise = (s['sigma_m'] + s['sigma_bearing'] * det_range) ** 2

        # tracks of cars that left, and tracks too old to take a detection, go
        ego_index = _index_of(ids, a['ego'])
        keep = (ego_index >= 0) & (time - a['seen'] <= s['memory_s'] + dt + eps)
        a = {k: v[keep] for k, v in a.items()}
        ego_index = ego_index[keep]

        # predict: position, speed and a fading acceleration; the covariance grows by the jerk noise
        if dt > 0 and len(a['x']):
            on_memory = time - dt - a['seen'] > eps          # missed at the last step
            fade = np.where(on_memory, np.exp(-dt / s['coast_accel_tau_s']), np.exp(-dt / s['accel_tau_s']))
            h = dt * dt / 2.
            for p, v, acc in (('x', 'vx', 'ax'), ('y', 'vy', 'ay')):
                a[p] = a[p] + a[v] * dt + a[acc] * h
                a[v] = a[v] + a[acc] * dt
                a[acc] = a[acc] * fade
            _no_reverse(a)
            p00, p01, p02, p11, p12, p22 = (a[k] for k in ('p00', 'p01', 'p02', 'p11', 'p12', 'p22'))
            # F = [[1, dt, h], [0, 1, dt], [0, 0, fade]]; P <- F P F' + Q
            f00 = p00 + 2 * dt * p01 + 2 * h * p02 + dt * dt * p11 + 2 * dt * h * p12 + h * h * p22
            f01 = p01 + dt * p02 + dt * p11 + (dt * dt + h) * p12 + h * dt * p22
            f02 = fade * (p02 + dt * p12 + h * p22)
            f11 = p11 + 2 * dt * p12 + dt * dt * p22
            f12 = fade * (p12 + dt * p22)
            f22 = fade * fade * p22
            q = s['jerk']
            a['p00'] = f00 + q * dt ** 5 / 20.
            a['p01'] = f01 + q * dt ** 4 / 8.
            a['p02'] = f02 + q * dt ** 3 / 6.
            a['p11'] = f11 + q * dt ** 3 / 3.
            a['p12'] = f12 + q * dt ** 2 / 2.
            a['p22'] = f22 + q * dt

        # candidate pairs: each detection against the nearby tracks of its own sensing car
        n_det, n_trk = len(det_ego), len(a['ego'])
        matched_det, matched_trk = np.zeros(0, int), np.zeros(0, int)
        if n_det and n_trk:
            cell = max(s['gate_m'], s['new_gate_m'])
            pair_det, pair_trk = _candidates(det_ego, det_x, det_y, ego_index, a['x'], a['y'], cell)
            distance = np.hypot(det_x[pair_det] - a['x'][pair_trk], det_y[pair_det] - a['y'][pair_trk])
            gate = np.where(a['hits'][pair_trk] < 2, s['new_gate_m'], s['gate_m'])
            near = distance <= gate
            matched_det, matched_trk = _match(pair_det[near], pair_trk[near], distance[near], n_det, n_trk)

        # matched tracks take the detection: the same Kalman gain on both axes
        if len(matched_trk):
            m, d = matched_trk, matched_det
            p00, p01, p02 = a['p00'][m], a['p01'][m], a['p02'][m]
            total = p00 + noise[d]
            k0, k1, k2 = p00 / total, p01 / total, p02 / total
            for p, v, acc, z in (('x', 'vx', 'ax', det_x), ('y', 'vy', 'ay', det_y)):
                miss = z[d] - a[p][m]
                a[p][m] += k0 * miss
                a[v][m] += k1 * miss
                a[acc][m] = np.clip(a[acc][m] + k2 * miss, -s['max_accel'], s['max_accel'])
            a['p11'][m] -= p01 * p01 / total
            a['p12'][m] -= p01 * p02 / total
            a['p22'][m] -= p02 * p02 / total
            a['p01'][m] -= p00 * p01 / total
            a['p02'][m] -= p00 * p02 / total
            a['p00'][m] -= p00 * p00 / total
            if det_range_rate is not None and ego_x is not None:
                self._range_rate(a, m, d, np.asarray(det_range_rate, float), det_x, det_y, ex, ey, vx, vy, det_ego)
            a['seen'][m] = time
            a['hits'][m] += 1
            a['tag'][m] = det_tag[d]
            _no_reverse(a)
            moving = np.hypot(a['vx'], a['vy'])
            fast = moving > s['heading_speed']             # the direction of travel, once it is clear
            a['hx'][fast], a['hy'][fast] = a['vx'][fast] / moving[fast], a['vy'][fast] / moving[fast]

        # a detection with no track starts one, at the sensing car's own speed
        fresh = np.ones(n_det, bool)
        fresh[matched_det] = False
        n_new = int(fresh.sum())
        if n_new:
            e = det_ego[fresh]
            zero = np.zeros(n_new)
            new = dict(ego=ids[e], id=np.arange(self.next_id, self.next_id + n_new, dtype=np.int64),
                       x=det_x[fresh], y=det_y[fresh], vx=vx[e], vy=vy[e], ax=zero, ay=zero,
                       p00=noise[fresh], p01=zero, p02=zero, p11=np.full(n_new, s['init_speed_sigma'] ** 2),
                       p12=zero, p22=np.full(n_new, s['init_accel_sigma'] ** 2), hx=zero, hy=zero,
                       seen=np.full(n_new, time), born=np.full(n_new, time), hits=np.ones(n_new, np.int64),
                       tag=det_tag[fresh])
            a = {k: np.concatenate([a[k], new[k].astype(_FIELDS_V2[k])]) for k in a}
            ego_index = np.concatenate([ego_index, e])
            self.next_id += n_new

        keep = time - a['seen'] <= s['memory_s'] + eps
        a = {k: v[keep] for k, v in a.items()}
        self.tracks, self.time = a, time
        return dict(ego=a['ego'].copy(), ego_index=ego_index[keep], id=a['id'].copy(), x=a['x'].copy(),
                    y=a['y'].copy(), vx=a['vx'].copy(), vy=a['vy'].copy(), ax=a['ax'].copy(), ay=a['ay'].copy(),
                    pos_sigma_m=np.sqrt(np.maximum(a['p00'], 0.)), speed_sigma_ms=np.sqrt(np.maximum(a['p11'], 0.)),
                    coasted_s=time - a['seen'], age_s=time - a['born'], hits=a['hits'].copy(),
                    confirmed=a['hits'] >= s['confirm_hits'], tag=a['tag'].copy())

    def _range_rate(self, a, m, d, rate, det_x, det_y, ex, ey, vx, vy, det_ego):
        """The radar's range rate updates the speed along the line of sight. The two axes share one covariance, so
        this update uses the speed variance p11 and its covariances with position and acceleration as they are
        and changes only the state, not the covariance: an approximation that keeps the six-number covariance."""
        r = rate[d]
        ok = np.isfinite(r)
        if not ok.any():
            return
        m, d, r = m[ok], d[ok], r[ok]
        e = det_ego[d]
        ux, uy = det_x[d] - ex[e], det_y[d] - ey[e]
        norm = np.maximum(np.hypot(ux, uy), 1e-6)
        ux, uy = ux / norm, uy / norm
        predicted = (a['vx'][m] - vx[e]) * ux + (a['vy'][m] - vy[e]) * uy
        total = a['p11'][m] + self.s['range_rate_sigma'] ** 2
        miss = r - predicted
        for k, cov in (('x', 'p01'), ('vx', 'p11'), ('ax', 'p12')):
            gain = a[cov][m] / total
            a[k][m] += gain * miss * ux
            a[k.replace('x', 'y')][m] += gain * miss * uy
