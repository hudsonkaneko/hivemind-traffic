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
    ego = sweep['ego']
    return np.asarray(x, float)[ego] + r * np.cos(sweep['bearing']), np.asarray(y, float)[ego] + r * np.sin(sweep['bearing'])


def _match(det, trk, distance, n_det, n_trk):
    """Nearest pairs first, each detection and each track used once. `det`, `trk`: candidate pairs."""
    order = np.argsort(distance, kind='stable')
    det, trk = det[order], trk[order]
    det_done, trk_done = np.zeros(n_det, bool), np.zeros(n_trk, bool)
    out_det, out_trk = [], []
    while len(det):
        first_det = np.zeros(len(det), bool)
        first_det[np.unique(det, return_index=True)[1]] = True
        first_trk = np.zeros(len(trk), bool)
        first_trk[np.unique(trk, return_index=True)[1]] = True
        take = first_det & first_trk                       # the nearest pair left for both its detection and its track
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
