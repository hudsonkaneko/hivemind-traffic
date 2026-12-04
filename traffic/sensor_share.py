"""Our cars sharing what they track: each policy car adds the tracks of our other cars near it to its own.

December 4, 2026 (documentation/sensor-model-v02.md). Our cars already report their own state to each other by
message (traffic/sensor_driver.py). They could also send what their sensors track. A car behind a truck may then know
the car in front of the truck, because a car of ours further ahead sees it.

What it assumes:

- **Messages arrive at once and intact,** within `reach_m` of the sender (300 m). Delay, loss and bandwidth are not
  modelled here.
- **Every confirmed track is sent,** in world coordinates, with its speed and how long it has run on memory.
- **Positions are shared exactly.** Each car knows where it is; a received track is used where the sender put it.
- **Duplicates are merged by distance alone.** A received track within `same_m` of one of the receiver's own
  confirmed tracks is the same car and is dropped (a car trusts its own track first). Among received tracks of the
  same car, the one with the least time on memory is kept, then the one from the nearer sender. "Within `same_m`
  of a better one" is decided pairwise, not by a sequential sweep, so in a chain of three tracks each within
  `same_m` of the next the middle one can remove the last though it is itself removed.

Not decided here: whether a driver should brake for a car only another car sees. The output marks each received
track (`shared`) so the driver can choose.
"""
from __future__ import annotations

import numpy as np

from traffic.sensor_model import _pairs
from traffic.sensor_tracker import _candidates

SETTINGS = dict(
    reach_m=300.,     # a message reaches our cars within this distance of the sender (assumed)
    same_m=2.5,       # tracks closer than this are the same car (the scoring's "on a car" distance, plus margin)
)
FIELDS = ('id', 'x', 'y', 'vx', 'vy', 'coasted_s', 'hits')


def share_tracks(tracks, ego_x, ego_y, settings=None, fields=FIELDS):
    """tracks: a tracker's output (FleetTracker or FleetTrackerV2 `update`), over all sensing cars. ego_x, ego_y: the
    sensing cars' positions in the order of `ego_index` (the `ids` order of that update). Returns a dict of arrays
    over the fused list: `ego_index` (the car that now holds the track), `source_index` (the car whose sensor made
    it), `shared` (source differs from holder), and `fields` (plus whatever of ax, ay, pos_sigma_m, speed_sigma_ms
    the tracker gave). Only confirmed tracks are used."""
    s = dict(SETTINGS, **(settings or {}))
    ego_x, ego_y = np.asarray(ego_x, float), np.asarray(ego_y, float)
    keys = [k for k in tuple(fields) + ('ax', 'ay', 'pos_sigma_m', 'speed_sigma_ms') if k in tracks]
    ok = np.asarray(tracks['confirmed'], bool)
    own = {k: np.asarray(tracks[k])[ok] for k in keys}
    own_holder = np.asarray(tracks['ego_index'])[ok]
    n = len(ego_x)
    # who hears whom: every pair of our cars within reach (the sensor model's grid, all on one deck)
    receiver, sender = _pairs(ego_x, ego_y, np.zeros(n), np.arange(n), s['reach_m'], 1.)
    # every track of each sender, offered to each of its receivers
    by_sender = np.argsort(own_holder, kind='stable')
    count = np.bincount(own_holder, minlength=n)
    start = np.cumsum(count) - count
    per_pair = count[sender]
    total = int(per_pair.sum())
    pair = np.repeat(np.arange(len(receiver)), per_pair)
    offset = np.arange(total) - np.repeat(np.cumsum(per_pair) - per_pair, per_pair)
    row = by_sender[start[sender][pair] + offset]                     # index into `own`
    holder = receiver[pair]
    rx, ry = own['x'][row], own['y'][row]
    keep = np.ones(total, bool)
    # a received track on one of the receiver's own tracks is that track
    if total and len(own_holder):
        cand_r, cand_o = _candidates(holder, rx, ry, own_holder, own['x'], own['y'], s['same_m'])
        close = np.hypot(rx[cand_r] - own['x'][cand_o], ry[cand_r] - own['y'][cand_o]) <= s['same_m']
        keep[cand_r[close]] = False
    # among received tracks of the same car, keep the freshest (then the nearer sender, then the lower row)
    left = np.flatnonzero(keep)
    if len(left):
        sender_distance = np.hypot(ego_x[sender[pair[left]]] - ego_x[holder[left]],
                                   ego_y[sender[pair[left]]] - ego_y[holder[left]])
        rank = np.lexsort((np.arange(len(left)), sender_distance, own['coasted_s'][row[left]]))
        better = np.empty(len(left), np.int64)
        better[rank] = np.arange(len(left))                            # 0 is the best
        a, b = _candidates(holder[left], rx[left], ry[left], holder[left], rx[left], ry[left], s['same_m'])
        close = (a != b) & (np.hypot(rx[left][a] - rx[left][b], ry[left][a] - ry[left][b]) <= s['same_m']) \
            & (better[b] < better[a])
        keep[left[np.unique(a[close])]] = False
    got = np.flatnonzero(keep)
    out = {k: np.concatenate([own[k], own[k][row[got]]]) for k in keys}
    out['ego_index'] = np.concatenate([own_holder, holder[got]])
    out['source_index'] = np.concatenate([own_holder, sender[pair[got]]])
    out['shared'] = out['ego_index'] != out['source_index']
    return out
