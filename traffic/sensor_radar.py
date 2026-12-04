"""A cheap radar range-rate channel to go with the cheap lidar model (traffic/sensor_model.py).

December 4, 2026. A lidar measures where a car is; its speed has to be worked out from how the points move, which
lags when the car brakes (documentation/sensor-tracker-v01.md: speed error up to about 2.8 m/s at the 95th
percentile). Production automated cars also carry radars, whose Doppler channel measures the rate at which the range
to a car changes directly. This module gives each detected car that rate.

Assumptions, none of them calibrated against a radar (there is no radar in the project's Isaac scenes):

- **Coverage:** all round, as a front radar plus four corner radars give, out to `range_m` (160 m). Not modelled:
  gaps between the radars' fields of view, and the radar's own detection misses.
- **Association:** the rate is attached to the lidar's detection of the same car. Matching radar and lidar
  detections is assumed perfect.
- **What is measured:** the true rate of change of the distance between the two cars' middles, (v_car - v_self) . u
  with u the unit vector from the sensing car to the car, plus Gaussian noise of `sigma_ms` (0.1 m/s), drawn fresh
  each step. No bias, no multipath, no ambiguity in the rate.
- **Only the rate is used.** A radar also measures range and bearing; they are not used here, the lidar's are.

The rate carries only the speed along the line of sight. For the car ahead in the same lane that is its speed along
the lane; for a car beside, it says little about its speed along the lane.
"""
from __future__ import annotations

import numpy as np

from traffic.sensor_model import _uniform

SETTINGS = dict(
    range_m=160.,     # a long-range automotive radar's reach (assumed, not calibrated)
    sigma_ms=.1,      # range-rate noise, m/s (assumed, not calibrated)
)


def range_rate(ego_x, ego_y, ego_vx, ego_vy, x, y, vx, vy, seed=0, step=0, ego=0, target=0, settings=None):
    """The radar's range rate for each (sensing car, car) row: arrays of the same length (or broadcastable).
    `seed`, `step`, `ego`, `target` fix the noise draw as sensor_model's draws are fixed. NaN beyond the reach."""
    s = dict(SETTINGS, **(settings or {}))
    dx, dy = np.asarray(x, float) - ego_x, np.asarray(y, float) - ego_y
    distance = np.hypot(dx, dy)
    ux, uy = dx / np.maximum(distance, 1e-6), dy / np.maximum(distance, 1e-6)
    rate = (np.asarray(vx, float) - ego_vx) * ux + (np.asarray(vy, float) - ego_vy) * uy
    with np.errstate(over='ignore'):
        u1 = np.maximum(_uniform(seed + 11, step, ego, target), 1e-12)
        u2 = _uniform(seed + 12, step, ego, target)
    rate = rate + s['sigma_ms'] * np.sqrt(-2. * np.log(u1)) * np.cos(2 * np.pi * u2)
    return np.where(distance <= s['range_m'], rate, np.nan)
