"""A faster `crossing_deficit` (traffic/highway_flow_rl_v14_rewards.py) that returns bit-identical results.

Profiled in the LA sandbox's share sweep (documentation/share-sweep-v01.md): about a third of every step with policy
cars is `crossing_deficit`, called for every gap-plan candidate of every car near a yield entry, each time 32 times
`profile` and 64 times `required_gap` in Python. This version does the same arithmetic in the same order (so every
float is the same, operation by operation) with the calls inlined and the terms that do not change along the window
(the other car's speed terms, the acceleration) worked out once. Nothing else changes.

`install()` swaps it into the v14 module for this process only (experiments/share_sweep.py calls it unless
`--exact-crossing`); tests/test_fast_crossing.py checks it against the original on random and edge inputs, and the
share sweep's identical-driving check compares whole runs.
"""
from __future__ import annotations

from traffic import highway_flow_rl_v14_rewards as v14

_ORIGINAL = v14.crossing_deficit


def crossing_deficit(speed, target, horizon, distance, ahead, behind, settings=v14.SETTINGS):
    start = v14.crossing_time(speed, target, horizon, distance)
    if start is None:
        return 0., None
    length = v14.V04_SETTINGS['vehicle_length_m']
    step = settings['crossing_step_s']
    steps = int(round(settings['crossing_window_s'] / step))
    accel = (target - speed) / horizon
    half_accel = .5 * accel
    held = speed * horizon + half_accel * horizon * horizon       # profile's travel at the horizon (same order)
    worst = 0.
    if ahead is not None:
        fx, fs = ahead['x'], ahead['speed']
        f_leader = fs * fs / 18.                                    # required_gap(ego, fs): leader term
    if behind is not None:
        rx, rs = behind['x'], behind['speed']
        r_a = 2.5 + 1.5 * rs                                        # required_gap(rs, ego): follower terms
        r_b = 2.5 + .3 * rs + rs * rs / 9.
    for k in range(steps + 1):
        t = start + k * step
        if t <= horizon:
            travel, ego = speed * t + half_accel * t * t, speed + accel * t
        else:
            travel, ego = held + target * (t - horizon), target
        if ahead is not None:
            gap = (fx + fs * t - travel) - length
            a = 2.5 + 1.5 * ego
            b = 2.5 + .3 * ego + ego * ego / 9. - f_leader
            need = a if a >= b else b
            x = need - gap
            x = (x if x > 0. else 0.) / (need if need > 10. else 10.)
            if x > worst:
                worst = x
        if behind is not None:
            gap = -(rx + rs * t - travel) - length
            b = r_b - ego * ego / 18.
            need = r_a if r_a >= b else b
            x = need - gap
            x = (x if x > 0. else 0.) / (need if need > 10. else 10.)
            if x > worst:
                worst = x
    return worst, start


def install():
    v14.crossing_deficit = crossing_deficit
    return _ORIGINAL
