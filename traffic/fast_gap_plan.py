"""Vectorization step 3: v14's gap plan with every candidate's crossing check in one numpy batch (bit-identical).

documentation/vectorization-plan-v01.md. At a give-way entry, `gap_plan` (traffic/highway_flow_rl_v14_rewards.py)
tries up to 3 slots x the preparation horizons x 17 target speeds, and for each one `crossing_deficit` walks 32 time
points in Python (traffic/fast_crossing.py already inlines that loop). After vectorization steps 1-2 this was 12% of
a step at 1,000 cars on its own.

Here the candidates are listed as before, and then the crossing check of all of them runs as one numpy array
(candidates x time points). numpy's +, -, *, / and comparisons on float64 are the same IEEE operations as Python's
on floats, done in the same order (each expression below is written exactly as fast_crossing's, left to right), so
every element is the same number. `np.where` picks the branch the `if` picked (both sides are computed; the unused
side is thrown away). The worst value is a maximum, which does not depend on order. The crossing start time comes
from v14's own `crossing_time` per candidate. The rest of `gap_plan` is v14's code, with the same operations in the
same order.

`install()` replaces v14.gap_plan for this process only. traffic/la_sandbox._install calls it (FAST_GAP_PLAN) before
it wraps gap_plan with its per-step cache, so the sandbox, its helper processes and every caller get it. No
environment file is edited. tests/test_fast_gap_plan.py compares it with v14's original, bit for bit.
"""
from __future__ import annotations

import numpy as np

from traffic import highway_flow_rl_v14_rewards as v14

_ORIGINAL = {}
STEPS = {}


def crossing_batch(speed, line, rows, settings):
    """[(worst, start)] for each (target, horizon, ahead, behind) in `rows`: v14.crossing_deficit's answers."""
    out = [(0., None)] * len(rows)
    if not rows:
        return out
    crossing_time = v14.crossing_time
    starts, keep = [], []
    for i, (target, horizon, _, _) in enumerate(rows):
        start = crossing_time(speed, target, horizon, line)
        if start is not None:
            starts.append(start)
            keep.append(i)
    if not keep:
        return out
    length = v14.V04_SETTINGS['vehicle_length_m']
    step = settings['crossing_step_s']
    steps = int(round(settings['crossing_window_s'] / step))
    k = STEPS.get((steps, step))
    if k is None:
        k = STEPS[(steps, step)] = np.arange(steps + 1, dtype=np.float64)[None, :] * step   # k * step, as floats
    n = len(keep)
    target = np.empty((n, 1))
    horizon = np.empty((n, 1))
    has_front, has_rear = np.zeros(n, bool), np.zeros(n, bool)
    fx, fs, rx, rs = np.zeros((n, 1)), np.zeros((n, 1)), np.zeros((n, 1)), np.zeros((n, 1))
    for j, i in enumerate(keep):
        t_, h_, ahead, behind = rows[i]
        target[j, 0], horizon[j, 0] = t_, h_
        if ahead is not None:
            has_front[j] = True
            fx[j, 0], fs[j, 0] = ahead['x'], ahead['speed']
        if behind is not None:
            has_rear[j] = True
            rx[j, 0], rs[j, 0] = behind['x'], behind['speed']
    t = np.asarray(starts)[:, None] + k
    accel = (target - speed) / horizon
    half_accel = .5 * accel
    held = speed * horizon + half_accel * horizon * horizon
    inside = t <= horizon
    travel = np.where(inside, speed * t + half_accel * t * t, held + target * (t - horizon))
    ego = np.where(inside, speed + accel * t, target)
    worst = np.zeros(n)
    with np.errstate(all='ignore'):
        if has_front.any():
            f_leader = fs * fs / 18.
            gap = (fx + fs * t - travel) - length
            a = 2.5 + 1.5 * ego
            b = 2.5 + .3 * ego + ego * ego / 9. - f_leader
            need = np.where(a >= b, a, b)
            x = need - gap
            x = np.where(x > 0., x, 0.) / np.where(need > 10., need, 10.)
            worst = np.where(has_front, np.maximum(worst, x.max(axis=1)), worst)
        if has_rear.any():
            r_a = 2.5 + 1.5 * rs
            r_b = 2.5 + .3 * rs + rs * rs / 9.
            gap = -(rx + rs * t - travel) - length
            b = r_b - ego * ego / 18.
            need = np.where(r_a >= b, r_a, b)
            x = need - gap
            x = np.where(x > 0., x, 0.) / np.where(need > 10., need, 10.)
            worst = np.where(has_rear, np.maximum(worst, x.max(axis=1)), worst)
    for j, i in enumerate(keep):
        out[i] = (float(worst[j]), starts[j])
    return out


def gap_plan(state, context, *, previous_plan=None, switch_margin=.10, settings=v14.SETTINGS):
    """v14.gap_plan, the crossing checks batched (crossing_batch). Every other line is v14's."""
    CAP, V04_SETTINGS, finite, required_gap = v14.CAP, v14.V04_SETTINGS, v14.finite, v14.required_gap
    if not v14.yield_entry(context):
        return v14.v04_gap_plan(state, context, previous_plan=previous_plan, switch_margin=switch_margin)
    entry, own = context['entry'], context['corridors']['own']
    if not entry.get('known') or not entry.get('target_lane'):
        return dict(known=False, required=True, potential=0., reason='unknown_merge_target')
    speed = state['speed']
    limit = min(CAP, state['allowed_speed'], entry['target_speed_limit'])
    distance = own['route']['distance_m']
    line = entry.get('distance_to_start_m')
    if not all(finite(v) and v >= 0 for v in (speed, limit, distance, line)) or limit <= 0:
        return dict(known=False, required=True, potential=0., reason='invalid_map_or_speed')
    length = V04_SETTINGS['vehicle_length_m']

    def vehicle(neighbor, direction):
        if neighbor is None:
            return None
        gap, relative = neighbor['bumper_gap_m'], neighbor['relative_speed_m_s']
        if not finite(gap) or not finite(relative) or gap < 0 or speed + relative < -1e-6:
            raise ValueError('Invalid merge neighbor')
        return dict(id=neighbor.get('id'), x=gap + length if direction == 'front' else -gap - length,
                    speed=max(0., speed + relative))
    try:
        front, rear = vehicle(entry.get('front'), 'front'), vehicle(entry.get('rear'), 'rear')
    except (ValueError, KeyError, TypeError):
        return dict(known=False, required=True, potential=0., reason='invalid_merge_neighbor')
    slots = [('between', front, rear, False)]
    if rear:
        slots.append(('behind_rear', rear, None, True))
    if front:
        slots.append(('ahead_front', None, front, True))
    partial = []
    for name, ahead, behind, outer_unknown in slots:
        for horizon in V04_SETTINGS['preparation_horizons_s']:
            for i in range(17):
                target = limit * i / 16.
                accel = (target - speed) / horizon
                if not -2. - 1e-8 <= accel <= 1.5 + 1e-8:
                    continue
                travel = .5 * (speed + target) * horizon
                deficit = 0.
                for other, direction in ((ahead, 'front'), (behind, 'rear')):
                    if other is None:
                        continue
                    signed = other['x'] + other['speed'] * horizon - travel
                    gap = signed - length if direction == 'front' else -signed - length
                    relative = other['speed'] - target
                    end_gap = gap + (relative if direction == 'front' else -relative) * 3.1
                    need = required_gap(target, other['speed']) if direction == 'front' else required_gap(other['speed'], target)
                    deficit += max(0., need - min(gap, end_gap)) / max(10., need)
                runway = travel + target * 3.1 + 2.5
                if not own['route']['reachable']:
                    deficit += max(0., runway - distance) / max(10., distance)
                partial.append((name, ahead, behind, outer_unknown, horizon, target, accel, deficit))
    crossings = crossing_batch(speed, line, [(p[5], p[4], p[1], p[2]) for p in partial], settings)
    candidates = []
    for (name, ahead, behind, outer_unknown, horizon, target, accel, deficit), (crossing, crossing_s) in zip(
            partial, crossings):
        deficit += crossing
        cost = deficit + .15 * (limit - target) / limit + .05 * abs(accel) / 2. + .05 * outer_unknown
        candidates.append((cost, horizon, name, target, ahead, behind, outer_unknown, deficit,
                           crossing, crossing_s))
    if not candidates:
        return dict(known=False, required=True, potential=0., reason='no_reachable_speed_candidate')
    selected = min(candidates, key=lambda c: (c[0], c[1], c[2], -c[3]))
    if previous_plan and previous_plan.get('known') and previous_plan.get('required'):
        previous_key = (previous_plan.get('slot'), previous_plan.get('front_id'), previous_plan.get('rear_id'))
        retained = [c for c in candidates if c[7] <= 1e-8 and
                    (c[2], c[4]['id'] if c[4] else None, c[5]['id'] if c[5] else None) == previous_key]
        if retained:
            alternative = min(retained, key=lambda c: (c[0], c[1], c[2], -c[3]))
            if alternative[0] <= selected[0] + switch_margin:
                selected = alternative
    cost, horizon, name, target, ahead, behind, unknown, deficit, crossing, crossing_s = selected
    error = abs(speed - target) / max(5., limit)
    for other, direction in ((ahead, 'front'), (behind, 'rear')):
        if other is None:
            continue
        gap = other['x'] - length if direction == 'front' else -other['x'] - length
        end_gap = gap + (other['speed'] - speed) * (3.1 if direction == 'front' else -3.1)
        need = required_gap(speed, other['speed']) if direction == 'front' else required_gap(other['speed'], speed)
        error += max(0., need - min(gap, end_gap)) / max(10., need)
    return dict(known=True, required=True, potential=1. / (1. + error), target_m_s=target,
        slot=name, front_id=ahead['id'] if ahead else None, rear_id=behind['id'] if behind else None,
        outer_neighbor_unknown=unknown, prediction_horizon_s=horizon, predicted_deficit=deficit,
        cost=cost, lateral_permission=False, crossing_deficit=crossing, crossing_time_s=crossing_s,
        distance_to_line_m=line,
        projection='current velocities, bounded preparation acceleration, gaps from crossing the yield line')


def install():
    if getattr(v14.gap_plan, 'batched', False) or getattr(v14.gap_plan, 'sandbox', False):
        return                       # already in, or la_sandbox's cache is already wrapped around the original
    _ORIGINAL['gap_plan'] = v14.gap_plan
    gap_plan.batched = True
    v14.gap_plan = gap_plan
