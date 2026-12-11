"""A merge's speed limit reached by braking distance, not at once (LA sandbox only).

Found in the release readiness check (December 11, 2026; documentation/readiness-v1.md): on the whole LA model the
policy cars cruised at 20.1 m/s (45 mph) on 60 mph main lanes, 6 to 8 mph slower than SUMO's cars in every arm. The
cause is the environment's speed target (traffic/highway_flow_rl_v03_rewards.safe_speed_target): when a yield entry
on the car's route is active it bounds the target by the entry's target-lane limit,

    add_bound('merge_target_limit', entry['target_speed_limit'])

at any distance. On the corridors it was written for the entry was always a few hundred metres ahead. On the LA
loop a car's next entry with a 45 mph target lane was measured 270 m to 10.8 km ahead (median 4.4 km; seed 1, 300
cars, 50%), so the car drove the whole way at 45 mph.

The rule here: that one bound becomes the profile the same function already uses for an upcoming lower limit,

    sqrt(limit^2 + 4 max(0, distance - 2.5))      (2 m/s^2 of braking to reach the limit at the entry)

so the car still arrives at the entry at the target lane's limit, and is not held under it kilometres before. Every
other bound is unchanged, and so is a target the function abstained on.

The same cap sits in the v14 gap plan (traffic/highway_flow_rl_v14_rewards.gap_plan: its candidate speeds go up to
the entry's target-lane limit), which `merge_speed_target` takes the minimum with. Measured after the first change
alone: the bound above no longer bound, but the cars' targets stayed at 20.1 m/s through the plan. So the plan, which
prepares a gap for the merge, is used only within `PLAN_RANGE_M` of the entry (11 s at 60 mph); farther out the
target is the relaxed one above, worked out without the merge's front and rear cars (as `merge_speed_target` does
for its own longitudinal target; with them, two policy cars braked for traffic 360 m ahead and stopped for good). On the corridors the plan was written for, entries are within that range.

Nothing changes in the environments used for training: `install` patches the speed target of the process it runs in
(one sandbox cell).
"""
from __future__ import annotations

import math

BRAKING_TERM = 4.        # the profile's 2 x 2 m/s^2, as safe_speed_target's 'upcoming_limit'
MIN_GAP_M = 2.5
PLAN_RANGE_M = 300.   # the gap plan prepares a merge only this close to the entry


def profile(limit, distance):
    return math.sqrt(limit * limit + BRAKING_TERM * max(0., distance - MIN_GAP_M))


def relax(audit, context):
    """The target with its 'merge_target_limit' bound replaced by `profile` of the entry's distance."""
    if not audit.get('eligible') or audit.get('target_m_s') is None:
        return audit
    bounds = audit.get('bounds') or []
    if not any(b['reason'] == 'merge_target_limit' for b in bounds):
        return audit
    distance = (context.get('entry') or {}).get('distance_to_start_m')
    if distance is None or not math.isfinite(distance):
        return audit
    new = [dict(b, ceiling_m_s=profile(b['ceiling_m_s'], distance)) if b['reason'] == 'merge_target_limit' else b
           for b in bounds]
    upper = min(b['ceiling_m_s'] for b in new)
    if audit.get('lower_bound_m_s', 0.) > upper + 1e-6:
        return audit
    return dict(audit, bounds=new, target_m_s=upper)


def install(box=None):
    """Patch safe_speed_target where the v14 speed target reads it (traffic/highway_flow_rl_v14_rewards)."""
    from traffic import highway_flow_rl_v14_rewards as R14
    if getattr(R14.safe_speed_target, 'merge_limit_ahead', False):
        return
    original = R14.safe_speed_target

    def safe_speed_target(state, context, preview):
        return relax(original(state, context, preview), context)

    safe_speed_target.merge_limit_ahead = True
    R14.safe_speed_target = safe_speed_target
    original_merge = R14.merge_speed_target

    def merge_speed_target(state, context, preview):
        line = (context.get('entry') or {}).get('distance_to_start_m')
        if line is not None and math.isfinite(line) and line > PLAN_RANGE_M:
            # as merge_speed_target does for its longitudinal target: the merge's own front and rear cars matter
            # only when the car prepares the merge (with them, two cars braked for traffic 360 m ahead and stopped)
            far = dict(context, entry=dict(context['entry'], front=None, rear=None))
            return R14.safe_speed_target(state, far, preview), \
                dict(known=False, required=False, potential=1., reason='entry_beyond_plan_range'), None
        return original_merge(state, context, preview)

    R14.merge_speed_target = merge_speed_target
