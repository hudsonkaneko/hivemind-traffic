"""A softer following bound behind a faster car that has just moved in close ahead (LA sandbox only).

Measured on the integration branch (seed 1, 300 cars, 3 minutes, 50% and 80% policy cars): about 85% of the policy
cars' hard-braking steps (acceleration at or below -4.5 m/s^2) had no car within 60 m ahead in their lane by SUMO's
own leader. In each traced case one of SUMO's cars in the next lane, 2 to 6 m/s faster, had begun a lane change
into the policy car's lane 3 to 30 m ahead. The environment counts a car as in the lane from the first 2 cm of its
sideways movement (environments/highway_environment_v05.ContinuousMotionLaneGraph), and its following bound
(environments/highway_stage1_env.acceleration_constraints)

    speed <= leader + 0.5 (gap - 2.5 - 1.5 speed),   as an acceleration over one 0.1 s step, floor -4.5

then asks for the 1.5 s gap back at once: 4 to 8 m/s shed at -4.5 m/s^2 behind a car that is pulling away.

The rule here: when the leader is at least as fast as the car (the gap is not closing) and the gap already covers
the car's stopping distance against a leader that brakes as hard as `leader_braking` (the test the environment's
own lane-change mask uses, with the reward's 0.3 s reaction),

    gap >= 2.5 + 0.3 speed + speed^2 / (2 x 4.5) - leader^2 / (2 x leader_braking),

the following bound is not allowed below `soft` (-2 m/s^2): the 1.5 s gap comes back by the leader pulling away and
a moderate easing. In every other case (leader slower, or the gap shorter than that) the bound is the environment's
own, unchanged. Nothing is changed in the environments used for training; `install` patches one sandbox's bounds.
"""
from __future__ import annotations

import numpy as np

SOFT_M_S2 = -2.           # the comfort level the route layer's own easing never passes
LEADER_BRAKING_M_S2 = 9.  # the lane-change mask's and the reward's worst-case leader (SUMO's emergency braking)
OWN_BRAKING_M_S2 = 4.5
REACTION_S = .3
MIN_GAP_M = 2.5


def covered(speed, leader, gap, leader_braking=LEADER_BRAKING_M_S2):
    """True when the gap is not closing and already covers the car's stopping distance behind a braking leader."""
    if leader < speed:
        return False
    need = MIN_GAP_M + REACTION_S * speed + speed * speed / (2. * OWN_BRAKING_M_S2) \
        - leader * leader / (2. * leader_braking)
    return gap >= need


def soften(bounds, state, front, *, soft=SOFT_M_S2, leader_braking=LEADER_BRAKING_M_S2):
    """(bounds, ceiling, changed) with the following bound raised to `soft` where `covered` allows it."""
    changed = False
    following = bounds.get('following')
    if front and following is not None and following < soft:
        speed = float(state['speed'])
        leader = max(0., speed + float(front['relative_speed_m_s']))
        if covered(speed, leader, float(front['bumper_gap_m']), leader_braking):
            bounds = dict(bounds, following=soft)
            changed = True
    ceiling = float(np.clip(min(2., *(v for v in bounds.values() if v is not None)), -4.5, 2.))
    return bounds, ceiling, changed


def install(box, *, soft=SOFT_M_S2, leader_braking=LEADER_BRAKING_M_S2):
    """Patch this sandbox's environment: its following bound through `soften`, wherever the environment works
    its bounds out (inside its own `_drive_limited`, as environments/hivemind_env.py does for the gap table).
    Counts in box.opening_gap."""
    from contextlib import contextmanager
    from environments import hivemind_env as H
    env = box.env
    original = env._drive_limited
    modules = (H._v05_module, H._flow_module)
    count = box.opening_gap = dict(calls=0, softened=0, soft=soft, leader_braking=leader_braking)
    active = [False]

    def wrap(current):
        def constraints(state, front, merge_distance):
            found, ceiling = current(state, front, merge_distance)
            count['calls'] += 1
            if found.get('following') is None or found['following'] >= soft:
                return found, ceiling
            found, ceiling, changed = soften(found, state, front, soft=soft, leader_braking=leader_braking)
            count['softened'] += int(changed)
            return found, ceiling
        return constraints

    @contextmanager
    def limited():
        with original():
            if active[0]:
                yield
                return
            before = tuple(m.acceleration_constraints for m in modules)
            active[0] = True
            for m, f in zip(modules, before):
                m.acceleration_constraints = wrap(f)
            try:
                yield
            finally:
                for m, f in zip(modules, before):
                    m.acceleration_constraints = f
                active[0] = False

    env._drive_limited = limited
    return count


def install_with_route(box):
    """One driver hook for the goal-leg and share-sweep runners: the route layer (with the cooperation wrapper
    where that module is present) and then this bound."""
    try:
        from traffic import intent_coop as layer
    except ImportError:
        from traffic import route_guard as layer
    layer.install(box)
    return install(box)
