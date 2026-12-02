"""Plan v17, decision v17-8 ("Yes, quick test", December 2, 2026): a stronger car, as a what-if for the ceiling search.

The user asked: "are we able to just have it speed up faster? then calculate projected merge paths and find one that
is between the cars so that i tcan maintain speed while merging safely?" The option taken: rerun Phase B's search on
its 13 rows with the car at 3 m/s^2, scored separately, nothing adopted (experiments/v17_strong.py).

What changes, for one car of ours (the search's subject), from its branch time on, and for no other car or decision:
- top: its request, its comfort conditioning and its acceleration ceiling go up to TOP_M_S2 (3.0 m/s^2) in place of
  the action's 2.0 m/s^2;
- drive: its drive limit is the force balance of STRONG_CAR, the prepared Americano with MAX_DRIVE_NM per driven wheel
  in place of 700 N m, on the same road grade with the same look-ahead, less the same 0.1 m/s^2 headroom
  (traffic/road_grade.py). On the flat that reaches 3.0 m/s^2 up to about 16 m/s and 2.97 m/s^2 at 25 m/s; on the
  steepest ramp grades (about 4.7%) about 2.55 m/s^2;
- the speed limit, following and lane-end bounds, the comfort rate limit (4 m/s^3) and every check and gate apply as
  before.
The driver that asks for more (experiments/v17_branch.py, ':strong' ids) also raises its own caps for that car: the
free-road term, IDM's maximum acceleration (v3's 1.8 m/s^2: in IDM that value also scales the braking term when the
car is closer than its desired gap) and its compose's 2.0 m/s^2 clip, all to TOP_M_S2.

It is a what-if in SUMO only. The physics car keeps 700 N m (traffic/road_grade.AMERICANO_V14), and no recorded run,
gate or verdict changes. The action stays in [-1, 1]: a request above 2.0 m/s^2 reaches the environment through
HighwayFlowRLV14Env.strong_requests (environments/highway_flow_rl_v14_env.py), used only while the car's action is at
its top, exactly 2.0 m/s^2.
"""
from __future__ import annotations

import math

import numpy as np

from traffic import road_grade as G

TOP_M_S2 = 3.0                   # the stronger car's most (the action's top is ACTION_TOP_M_S2)
ACTION_TOP_M_S2 = 2.0            # environments/sumo_mappo_env.action_to_acceleration(1.0)
MAX_DRIVE_NM = 1160.             # per driven wheel (the Americano: 700): the force balance gives 3.1 m/s^2 at 15 m/s
STRONG_CAR = dict(G.AMERICANO_V14, vehicle=G.AMERICANO_V14['vehicle'] + '+strong-v17-8',
                  max_drive_nm_per_wheel=MAX_DRIVE_NM)
REQUEST_TOLERANCE_M_S2 = 1e-5    # the driver's request against the action's own (float32 action, about 2e-7 apart)


def drive_ceiling(speed_m_s, grade, headroom_m_s2):
    """The stronger car's drive limit (m/s^2) at this speed on this grade (rise/run), less the headroom."""
    return G.drive_ceiling(STRONG_CAR, speed_m_s, grade) - headroom_m_s2


def ceiling(bounds, drive, top=TOP_M_S2):
    """The car's acceleration ceiling: the environment's bounds (speed limit, following, lane end; None where there is
    none) and the drive bound, under `top`, within [-4.5, top]. With top 2.0 it equals the v14 environment's
    drive-limited ceiling, np.clip(min(ceiling, drive), -4.5, 2.) of acceleration_constraints' ceiling."""
    values = [v for v in bounds.values() if v is not None]
    return float(np.clip(min(top, drive, *values), -4.5, top))


def request(action_m_s2, wanted_m_s2, top=TOP_M_S2):
    """The physical request of the stronger car's decision: the driver's own (`wanted_m_s2`) when it asks for more
    than the action can say and the action is at its top, up to `top`; otherwise the action's.

    With no wanted request it is the action's. A wanted request above the action's top with the action below its top,
    or a wanted request at or under the top that the action doesn't carry, means the driver and the environment
    disagree: an error."""
    if wanted_m_s2 is None:
        return action_m_s2
    if not math.isfinite(wanted_m_s2):
        raise ValueError(f'Non-finite request {wanted_m_s2!r}')
    if wanted_m_s2 > ACTION_TOP_M_S2:
        if action_m_s2 != ACTION_TOP_M_S2:
            raise ValueError(f'The driver asked for {wanted_m_s2} m/s^2 but the action says {action_m_s2}')
        return min(top, wanted_m_s2)
    if abs(wanted_m_s2 - action_m_s2) > REQUEST_TOLERANCE_M_S2:
        raise ValueError(f'The driver asked for {wanted_m_s2} m/s^2 but the action says {action_m_s2}')
    return action_m_s2
