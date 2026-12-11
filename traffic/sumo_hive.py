"""The hivemind stack on SUMO's own driver (December 11, 2026).

The user, on the feasibility check "Assess SUMO as hivemind base driver": "wait can the sumo model be used as the
base driver for the hivemind decision layer!", then "yes" to building it. Every hivemind car is one of SUMO's own
IDM drivers (the sandbox's per-car driver types), so its base driving, its safe speed and its lane-change safety are
SUMO's. The hivemind layers only issue SUMO commands on top: speed wishes (`setSpeed`, which SUMO caps at the car's
safe speed), routes (`setRoute`, through traffic/goal_legs.py) and per-car driver settings. Nothing here turns a
SUMO safety check off.

Why: on the sandbox's policy driver a step takes about 1.3 s at 600 cars and 9.9 s at 2,000; on SUMO's driver with
the route and cooperation layers it took 30 to 41 ms and 137 to 155 ms (the feasibility check, 1-minute runs).

Layers (each a class that experiments/goal_legs_run.py builds as Class(env, legs, seed) and ticks after SUMO's step):

- `SumoHive`: route following (SUMO's own lane changing toward the goal route, set by GoalLegs) and the intent
  cooperation layer (traffic/intent_coop.IntentCoop: cars that need a lane change ask, hivemind cars beside the gap
  open it), with every speed wish rate-limited (`comfort`).

Rate limit, and why it is needed. `setSpeed(v)` tells SUMO to reach v at once: SUMO goes there at the car's full
deceleration (4.5 m/s^2 x 0.85-1.15 in the sandbox). IntentCoop's rear helper, once its hole is open, asked for the
speed of the car ahead of it in one step (`rear_wish`), and a helper at 22.6 m/s whose leader was at 16.6 m/s braked
at 3.96 m/s^2 for 1.5 s with that leader 87 m ahead (600 cars, 100% share, seed 1, 18.3 s). Every hard brake of a
helper in that run that followed a wish below its speed was this. Here no wish is more than `ease_m_s2` x 0.1 s
below the car's speed or `pull_m_s2` x 0.1 s above it, so the layer never asks for more than SUMO's own comfort.
"""
from __future__ import annotations

from traffic.intent_coop import DT, IntentCoop, IntentCoopSilent

COMFORT = dict(
    ease_m_s2=1.0,    # a speed wish is never more than this x DT under the car's speed...
    pull_m_s2=1.0,    # ...or more than this x DT over it
)


def comfort(speed, wish, c=COMFORT):
    """`wish` limited to one step of comfortable speed change from `speed` (None stays None: SUMO's own speed)."""
    if wish is None:
        return None
    return min(speed + c['pull_m_s2'] * DT, max(speed - c['ease_m_s2'] * DT, wish))


class SumoHive(IntentCoop):
    """Route following + intent cooperation on SUMO's driver, with rate-limited speed wishes."""
    name = 'sumo-hive-v01'

    def __init__(self, env, legs, seed, settings=None, comfort_settings=None):
        super().__init__(env, legs, seed, settings)
        self.c = dict(COMFORT, **(comfort_settings or {}))
        self.counts.setdefault('wishes_limited', 0)

    def _command(self, car, wish, role):
        st = self.env.states.get(car)
        if wish is not None and st is not None:
            limited = comfort(st['speed'], wish, self.c)
            self.counts['wishes_limited'] += abs(limited - wish) > 1e-9
            wish = limited
        super()._command(car, wish, role)


class SumoHiveSilent(IntentCoopSilent):
    """The cooperation-off arm on SUMO's driver: windows and needs counted, nobody helps (drives as `none`)."""
    name = 'sumo-hive-v01-silent'
