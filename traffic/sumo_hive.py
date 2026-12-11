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
    # the asker's lane change: SUMO makes it, but only once the hole is comfortable (see `SumoHive._gate`)
    gate=True,
    gate_front_s=1.2,     # time gap to the new leader, at the asker's speed...
    gate_rear_s=1.2,      # ...and from the new follower, at its speed
    gate_min_m=3.,        # plus this much bumper room either side
    gate_closing_m_s2=2.,  # a faster new follower needs dv^2 / (2 x this) more room
    gate_slack_s=6.,      # with less slack than this, SUMO changes lane as it would anyway (no missed split for comfort)
    # a front helper does not pull ahead into the car ahead of it
    front_room_s=2.0,     # it pulls only with at least this time gap (plus gate_min_m) to its own leader
    # a rear helper is refused when any car (hivemind or regular) is close behind it, not only a regular car
    any_close_s=1.5,
)
STRATEGIC_BITS = 0b11      # SUMO lane-change mode bits 0-1: changes for the route (strategic)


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

    def _human_close_behind(self, car, speed):
        """Refuse a rear helper with any car close behind it: at 100% share every follower is hivemind, and the car
        behind an easing helper braked hard (600 cars, 100%, seed 1: 202 hard-brake steps behind rear helpers)."""
        try:
            got = self.v.getFollower(car, 60.)
        except Exception:
            return False
        if not got or not got[0]:
            return False
        return got[1] < self.c['any_close_s'] * max(speed, 1.)

    def _command(self, car, wish, role):
        st = self.env.states.get(car)
        if role == 'front' and wish is not None and st is not None and wish > st['speed']:
            lead = self._leader(car)
            if lead is not None and lead[1] < self.c['gate_min_m'] + self.c['front_room_s'] * st['speed']:
                self.counts['front_held_by_leader'] = self.counts.get('front_held_by_leader', 0) + 1
                wish = None
        if wish is not None and st is not None:
            limited = comfort(st['speed'], wish, self.c)
            self.counts['wishes_limited'] += abs(limited - wish) > 1e-9
            wish = limited
        super()._command(car, wish, role)


    # -- the asker's lane change -----------------------------------------------------------------------------------
    def _mode(self, car, strategic):
        """Strategic lane changes on or off for `car` (its other lane-change bits, and every safety check, kept)."""
        modes = self.__dict__.setdefault('_modes', {})
        if car not in modes:
            try:
                modes[car] = self.v.getLaneChangeMode(car)
            except Exception:
                return
        want = modes[car] if strategic else modes[car] & ~STRATEGIC_BITS
        current = self.__dict__.setdefault('_mode_now', {})
        if current.get(car, modes[car]) != want:
            # The mode bits only stop SUMO from making the change: its lane-change model still slows a car whose
            # change is blocked, to fall in behind the blocker (askers braked at 3.0-3.6 m/s^2 with no car ahead,
            # 600 cars, 100%, seed 1, t 33-35 s and 59-61 s). lcStrategic -1 switches the strategic model itself off
            # while the asker is held; the layer's slot wish places it behind its anchor instead.
            strategic_param = self.__dict__.setdefault('_strategic', {})
            try:
                if not strategic and car not in strategic_param:
                    strategic_param[car] = self.v.getParameter(car, 'laneChangeModel.lcStrategic')
                self.v.setLaneChangeMode(car, want)
                self.v.setParameter(car, 'laneChangeModel.lcStrategic',
                                    strategic_param.pop(car) if strategic and car in strategic_param else
                                    ('-1' if not strategic else self.v.getParameter(car, 'laneChangeModel.lcStrategic')))
            except Exception:
                return
            current[car] = want

    def _ready(self, asker, job, states):
        """Whether the hole in the lane the asker wants is comfortable: time gaps either side, and room for a faster
        follower to slow down gently."""
        c, a = self.c, states.get(asker)
        if a is None:
            return True
        rear, front, _ = self._neighbours(asker, job['delta'])
        v = a['speed']
        if front is not None and front[1] < c['gate_min_m'] + c['gate_front_s'] * v:
            return False
        if rear is not None:
            r = states.get(rear[0])
            vr = r['speed'] if r is not None else v
            need = c['gate_min_m'] + c['gate_rear_s'] * vr + max(0., vr - v) ** 2 / (2. * c['gate_closing_m_s2'])
            if rear[1] < need:
                return False
        return True

    def _gate(self, states):
        """The asker changes lane when the hole is comfortable, not at SUMO's minimum safe gap. SUMO still makes the
        change and checks it. Strategic changes are switched off for the asker until then, so it neither squeezes
        into a short gap nor brakes in its lane to find one. With little slack left SUMO is given the change back."""
        held = self.__dict__.setdefault('_held', set())
        for asker, job in self.jobs.items():
            w = self.windows.get(asker)
            late = w is not None and w['slack'] < self.c['gate_slack_s']
            ok = late or self._ready(asker, job, states)
            self._mode(asker, ok)
            if not ok:
                held.add(asker)
                self.counts['asker_held_steps'] = self.counts.get('asker_held_steps', 0) + 1
            else:
                held.discard(asker)
        for car in [c for c in held if c not in self.jobs]:
            self._mode(car, True)
            held.discard(car)

    def tick(self):
        super().tick()
        if self.c['gate']:
            self._gate(self.env.states)


class SumoHiveSilent(IntentCoopSilent):
    """The cooperation-off arm on SUMO's driver: windows and needs counted, nobody helps (drives as `none`)."""
    name = 'sumo-hive-v01-silent'
