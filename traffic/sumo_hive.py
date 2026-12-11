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

    def release(self):
        """Put back every per-car SUMO setting this layer changed."""
        for asker in list(self.jobs):
            self._end(asker, 'released')
        for car in list(self.__dict__.get('_modes', {})):
            self._mode(car, True)
        for car in self.hive:
            try:
                self.v.setSpeed(car, -1)
            except Exception:
                pass

    def tick(self):
        super().tick()
        if self.c['gate']:
            self._gate(self.env.states)


class SumoHiveSilent(IntentCoopSilent):
    """The cooperation-off arm on SUMO's driver: windows and needs counted, nobody helps (drives as `none`)."""
    name = 'sumo-hive-v01-silent'


# ---------------------------------------------------------------------------------------- intent cooperation, upstream
AHEAD = dict(
    decide_s=0.5,
    # -- the car with the intent (never given a speed wish, never held back) --
    early=True,            # it changes lane as soon as a comfortable hole is beside it, long before SUMO would
    late_s=8.,             # with less slack than this the change is SUMO's alone (its own urgent lane changing)
    change_s=3.,           # (slack: time left at its speed, less this per change still needed)
    front_s=1.2,           # a comfortable hole: time gap to the new leader at the car's speed...
    rear_s=1.2,            # ...from the new follower at the follower's speed...
    min_m=3.,              # ...this much bumper room either side...
    closing_m_s2=2.,       # ...and dv^2 / (2 x this) more for a faster follower (or a slower leader)
    pin_s=40.,             # after an early change the car keeps its lane this long (no change back for speed or keep-right)
    # -- the helper: the hivemind car that would be the new follower, when the hole is too short --
    # Helpers act upstream only: for a car blocked this long with slack between help_until_s and help_from_s. Nearer
    # than that, SUMO's own urgent lane changing takes the first gap it calls safe, before the hole is comfortable:
    # with helps in the last 45 s of slack, the hard braking sat just after the change (600 cars, 100%, seed 1, 4 min:
    # 212 hard-brake steps of cars that had just been let in and 158 of their helpers, 3 during the help itself).
    help_from_s=90.,
    help_until_s=20.,
    blocked_for_s=4.,
    reach_m=250.,          # ...heard within this distance
    drift_m_s2=0.5,        # it drifts back at most this fast (a lift of the foot, not a brake)...
    under_m_s=1.5,         # ...to at most this far under the speed it had when the help began...
    asker_slow_m_s=3.,     # the help ends when the intent car is this far under that speed (SUMO is slowing it)
    floor_m_s=8.,          # ...never under this speed (no help in slow traffic: a moving hole is no use there)
    behind_s=1.5,          # refused with any car closer than this behind it
    hold_s=20.,            # one help lasts at most this long
    rest_s=10.,            # and the helper is left alone this long after
    own_margin_s=5.,       # a car with an intent of its own helps only one with this many seconds less slack
    # -- late: a hivemind pair accepts a shorter gap for the change, then lets it grow back (`_relax`) --
    relax=False,           # off in IntentAhead; on in IntentAheadRelax
    relax_tau_s=0.7,       # the time gap both cars take for the manoeuvre (SUMO's safe-speed check stays on)
    relax_hold_s=12.,      # at most this long at the short gap...
    restore_s=10.,         # ...then back to each car's own time gap over this long
)
SPEED_GAIN_KEEP_RIGHT_BITS = 0b11110000   # SUMO lane-change mode bits 4-7
TRACI_NO_SPEED_ADAPT = 0b1100000000       # bits 8-9 = 11: a requested change respects gaps and never changes speed


class IntentAhead(IntentCoop):
    """Intent cooperation that acts upstream (v02, on SUMO's driver).

    The user, December 11: "allowing vehicles to communicate intentions with each other so they can act accordingly".
    v01 (IntentCoop / SumoHive) negotiated the last 200 m: a car already blocked asked, helpers changed speed, and the
    asker was steered to a place. Measured at 600 cars, 100% share, 10 minutes, 2 seeds against the same cars as
    plain SUMO drivers: 91 to 109 hard-brake steps per car-hour instead of 67 to 69, 9 to 27 missed splits instead
    of 0 to 3, 49.2 to 50.1 mph instead of 50.8 to 51.1. Cause: SUMO's own lane changing already slows a blocked car
    to fall in behind its blocker, the layer slowed it too, and a slow asker cannot be let into a faster lane
    (14 of 15 cars that missed a split were askers being served).

    Here every hivemind car broadcasts its intent as soon as its plan has one (`windows`: which way it must change,
    how far it has, its slack), and the others act on it early:

    - **The intent car** changes lane the moment a comfortable hole is beside it (`_comfortable`), without waiting
      for SUMO's own urgency and without changing its speed for it (a requested change that respects SUMO's gap
      checks, speed adaptation off). It is never given a speed wish and never held back. With `late_s` of slack or
      less the change is SUMO's alone, as without the layer.
    - **The helper** is the hivemind car that would be its new follower, when the hole is too short behind: it
      drifts back (`drift_m_s2`, a lift of the foot) until the hole is comfortable. Refused with a car close behind
      it, in slow traffic, or when its own intent is as urgent.
    - Nobody is asked to pull ahead: v01's front helpers ran up on their own leaders.

    SUMO's safety checks stay on throughout. Counters: intents, early changes, helps and why they were refused.
    """
    name = 'intent-ahead-v02'
    roles, slot = ('rear',), False

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, None)
        self.a = dict(AHEAD, **(settings or {}))
        self.every = max(1, int(round(self.a['decide_s'] / DT)))
        self.pinned, self.rest, self.wish, self.blocked, self.relaxed = {}, {}, {}, {}, {}
        self._base_mode, self._first_mode = {}, {}
        for car in self.hive:      # a requested change never slows the car down to find a gap (chain formation, v8)
            try:
                first = self.v.getLaneChangeMode(car)
                self._first_mode[car] = first & TRACI_NO_SPEED_ADAPT
                mode = self._base_mode[car] = first | TRACI_NO_SPEED_ADAPT
                self.v.setLaneChangeMode(car, mode)
            except Exception:
                pass

    # -- what a car knows -----------------------------------------------------------------------------------------
    def _window(self, car, st):
        w = super()._window(car, st)
        if w is not None:
            w['slack'] = w['ahead_m'] / max(st['speed'], self.a['floor_m_s']) - self.a['change_s'] * abs(w['changes'])
        return w

    def _room(self, car, delta, states):
        """(short_front_m, short_rear_m, rear id): how much room the hole beside `car` lacks ahead and behind
        (0: comfortable), and the car that would follow it."""
        a, st = self.a, states[car]
        rear, front, _ = self._neighbours(car, delta)
        v = st['speed']
        short_front = short_rear = 0.
        if front is not None:
            f = states.get(front[0])
            vf = f['speed'] if f is not None else v
            short_front = a['min_m'] + a['front_s'] * v + max(0., v - vf) ** 2 / (2. * a['closing_m_s2']) - front[1]
        if rear is not None:
            r = states.get(rear[0])
            vr = r['speed'] if r is not None else v
            short_rear = a['min_m'] + a['rear_s'] * vr + max(0., vr - v) ** 2 / (2. * a['closing_m_s2']) - rear[1]
        return max(0., short_front), max(0., short_rear), rear[0] if rear is not None else None

    def _pin(self, car, on):
        base = self._base_mode.get(car)
        if base is None:
            return
        try:
            self.v.setLaneChangeMode(car, base & ~SPEED_GAIN_KEEP_RIGHT_BITS if on else base)
        except Exception:
            pass

    # -- every decision -------------------------------------------------------------------------------------------
    def _decide(self, states):
        a, t, c = self.a, self.env.time, self.counts
        self.windows = {}
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            w = self._window(car, st)
            if w is not None:
                self.windows[car] = w
                if car not in self.asked:
                    self.asked.add(car)
                    c['intents'] += 1
                    c['intent_first_ahead_m_sum'] += int(w['ahead_m'])
        self.asked &= set(self.windows)
        for car in [x for x in self.blocked if x not in self.windows]:
            self.blocked.pop(car)
        for car in [x for x, until in self.pinned.items() if t >= until or x not in states]:
            self.pinned.pop(car)
            self._pin(car, False)
        # helps that are over
        for asker, job in list(self.jobs.items()):
            w = self.windows.get(asker)
            if w is None or w['delta'] != job['delta']:
                self._end(asker, 'changed')
            elif w['slack'] <= a['help_until_s']:
                self._end(asker, 'late')              # SUMO's own lane changing from here
            elif t - job['since'] > a['hold_s']:
                self._end(asker, 'timeout')
            elif job['rear'] not in states:
                self._end(asker, 'gone')
        for car in sorted(self.windows, key=lambda x: (self.windows[x]['slack'], x)):
            w, st = self.windows[car], states[car]
            c['windows'] += 1
            if w['slack'] <= a['late_s']:
                c['late_decisions'] += 1          # SUMO's own urgent lane changing; a help under way goes on
            if a['relax'] and self.comm and w['slack'] <= a['help_until_s'] and car not in self.relaxed:
                self._relax(car, w, states, t)
            short_front, short_rear, rear = self._room(car, w['delta'], states)
            if short_front <= 0. and short_rear <= 0.:
                self.blocked.pop(car, None)
                if a['early'] and w['slack'] > a['late_s'] and car not in self.helping:
                    self._early(car, w, states)
                continue
            c['blocked_decisions'] += 1
            since = self.blocked.setdefault(car, t)
            if car in self.jobs or not self.comm or not a['help_until_s'] < w['slack'] <= a['help_from_s'] \
                    or t - since < a['blocked_for_s']:
                continue
            if short_rear <= 0.:
                c['blocked_ahead_only'] += 1        # the hole is short ahead: the car's own driver falls back
                continue
            why = self._helper_refusal(car, w, rear, states, t)
            if why is not None:
                c[f'refused_{why}'] += 1
                continue
            self.jobs[car] = dict(asker=car, since=t, need=w['need'], delta=w['delta'], rear=rear, front=None,
                                  rear_gap=None, front_gap=None, anchor=None, anchor_gap=None,
                                  v0=states[rear]['speed'])
            self.helping[rear] = car
            c['agreed'] += 1
            c['helpers_rear'] += 1
            self.legs.count(car, 'requests_made')
            self.legs.count(rear, 'requests_received')
            self.log.append((round(t, 1), 'agree', car, rear, '', w['delta'], round(w['slack'], 1), int(w['ahead_m'])))

    def _early(self, car, w, states):
        """The intent car's early lane change, with a comfortable hole beside it (a lane planner overrides this)."""
        try:
            self.v.changeLaneRelative(car, w['delta'], self.a['decide_s'] + DT)
        except Exception:
            return
        self.counts['early_requests'] += 1
        if car not in self.pinned:
            self._pin(car, True)
        self.pinned[car] = self.env.time + self.a['pin_s']

    def release(self):
        """Put back every per-car SUMO setting this layer changed (the live view calls it before it builds a new
        layer on the same scene): helpers' speed wishes and every hivemind car's lane-change mode."""
        for asker in list(self.jobs):
            self._end(asker, 'released')
        self.pinned.clear()
        for car, r in self.relaxed.items():
            try:
                self.v.setTau(car, r['own'])
            except Exception:
                pass
        self.relaxed.clear()
        for car, mode in self._base_mode.items():
            try:
                self.v.setSpeed(car, -1)
                self.v.setLaneChangeMode(car, mode & ~TRACI_NO_SPEED_ADAPT | self._first_mode.get(car, 0))
            except Exception:
                pass

    # -- late: relaxed gaps between a hivemind pair -----------------------------------------------------------------
    def _relax(self, car, w, states, t):
        """In SUMO's urgent zone the change is SUMO's, and SUMO lets a car in only at the follower's full time gap
        (and brakes the follower afterwards to restore it: the hard braking measured just after merges). When the
        car that would follow is hivemind too, both know the plan: they take a short time gap (`relax_tau_s`) for
        the manoeuvre, so SUMO accepts the change sooner and nobody brakes for a gap that is short on purpose, and
        then go back to their own time gap gradually. SUMO's safe-speed and lane-change checks stay on; only the
        cars' time gap changes, for seconds, and only for a pair of hivemind cars."""
        rear, front, blocked = self._neighbours(car, w['delta'])
        if not blocked or rear is None or rear[0] not in self.hive or rear[0] in self.relaxed:
            return
        for x in (car, rear[0]):
            try:
                own = self.v.getTau(x)
                if own <= self.a['relax_tau_s']:
                    continue
                self.v.setTau(x, self.a['relax_tau_s'])
            except Exception:
                continue
            self.relaxed[x] = dict(own=own, until=t + self.a['relax_hold_s'], partner=car)
        self.counts['relaxed_pairs'] += 1

    def _restore(self, t):
        a = self.a
        for x, r in list(self.relaxed.items()):
            if t < r['until'] and r['partner'] in self.windows:
                continue                                   # the change is still to come
            r.setdefault('from', t)
            share = min(1., (t - r['from']) / a['restore_s'])
            try:
                self.v.setTau(x, a['relax_tau_s'] + share * (r['own'] - a['relax_tau_s']))
            except Exception:
                share = 1.
            if share >= 1.:
                self.relaxed.pop(x)

    def _helper_refusal(self, car, w, rear, states, t):
        a = self.a
        if rear is None or rear not in self.hive:
            return 'no_hivemind_follower'
        h = states.get(rear)
        if h is None:
            return 'gone'
        if rear in self.helping or rear in self.jobs:
            return 'busy'
        if t < self.rest.get(rear, -1.):
            return 'resting'
        if h['speed'] < a['floor_m_s'] or states[car]['speed'] < a['floor_m_s']:
            return 'slow'
        if h['lane_id'].startswith(':'):
            return 'junction'
        own = self.windows.get(rear)
        if own is not None and own['slack'] < w['slack'] + a['own_margin_s']:
            return 'own_intent'
        if not self._hears(car, rear, states):
            return 'far'
        try:
            got = self.v.getFollower(rear, 60.)
        except Exception:
            got = None
        if got and got[0] and got[1] < a['behind_s'] * max(h['speed'], 1.):
            return 'car_behind'
        return None

    def _hears(self, a, b, states):
        import math
        (ax, ay), (bx, by) = (states[a]['x'], states[a]['y']), (states[b]['x'], states[b]['y'])
        return math.hypot(ax - bx, ay - by) <= self.a['reach_m']

    def _end(self, asker, why):
        job = self.jobs.pop(asker, None)
        if job is None:
            return
        helper = job['rear']
        self.helping.pop(helper, None)
        self.rest[helper] = self.env.time + self.a['rest_s']
        self._release(helper)
        self.counts[f'ended_{why}'] += 1
        self.log.append((round(self.env.time, 1), f'end:{why}', asker, helper, '', job['delta'], '', ''))

    def _release(self, helper):
        self.wish.pop(helper, None)
        try:
            self.v.setSpeed(helper, -1)
        except Exception:
            pass

    # -- every step -----------------------------------------------------------------------------------------------
    def tick(self):
        states, a = self.env.states, self.a
        self._motion(states)
        if self.steps % self.every == 0:
            self._decide(states)
            if self.relaxed:
                self._restore(self.env.time)
        self.steps += 1
        if self.steps % 300 == 0:
            self.write()
        for asker, job in list(self.jobs.items()):
            st, h = states.get(asker), states.get(job['rear'])
            if st is None or h is None:
                self._end(asker, 'gone')
                continue
            v = h['speed']
            # The helper drifts to under_m_s under the speed IT had when the help began, not under the intent car's:
            # SUMO slows a blocked car, and a helper that followed that speed down slowed with it (v01, and v02's
            # first runs: 6 missed splits a run with helpers against 1.7 without, 600 cars, 100%, 3 seeds).
            if st['speed'] < job['v0'] - a['asker_slow_m_s']:
                self._end(asker, 'asker_slowed')
                continue
            low = max(a['floor_m_s'], job['v0'] - a['under_m_s'])
            if v <= low:
                # far enough under the intent car's speed: the hole grows by itself; SUMO drives (it will not go
                # faster than this wish, and is free to go slower)
                wish = max(v, low)
            else:
                wish = max(low, v - a['drift_m_s2'] * DT)
            self.wish[job['rear']] = wish
            try:
                self.v.setSpeed(job['rear'], max(0., wish))
                self.counts['steps_rear'] += 1
            except Exception:
                pass


class IntentAheadSilent(IntentAhead):
    """Radio off: every car still plans its own early lane changes from its own route; nobody helps."""
    name = 'intent-ahead-v02-silent'
    comm = False


class IntentAheadHelpOnly(IntentAhead):
    """Ablation: helpers act on broadcast intents; the intent car's lane change stays SUMO's own."""
    name = 'intent-ahead-v02-help-only'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, early=False))


class IntentAheadRelax(IntentAhead):
    """IntentAhead plus relaxed gaps between a hivemind pair in the last seconds before a split (`_relax`)."""
    name = 'intent-ahead-v02-relax'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, relax=True))
