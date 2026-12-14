"""Room for a regular car that wants into a line of linked cars (December 12, 2026).

The user: "if a regular car wants to merge into like a linked lane, do they make space fo rit?" At a 0.3 to 0.5 s time
gap a human car cannot fit between two hivemind cars. A regular car has no link, so what the hivemind car acts on is
what it could see: the car beside it indicating. Here that is SUMO's own lane-change state of the regular car: it
wants the lane to its left or right and is blocked.

The layer: every `decide_s`, for each regular car that wants a lane and is blocked, the nearest car behind it on that
lane (within `near_m`), if it is a hivemind car, opens its time gap towards `open_tau_s` by `step_s` per decision and
keeps it there until `hold_s` after the last time the regular car asked; then close following takes the gap back
(traffic/sumo_follow.py reads `env.tau_holds`). Only the time gap is changed, never a speed command. The regular car
does its own lane change with SUMO's own checks.

Stack with close following: UniformAV+traffic.sumo_follow:TightFollow+...+traffic.sumo_room:MergeRoom.
`MergeRoomSilent` counts and changes nothing. Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

from collections import defaultdict

DT = .1
WANTS = {1: 1 << 1, -1: 1 << 2}                     # SUMO lane-change state: wants left, wants right
BLOCKED = sum(1 << b for b in range(9, 15))         # blocked by a leader or follower on either side, overlap, no space
SETTINGS = dict(
    decide_s=0.5,
    near_m=40.,          # the hivemind car behind on the wanted lane is at most this far back
    open_tau_s=1.5,      # the time gap it opens to
    step_s=0.2,          # per decision (0.4 s of gap per second)
    hold_s=6.,           # kept this long after the regular car last asked
    min_speed=0.,        # also in queues
)


class MergeRoom:
    name = 'sumo-merge-room-v01'
    act = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.regular = self._askers(legs)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.open = {}                   # hivemind car -> dict(tau, until)
        self.counts = defaultdict(int)

    need = 0                             # further bits the asking car's lane-change state must have

    def _askers(self, legs):
        return sorted(set(getattr(legs, 'all_cars', ())) - self.hive)

    def _holds(self):
        holds = self.env.__dict__.get('tau_holds')
        if holds is None:
            holds = self.env.tau_holds = {}
        return holds

    def _decide(self, states, t):
        s, c = self.s, self.counts
        for car in self.regular:
            if car not in states:
                continue
            for side in (1, -1):
                try:
                    wish = self.v.getLaneChangeState(car, side)[0]
                    if not (wish & WANTS[side] and wish & BLOCKED and wish & self.need == self.need):
                        continue
                    behind = self.v.getNeighbors(car, 1 if side == 1 else 0)      # followers on that side
                except Exception:
                    continue
                c['asks'] += 1
                near = [(d, other) for other, d in behind if other in self.hive and d <= s['near_m']]
                if not near:
                    c['asks_no_hivemind_behind'] += 1
                    continue
                helper = min(near)[1]
                if not self.act:
                    continue
                if helper not in self.open:
                    try:
                        self.open[helper] = dict(tau=self.v.getTau(helper), until=0.)
                    except Exception:
                        continue
                    c['opened'] += 1
                self.open[helper]['until'] = t + s['hold_s']
        holds = self._holds()
        for helper, r in list(self.open.items()):
            if t >= r['until'] or helper not in states:
                self.open.pop(helper)
                holds.pop(helper, None)             # close following goes on from the value it last saw
                continue
            if r['tau'] < s['open_tau_s']:
                r['tau'] = min(s['open_tau_s'], r['tau'] + s['step_s'])
                try:
                    self.v.setTau(helper, r['tau'])
                except Exception:
                    pass
            holds[helper] = r['tau']
            c['open_car_s'] += s['decide_s']

    def tick(self):
        if self.steps % self.every == 0:
            self._decide(self.env.states, self.env.time)
        self.steps += 1

    def release(self):
        holds = self._holds()
        for helper in self.open:
            holds.pop(helper, None)
        self.open.clear()


class LineRoom(MergeRoom):
    """Room for a hivemind car whose route needs a lane that a tight line holds (December 13): the same opening, asked
    by hivemind cars, and only for a change the route needs (SUMO's `strategic`), not for overtaking. In the link
    controller's first run in traffic the missed splits went from 71 to 164: a line at 0.5 s has no hole."""
    name = 'sumo-line-room-v01'
    need = 1 << 3

    def _askers(self, legs):
        return sorted(self.hive)


class LineRoomAll(LineRoom):
    """... and for regular cars too."""
    name = 'sumo-line-room-all-v01'

    def _askers(self, legs):
        return sorted(getattr(legs, 'all_cars', ()))


class MergeRoomSilent(MergeRoom):
    name = 'sumo-merge-room-v01-silent'
    act = False
