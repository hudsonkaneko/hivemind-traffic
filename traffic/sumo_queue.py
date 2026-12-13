"""Faster queue discharge on SUMO's driver: hivemind cars leave a queue with short, steady gaps
(December 11, 2026).

The user queued this with the zipper ("lets queue up 1 and 2"; 2 = when a queue starts moving, hivemind cars pull
away together with short, steady gaps instead of each one reacting late; the goal is more cars through the
bottlenecks).

What limits a queue's discharge on SUMO's driver: each car follows the one ahead at its time gap (`tau`, 1.5 s for
the uniform hivemind driver), so a lane leaving a queue passes at most one car per (tau + car length / speed):
about 1,900 cars an hour at 1.5 s, 2,900 at 0.8 s. Cars that share their plan can hold the shorter gap safely
while they pull away.

The layer: a hivemind car that is in a queue (under `queue_m_s`, with a car within `queue_gap_m` ahead) and whose
leader is also hivemind takes the time gap `tau_s` until it is clear of the queue (`clear_m_s` for `clear_s`), then
goes back to its own time gap over `restore_s`. Behind a regular car it keeps its own gap: that driver has not
agreed to anything. Nothing else changes: SUMO's car-following, safe speed and lane-change checks stay on, and the
shorter gap applies only at queue speeds and while accelerating out of them.

Counters: cars and car-seconds at the short gap. `QueueSilent` changes nothing and counts what would have happened.
Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

from collections import defaultdict

DT = .1
SETTINGS = dict(
    decide_s=0.5,
    queue_m_s=6.,        # in a queue: slower than this...
    queue_gap_m=15.,     # ...with a car this near ahead
    tau_s=0.8,           # the time gap while leaving the queue
    clear_m_s=14.,       # clear of the queue: faster than this...
    clear_s=4.,          # ...for this long
    max_s=90.,           # or after this long at the short gap, whatever the speed
    restore_s=10.,       # back to the car's own time gap over this long
)


class QueueDischarge:
    name = 'sumo-queue-v01'
    comm = True
    any_leader = False     # True: the short gap behind regular cars too (the control arm, `QueueAnyLeader`)

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.short = {}       # car -> dict(own tau, since, clear_since or None)
        self.restoring = {}   # car -> dict(own, since)
        self.counts = defaultdict(int)

    def _decide(self, states):
        s, t, c = self.s, self.env.time, self.counts
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            v = st['speed']
            r = self.short.get(car)
            if r is not None:
                c['short_gap_car_s'] += s['decide_s']
                if v >= s['clear_m_s']:
                    r['clear'] = r['clear'] if r['clear'] is not None else t
                else:
                    r['clear'] = None
                if (r['clear'] is not None and t - r['clear'] >= s['clear_s']) or t - r['since'] > s['max_s']:
                    self.short.pop(car)
                    self.restoring[car] = dict(own=r['own'], since=t)
                continue
            if car in self.restoring or v >= s['queue_m_s'] or st['lane_id'].startswith(':'):
                continue
            try:
                lead = self.v.getLeader(car, s['queue_gap_m'] + 5.)
            except Exception:
                lead = None
            if not lead or not lead[0] or lead[1] > s['queue_gap_m']:
                continue
            c['queued_decisions'] += 1
            if lead[0] not in self.hive:
                c['behind_regular'] += 1
                if not self.any_leader:
                    continue
            if not self.comm:
                continue
            try:
                own = self.v.getTau(car)
                if own <= s['tau_s']:
                    continue
                self.v.setTau(car, s['tau_s'])
            except Exception:
                continue
            self.short[car] = dict(own=own, since=t, clear=None)
            c['short_gap_starts'] += 1
        for car, r in list(self.restoring.items()):
            share = min(1., (t - r['since']) / s['restore_s'])
            try:
                self.v.setTau(car, s['tau_s'] + share * (r['own'] - s['tau_s']))
            except Exception:
                share = 1.
            if share >= 1.:
                self.restoring.pop(car)

    def tick(self):
        if self.steps % self.every == 0:
            self._decide(self.env.states)
        self.steps += 1

    def release(self):
        for store in (self.short, self.restoring):
            for car, r in store.items():
                try:
                    self.v.setTau(car, r['own'])
                except Exception:
                    pass
            store.clear()


class QueueSilent(QueueDischarge):
    """Changes nothing; counts the queued decisions."""
    name = 'sumo-queue-v01-silent'
    comm = False


class QueueAnyLeader(QueueDischarge):
    """Control arm (the user, December 11, 2026, "ok sure" to a control that separates "shorter gaps" from
    "cooperation"): the same short gap while leaving a queue, behind ANY leader, regular cars included. No car has
    agreed to anything here; it is what a lone automated car could do by itself. At 100% share it is the same as
    `QueueDischarge` (every leader is a hivemind car), so it only tells something at mixed shares."""
    name = 'sumo-queue-v01-any-leader'
    any_leader = True


class ShortGapAlways:
    """Second control, for 100% share: every hivemind car keeps the short time gap all the time, queue or not.
    If this does as well as `QueueDischarge`, the gain is the time gap itself and not when it is used."""
    name = 'sumo-short-gap-always-v01'

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.s = env, dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.own = {}
        self.counts = defaultdict(int)
        for car in legs.hive:
            try:
                own = self.v.getTau(car)
                if own > self.s['tau_s']:
                    self.v.setTau(car, self.s['tau_s'])
                    self.own[car] = own
            except Exception:
                pass
        self.counts['short_gap_cars'] = len(self.own)

    def tick(self):
        pass

    def release(self):
        for car, own in self.own.items():
            try:
                self.v.setTau(car, own)
            except Exception:
                pass
        self.own.clear()


class ShortGapTight(ShortGapAlways):
    """Control for traffic.sumo_follow:TightFollow: 0.4 s behind anyone, all the time, no link. In SUMO this is as
    safe as the linked version because SUMO's cars sense without lag; on real sensors it is not (the braking model),
    so this arm only says how much of the gain is the gap, never that a lone car could drive it."""
    name = 'sumo-short-gap-tight-04'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(tau_s=.4), **(settings or {})))
