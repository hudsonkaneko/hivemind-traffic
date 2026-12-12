"""PROBE, not a feature: do hivemind cars save time by routing on shared live travel times? (December 11, 2026)

The goal router (traffic/goal_legs.py) gives every car the fastest free-flow route and never looks at traffic. On the
LA network about a quarter of the legs through the I-10 eastbound lane drop have a parallel route that costs a few
percent more free-flow time. This probe asks whether sending cars that way saves time, before anything is built.

What the hivemind cars share: the speed each of them drives on its way, kept per way as a running mean (`live`). A
way no hivemind car is on drifts back to its speed limit.

Arms (layer interface: Class(env, legs, seed), tick(), counts, release()):
  RerouteSilent   computes everything, changes nothing (counts what it would have done).
  RerouteSolo     every car alone: when the route that is fastest on the shared times beats its own by `gain_s` and
                  `gain_share`, and the place where the two part is at least `notice_m` ahead, it takes it. No car
                  knows what the others chose (the control: the same data, no coordination).
  RerouteSplit    the same, and the hive keeps count of the cars it has sent towards each narrowing way that have not
                  reached it yet. Each of them costs the next car `headway_s` / lanes there, so cars stop piling
                  onto an alternative before the shared times show it.

Bookkeeping: a changed route is the leg's route from then on (free-flow time, goal and tail unchanged), counted on
the leg as `route_changes`, not as a missed split or a reroute.
"""
from __future__ import annotations

import heapq
import math
from collections import defaultdict

DT = .1
SETTINGS = dict(
    decide_s=5.,        # shared speeds are refreshed and cars decide this often
    mean_s=30.,         # running mean of a way's shared speed
    forget_s=120.,      # a way with no hivemind car on it drifts back to its limit over about this long
    gain_s=20.,         # a change must save this much...
    gain_share=.10,     # ...and this share of the remaining travel time
    notice_m=500.,      # road before the place where the old and new routes part
    hold_s=60.,         # a car that changed route keeps it this long
    headway_s=1.9,      # RerouteSplit: one car sent to a narrowing way costs the next this / lanes
    floor_mps=1.,
)


class RerouteSilent:
    name = 'sumo-reroute-probe-silent'
    act = False
    coordinated = False

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)      # the cars that may change route
        self.seen = self.hive                 # the cars whose speeds make the travel times
        self.roads = r = legs.roads
        self.lanes = {e: len(r.lanes_of[e]) for e in r.edges}
        self.live = {e: r.speed[e] for e in r.edges}
        before = defaultdict(int)
        for p, nxt in r.after.items():
            for e in nxt:
                before[e] += self.lanes.get(p, 0)
        self.narrowing = frozenset(e for e in r.edges if before[e] > self.lanes[e])
        self.sent = defaultdict(set)          # narrowing way -> cars sent towards it, not there yet
        self.sent_of = defaultdict(set)       # car -> the narrowing ways it was sent towards
        self.hold = {}                        # car -> time before which it keeps its route
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.counts = defaultdict(int)

    # -- shared travel times --------------------------------------------------------------------------------------
    def _observe(self, states):
        s = self.s
        tot, n = defaultdict(float), defaultdict(int)
        for car in self.seen:
            st = states.get(car)
            if st is None or st['lane_id'].startswith(':'):
                continue
            e = st['lane_id'].rsplit('_', 1)[0]
            tot[e] += st['speed']
            n[e] += 1
        a, f = min(1., s['decide_s'] / s['mean_s']), min(1., s['decide_s'] / s['forget_s'])
        for e in self.live:
            if n.get(e):
                self.live[e] += a * (min(tot[e] / n[e], self.roads.speed[e]) - self.live[e])
            else:
                self.live[e] += f * (self.roads.speed[e] - self.live[e])

    def _secs(self, e, metres=None):
        metres = self.roads.length[e] if metres is None else metres
        return metres / max(self.live[e], self.s['floor_mps'])

    def _extra(self, e, car):
        if not self.coordinated or e not in self.narrowing:
            return 0.
        return len(self.sent[e] - {car}) * self.s['headway_s'] / self.lanes[e]

    def _cost(self, ways, pos, goal_pos, car):
        """Seconds along `ways` from `pos` on the first to `goal_pos` on the last, on the shared times."""
        r, c = self.roads, 0.
        for k, e in enumerate(ways):
            if k:
                via_m, via_v = r.after[ways[k - 1]][e]
                c += via_m / max(via_v, .1) + self._extra(e, car)
            if len(ways) == 1:
                c += self._secs(e, goal_pos - pos)
            elif k == 0:
                c += self._secs(e, r.length[e] - pos)
            elif k == len(ways) - 1:
                c += self._secs(e, goal_pos)
            else:
                c += self._secs(e)
        return c

    def _fastest(self, edge, pos, goal_edge, goal_pos, car):
        r = self.roads
        if edge == goal_edge and goal_pos >= pos:
            return [edge]
        best, back, heap = {}, {}, [(self._secs(edge, r.length[edge] - pos), edge, False)]
        found = False
        while heap:
            c, e, moved = heapq.heappop(heap)
            if e == goal_edge and moved:
                found = True
                break
            if c > best.get((e, moved), math.inf) and moved:
                continue
            for nxt, (via_m, via_v) in r.after.get(e, {}).items():
                total = c + via_m / max(via_v, .1) + self._extra(nxt, car) \
                    + (self._secs(nxt, goal_pos) if nxt == goal_edge else self._secs(nxt))
                if total < best.get((nxt, True), math.inf):
                    best[(nxt, True)] = total
                    back[(nxt, True)] = (e, moved)
                    heapq.heappush(heap, (total, nxt, True))
        if not found:
            return None
        ways, key = [goal_edge], (goal_edge, True)
        while True:
            prev = back[key]
            ways.append(prev[0])
            if not prev[1]:
                break
            key = prev
        ways.reverse()
        return ways

    # -- decisions ------------------------------------------------------------------------------------------------
    def _arrived(self, car, edge):
        for e in list(self.sent_of.get(car, ())):
            if e == edge:
                self.sent[e].discard(car)
                self.sent_of[car].discard(e)

    def _forget(self, car):
        for e in self.sent_of.pop(car, ()):
            self.sent[e].discard(car)

    def _decide(self, states, t):
        s, c, r = self.s, self.counts, self.roads
        for car in sorted(self.hive):
            st = states.get(car)
            leg = self.legs.legs.get(car)
            if st is None or leg is None or leg.end_t is not None or st['lane_id'].startswith(':'):
                continue
            edge = st['lane_id'].rsplit('_', 1)[0]
            self._arrived(car, edge)
            if edge not in leg.route or edge not in r.length or t < self.hold.get(car, 0.):
                continue
            rest = list(leg.route[leg.route.index(edge):])
            if rest[-1] != leg.goal.edge or len(rest) < 3:
                continue
            pos = st['lane_position']
            new = self._fastest(edge, pos, leg.goal.edge, leg.goal.pos, car)
            c['looks'] += 1
            if new is None or new == rest:
                continue
            old_s, new_s = self._cost(rest, pos, leg.goal.pos, car), self._cost(new, pos, leg.goal.pos, car)
            if old_s - new_s < max(s['gain_s'], s['gain_share'] * old_s):
                continue
            k = next((i for i, (a, b) in enumerate(zip(rest, new)) if a != b), None)
            if k is None:                      # one is the other's start (a route that passes its goal way twice)
                continue
            ahead = r.length[edge] - pos + sum(r.length[e] for e in rest[1:k])
            if ahead < s['notice_m']:
                c['too_late'] += 1
                continue
            c['would_change'] += 1
            if not self.act:
                self.hold[car] = t + s['hold_s']
                continue
            try:
                self.legs._set_route(car, st['lane_id'], new, leg.tail)
            except Exception:
                c['refused'] += 1
                continue
            leg.route, leg.goal_index = new, len(new) - 1
            leg.counters['route_changes'] = leg.counters.get('route_changes', 0) + 1
            self.hold[car] = t + s['hold_s']
            self._forget(car)
            for e in new[k:]:
                if e in self.narrowing and e not in rest:
                    self.sent[e].add(car)
                    self.sent_of[car].add(e)
            c['changes'] += 1
            c['saved_s_expected'] += int(old_s - new_s)
            c[f'off {rest[k]} onto {new[k]}'] += 1

    def tick(self):
        if self.steps % self.every == 0:
            states = self.env.states
            self._observe(states)
            self._decide(states, self.steps * DT)
        self.steps += 1

    def release(self):
        self.sent.clear()
        self.sent_of.clear()


class RerouteSolo(RerouteSilent):
    name = 'sumo-reroute-probe-solo'
    act = True


class RerouteSplit(RerouteSilent):
    name = 'sumo-reroute-probe-split'
    act = True
    coordinated = True


class RerouteNavApp(RerouteSolo):
    """The control for "is this the hivemind link or ordinary navigation?": EVERY car, human cars included, reroutes
    alone on travel times measured from every car, as a navigation app does, on slower data (`mean_s` 120 s). No car
    knows what the others chose. If this does as well as `RerouteSplit`, the gain is routing, not the hivemind."""
    name = 'sumo-reroute-probe-navapp'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(mean_s=120.), **(settings or {})))
        self.hive = self.seen = frozenset(getattr(legs, 'all_cars', legs.hive))


class RerouteAppAV(RerouteSolo):
    """The same navigation app, used by the automated cars only (the user, December 12, 2026: humans "would just be
    commiting their same daily route without a map"). Travel times come from every car, on the app's slower data;
    only the treated cars change route. No hivemind: the rerouting control when humans keep their routes."""
    name = 'sumo-reroute-probe-app-av'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(mean_s=120.), **(settings or {})))
        self.seen = frozenset(getattr(legs, 'all_cars', legs.hive))
