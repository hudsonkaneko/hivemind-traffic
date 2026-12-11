"""Safety and comfort of every car in a share-sweep cell: collisions, hard braking and jerk, hivemind and regular.

The sandbox's own car log (traffic/live_carlog.py) counts these for policy cars only. A cooperation layer can also
make SUMO's regular cars brake (a hivemind car slowing in front of them), so this counts every car on the road with
the same thresholds as the car log: hard braking at or below -4.5 m/s^2, jerk above 10 m/s^3 (both from SUMO's
reported acceleration, 0.1 s steps). Collisions are SUMO's colliding-vehicle list, read each step, with the car ids
kept so a collision can be traced.

Rates are per 1,000 car-steps (100 car-seconds), so arms with different numbers of cars compare.
"""
from __future__ import annotations

STAND_SPEED = .1          # m/s: a car slower than this is standing
LONG_STAND_S = 60.        # a car standing this long without a break is reported (a jam or a deadlock)
HARD_BRAKE = -4.5
JERK_LIMIT = 10.
DT = .1


class FleetSafety:
    def __init__(self, conn, treated):
        self.conn, self.treated = conn, frozenset(treated)
        self.last = {}
        self.count = {k: dict(car_steps=0, hard_brakes=0, jerk_over_10=0, cars_hard_braking=set())
                      for k in ('hivemind', 'regular')}
        self.collisions = []          # (t, sorted ids)
        self.peak_decel = {'hivemind': 0., 'regular': 0.}
        self.standing = {}            # car -> seconds standing without a break
        self.longest = {'hivemind': 0., 'regular': 0.}
        self.long_standers = {'hivemind': set(), 'regular': set()}

    def tick(self, t):
        v = self.conn.vehicle
        ids = v.getIDList()
        seen = set()
        for car in ids:
            kind = 'hivemind' if car in self.treated else 'regular'
            a = float(v.getAcceleration(car))
            c = self.count[kind]
            c['car_steps'] += 1
            if a <= HARD_BRAKE + 1e-6:
                c['hard_brakes'] += 1
                c['cars_hard_braking'].add(car)
            if a < self.peak_decel[kind]:
                self.peak_decel[kind] = a
            prev = self.last.get(car)
            if prev is not None and abs(a - prev) / DT > JERK_LIMIT:
                c['jerk_over_10'] += 1
            self.last[car] = a
            stood = self.standing.get(car, 0.) + DT if float(v.getSpeed(car)) < STAND_SPEED else 0.
            self.standing[car] = stood
            if stood > self.longest[kind]:
                self.longest[kind] = stood
            if stood >= LONG_STAND_S:
                self.long_standers[kind].add(car)
            seen.add(car)
        for car in set(self.last) - seen:
            del self.last[car]
            self.standing.pop(car, None)
        hit = self.conn.simulation.getCollidingVehiclesIDList()
        if hit:
            self.collisions.append((round(float(t), 1), sorted(hit)))

    def summary(self):
        out = dict(collisions=len(self.collisions), collision_events=[dict(t=t, cars=c) for t, c in self.collisions[:20]])
        for kind, c in self.count.items():
            n = max(c['car_steps'], 1)
            out[kind] = dict(car_steps=c['car_steps'], hard_brakes=c['hard_brakes'], jerk_over_10=c['jerk_over_10'],
                             cars_hard_braking=len(c['cars_hard_braking']),
                             hard_brakes_per_1k=round(1000. * c['hard_brakes'] / n, 3),
                             jerk_over_10_per_1k=round(1000. * c['jerk_over_10'] / n, 3),
                             peak_decel_m_s2=round(self.peak_decel[kind], 2),
                             longest_stand_s=round(self.longest[kind], 1),
                             cars_standing_over_60s=len(self.long_standers[kind]))
        return out
