"""Safety and comfort of every car in a share-sweep cell: collisions, hard braking and jerk, hivemind and regular.

The sandbox's own car log (traffic/live_carlog.py) counts these for policy cars only. A cooperation layer can also
make SUMO's regular cars brake (a hivemind car slowing in front of them), so this counts every car on the road with
the same thresholds as the car log: hard braking at or below -4.5 m/s^2, jerk above 10 m/s^3 (both from SUMO's
reported acceleration, 0.1 s steps). Collisions are SUMO's colliding-vehicle list, read each step, with the car ids
kept so a collision can be traced.

Rates are per 1,000 car-steps (100 car-seconds), so arms with different numbers of cars compare.

Fuel and CO2 (December 11, 2026): SUMO's own emission model for every car, the same model for both groups (the
scene's vehicle types set no emission class, so it is SUMO's default, HBEFA3/PC_G_EU4). Read each step
(getFuelConsumption, getCO2Emission: mg/s since SUMO 1.14) and divided by distance driven. Also firm braking at or
below -3 m/s^2, the braking stop-and-go waves are made of (-4.5 is the policy cars' hardest, so the hard-brake count
sees emergency stops only).
"""
from __future__ import annotations

HARD_BRAKE = -4.5
FIRM_BRAKE = -3.
PETROL_G_PER_L = 745.
JERK_LIMIT = 10.
DT = .1


class FleetSafety:
    def __init__(self, conn, treated, fuel_from_s=0.):
        self.conn, self.treated = conn, frozenset(treated)
        self.fuel_from_s = float(fuel_from_s)               # fuel, CO2 and distance only from this time (warm-up out)
        self.fuel = hasattr(conn.vehicle, 'getFuelConsumption')   # a test double without emissions counts none
        self.last = {}
        self.count = {k: dict(car_steps=0, hard_brakes=0, jerk_over_10=0, cars_hard_braking=set(), firm_brakes=0,
                              fuel_mg=0., co2_mg=0., distance_m=0.)
                      for k in ('hivemind', 'regular')}
        self.collisions = []          # (t, sorted ids)
        self.peak_decel = {'hivemind': 0., 'regular': 0.}

    def tick(self, t):
        v = self.conn.vehicle
        ids = v.getIDList()
        seen = set()
        for car in ids:
            kind = 'hivemind' if car in self.treated else 'regular'
            a = float(v.getAcceleration(car))
            c = self.count[kind]
            c['car_steps'] += 1
            if self.fuel and t >= self.fuel_from_s - 1e-9:
                c['fuel_mg'] += float(v.getFuelConsumption(car)) * DT
                c['co2_mg'] += float(v.getCO2Emission(car)) * DT
                c['distance_m'] += float(v.getSpeed(car)) * DT
            if a <= FIRM_BRAKE + 1e-6:
                c['firm_brakes'] += 1
            if a <= HARD_BRAKE + 1e-6:
                c['hard_brakes'] += 1
                c['cars_hard_braking'].add(car)
            if a < self.peak_decel[kind]:
                self.peak_decel[kind] = a
            prev = self.last.get(car)
            if prev is not None and abs(a - prev) / DT > JERK_LIMIT:
                c['jerk_over_10'] += 1
            self.last[car] = a
            seen.add(car)
        for car in set(self.last) - seen:
            del self.last[car]
        hit = self.conn.simulation.getCollidingVehiclesIDList()
        if hit:
            self.collisions.append((round(float(t), 1), sorted(hit)))

    def summary(self):
        out = dict(fuel_from_s=self.fuel_from_s, collisions=len(self.collisions), collision_events=[dict(t=t, cars=c) for t, c in self.collisions[:20]])
        for kind, c in self.count.items():
            n = max(c['car_steps'], 1)
            out[kind] = dict(car_steps=c['car_steps'], hard_brakes=c['hard_brakes'], jerk_over_10=c['jerk_over_10'],
                             cars_hard_braking=len(c['cars_hard_braking']),
                             hard_brakes_per_1k=round(1000. * c['hard_brakes'] / n, 3),
                             jerk_over_10_per_1k=round(1000. * c['jerk_over_10'] / n, 3),
                             peak_decel_m_s2=round(self.peak_decel[kind], 2),
                             firm_brakes=c['firm_brakes'], firm_brakes_per_1k=round(1000. * c['firm_brakes'] / n, 3),
                             distance_km=round(c['distance_m'] / 1000., 3), fuel_g=round(c['fuel_mg'] / 1000., 1),
                             fuel_l_per_100km=(round(c['fuel_mg'] / 1000. / PETROL_G_PER_L / (c['distance_m'] / 1e5), 3)
                                               if c['distance_m'] > 0 else None),
                             co2_g_per_km=(round(c['co2_mg'] / 1000. / (c['distance_m'] / 1000.), 1)
                                           if c['distance_m'] > 0 else None))
        return out
