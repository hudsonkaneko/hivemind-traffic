"""Per-car comfort, fuel and collisions for one run on the SUMO base, kept by place (slot), December 11, 2026.

The coordinator's task for the thread "Port sweep scoring to the SUMO build": log braking, jerk, fuel on matched
trips, travel time and collisions for every arm of experiments/sumo_sweep.py. This is the fuel thread's method
(its note fuel-matched-v01.md and script matched_fuel_run.py, on the closed PR 117, never merged) and traffic/sweep_safety.FleetSafety
in one pass, per car instead of per fleet, so the same place can be compared between two runs of a seed.

Every car is read after every step (SUMO's own figures; nothing is commanded, so a run drives the same with or
without this):

- **Window** figures, from `measure_from_s` to the end of the run: car-steps, metres, fuel (SUMO's
  vehicle.getFuelConsumption, mg/s, the same emission class for every car), speed, acceleration work
  (sum of max(a, 0) x v x dt, m^2/s^2: how much speeding up the car does) and braking work, hard-brake steps at BOTH
  thresholds in use (-3.0 m/s^2: documentation/sumo-base-plan-v01; -4.5 m/s^2: the release and FleetSafety), steps
  with jerk above 10 m/s^3 (the change of SUMO's reported acceleration over one 0.1 s step), peak deceleration and
  standing steps (under 0.1 m/s).
- **Leg** figures, for every goal leg of every car, the whole run (the user, December 11: "the cars should be
  receiving a new goal point once they reach their destination. and this hsoul dbe running while all the other cars
  also have it running"): from the leg's start to its end (`leg_start`, `leg_end`, called by the goal-leg listener),
  seconds, metres, fuel, the hard-brake and jerk counts and the peak deceleration. Every arm of a seed gives a place
  the same goal sequence, and leg k starts where leg k-1 ended, so leg k of a place finished in two arms is the same
  trip: this is fuel and travel time on matched trips. Written by `write_legs` as leg_ledger.csv, joined with the
  goal-leg log's own row of the leg (travel time, free-flow time, delay, whether it counts after the warm-up).
- **Trip** figures: the same from t = 0 to the end of the car's first `legs` goals (`trip_done(car)`), the trip the
  window burden J is about. A trip not finished by the end of the run keeps `trip_done` 0 and runs to the end.

Collisions are SUMO's own list (simulation.getCollisions: collider, victim, type, lane, position, speeds), read each
step.

`summary()` gives fleet totals in the shape of FleetSafety.summary() (hivemind / regular), so cells of this runner
and of experiments/share_sweep.py read alike. `write(out)` writes car_ledger.csv, one row per place.
"""
from __future__ import annotations

import csv
from pathlib import Path

SCHEMA = 'car_ledger_v01'
DT = .1
HARD_BRAKES = (-3.0, -4.5)          # m/s^2: both thresholds in use, reported side by side
JERK_LIMIT = 10.                    # m/s^3
STANDING = .1                       # m/s
PETROL_G_PER_L = 742.               # SUMO's HBEFA petrol figure is in mg; fuel-matched-v01.md (PR 117)

# one list per car: indices
(STEPS, M, FUEL, V, A2, POS, NEG, HB30, HB45, JERK, PEAK, STAND,
 T_STEPS, T_M, T_FUEL, T_HB30, T_HB45, T_JERK, T_POS, T_DONE, L_PEAK) = range(21)
CUM = slice(T_STEPS, T_POS + 1)     # running totals from t = 0: a leg or a trip is the difference of two readings
LEG_FIELDS = ('slot', 'car', 'treated', 'leg', 'status', 'counted', 'excluded_by', 'start_t', 'end_t', 'travel_s',
              'freeflow_s', 'delay_s', 'tti', 'route_m', 'distance_m', 'fuel_mg', 'l_per_100km', 'hard_brakes_3',
              'hard_brakes_4_5', 'jerk_over_10', 'accel_work_m2_s2', 'peak_decel_m_s2', 'missed_splits', 'reroutes',
              'lane_changes', 'first_split_notice_m', 'first_split_lanes', 'goal_edge', 'goal_pos')
FIELDS = ('slot', 'car', 'treated', 'steps', 'distance_m', 'fuel_mg', 'mean_speed_m_s', 'rms_accel_m_s2',
          'accel_work_m2_s2', 'brake_work_m2_s2', 'hard_brakes_3', 'hard_brakes_4_5', 'jerk_over_10',
          'peak_decel_m_s2', 'standing_steps', 'l_per_100km',
          'trip_done', 'trip_s', 'trip_m', 'trip_fuel_mg', 'trip_hard_brakes_3', 'trip_hard_brakes_4_5',
          'trip_jerk_over_10', 'trip_accel_work_m2_s2', 'trip_l_per_100km')


def litres_per_100km(fuel_mg, metres):
    return fuel_mg / 1000. / PETROL_G_PER_L / (metres / 1000.) * 100. if metres > 0 else None


class CarLedger:
    """`slot_of`: vehicle id -> place; `treated`: vehicle ids of the arm's hivemind cars. `tick(t)` after every
    step, `trip_done(car)` when its trip ends, `write(out)` and `summary()` at the end."""

    def __init__(self, conn, slot_of, treated, measure_from_s=60.):
        self.v, self.sim = conn.vehicle, conn.simulation
        self.slot_of, self.treated = dict(slot_of), frozenset(treated)
        self.measure_from_s = float(measure_from_s)
        self.rows = {}                 # car -> list (indices above)
        self.last_a = {}
        self.trip = {}                 # car -> the running totals when its trip ended
        self._leg = {}                 # car -> (leg number, the running totals when it started)
        self.leg_rows = {}             # (car, leg) -> what the car did on it
        self.collisions = []           # dicts: t, collider, victim, type, lane, pos, speeds
        self._colliding = []           # (t, sorted ids): SUMO's colliding-vehicle list, as FleetSafety keeps it

    def _row(self, car):
        row = self.rows.get(car)
        if row is None:
            row = self.rows[car] = [0, 0., 0., 0., 0., 0., 0., 0, 0, 0, 0., 0, 0, 0., 0., 0, 0, 0, 0., 0, 0.]
        return row

    def trip_done(self, car):
        row = self.rows.get(car)
        if row is not None and not row[T_DONE]:
            row[T_DONE] = 1
            self.trip[car] = tuple(row[CUM])

    def leg_start(self, car, k):
        row = self._row(car)
        row[L_PEAK] = 0.
        self._leg[car] = (k, tuple(row[CUM]))

    def leg_end(self, car, k):
        """The car's figures between the start and the end of leg `k` (an unfinished leg ends with the run)."""
        open_ = self._leg.get(car)
        row = self.rows.get(car)
        if open_ is None or open_[0] != k or row is None:
            return
        d = [b - a for a, b in zip(open_[1], row[CUM])]
        lit = litres_per_100km(d[2], d[1])
        self.leg_rows[(car, k)] = dict(
            fuel_mg=round(d[2], 2), l_per_100km='' if lit is None else round(lit, 4), hard_brakes_3=int(d[3]),
            hard_brakes_4_5=int(d[4]), jerk_over_10=int(d[5]), accel_work_m2_s2=round(d[6], 2),
            peak_decel_m_s2=round(row[L_PEAK], 3))
        del self._leg[car]

    def tick(self, t):
        v, rows, last = self.v, self.rows, self.last_a
        speed, accel, fuel = v.getSpeed, v.getAcceleration, v.getFuelConsumption
        window = t + 1e-9 >= self.measure_from_s
        for car in v.getIDList():
            row = rows.get(car)
            if row is None:
                row = self._row(car)
            sp, a = speed(car), accel(car)
            f = fuel(car) * DT
            prev = last.get(car)
            jerk = prev is not None and abs(a - prev) / DT > JERK_LIMIT
            last[car] = a
            h30, h45 = a <= -3.0 + 1e-6, a <= -4.5 + 1e-6
            if window:
                row[STEPS] += 1
                row[M] += sp * DT
                row[FUEL] += f
                row[V] += sp
                row[A2] += a * a
                if a > 0.:
                    row[POS] += a * sp * DT
                else:
                    row[NEG] -= a * sp * DT
                row[HB30] += h30
                row[HB45] += h45
                row[JERK] += jerk
                if a < row[PEAK]:
                    row[PEAK] = a
                row[STAND] += sp < STANDING
            row[T_STEPS] += 1
            row[T_M] += sp * DT
            row[T_FUEL] += f
            row[T_HB30] += h30
            row[T_HB45] += h45
            row[T_JERK] += jerk
            if a > 0.:
                row[T_POS] += a * sp * DT
            if a < row[L_PEAK]:
                row[L_PEAK] = a
        hit = self.sim.getCollidingVehiclesIDList()
        if hit:
            self._colliding.append((round(float(t), 1), sorted(hit)))
            try:
                for c in self.sim.getCollisions():
                    self.collisions.append(dict(t=round(float(t), 1), collider=c.collider, victim=c.victim,
                                                type=c.type, lane=c.lane, pos=round(c.pos, 1),
                                                collider_speed=round(c.colliderSpeed, 2),
                                                victim_speed=round(c.victimSpeed, 2)))
            except Exception:           # an older SUMO without getCollisions: the id list above still counts it
                pass

    # -- the end ------------------------------------------------------------------------------------------------
    def table(self):
        out = []
        for car, r in self.rows.items():
            n = max(r[STEPS], 1)
            tr = self.trip.get(car) or tuple(r[CUM])          # steps, m, fuel, hb3, hb4.5, jerk, accel work
            lit, trip_lit = litres_per_100km(r[FUEL], r[M]), litres_per_100km(tr[2], tr[1])
            out.append(dict(
                slot=self.slot_of.get(car, ''), car=car, treated=int(car in self.treated), steps=r[STEPS],
                distance_m=round(r[M], 2), fuel_mg=round(r[FUEL], 2), mean_speed_m_s=round(r[V] / n, 3),
                rms_accel_m_s2=round((r[A2] / n) ** .5, 4), accel_work_m2_s2=round(r[POS], 2),
                brake_work_m2_s2=round(r[NEG], 2), hard_brakes_3=int(r[HB30]), hard_brakes_4_5=int(r[HB45]),
                jerk_over_10=int(r[JERK]), peak_decel_m_s2=round(r[PEAK], 3), standing_steps=int(r[STAND]),
                l_per_100km='' if lit is None else round(lit, 4),
                trip_done=int(r[T_DONE]), trip_s=round(tr[0] * DT, 1), trip_m=round(tr[1], 2),
                trip_fuel_mg=round(tr[2], 2), trip_hard_brakes_3=int(tr[3]),
                trip_hard_brakes_4_5=int(tr[4]), trip_jerk_over_10=int(tr[5]),
                trip_accel_work_m2_s2=round(tr[6], 2), trip_l_per_100km='' if trip_lit is None else round(trip_lit, 4)))

        def order(row):
            tail = row['slot'].rsplit('_', 1)[-1]
            return (0, int(tail), '') if tail.isdigit() else (1, 0, row['car'])
        out.sort(key=order)
        return out

    def write(self, out):
        rows = self.table()
        with open(Path(out) / 'car_ledger.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, FIELDS)
            w.writeheader()
            w.writerows(rows)
        return rows

    def write_legs(self, out, leg_log):
        """leg_ledger.csv: one row per goal leg of every car. `leg_log` is the goal-leg log's rows (legs.csv of
        traffic/goal_legs.py, read back): its travel time, free-flow time, delay and `counted` (the leg started
        after the warm-up and early enough to finish at 3 times its free-flow time before the end) are kept, and
        the car's fuel and comfort on the leg are put beside them."""
        rows = []
        for g in leg_log:
            mine = self.leg_rows.get((g['car'], int(g['leg'])), {})
            rows.append(dict(
                slot=self.slot_of.get(g['car'], ''), car=g['car'], treated=int(g['car'] in self.treated),
                **{k: g.get(k, '') for k in ('leg', 'status', 'counted', 'excluded_by', 'start_t', 'end_t',
                                              'travel_s', 'freeflow_s', 'delay_s', 'tti', 'route_m', 'distance_m',
                                              'missed_splits', 'reroutes', 'lane_changes', 'first_split_notice_m',
                                              'first_split_lanes', 'goal_edge', 'goal_pos')},
                **{k: mine.get(k, '') for k in ('fuel_mg', 'l_per_100km', 'hard_brakes_3', 'hard_brakes_4_5',
                                                 'jerk_over_10', 'accel_work_m2_s2', 'peak_decel_m_s2')}))

        def order(row):
            tail = row['slot'].rsplit('_', 1)[-1]
            return (int(tail) if tail.isdigit() else 10 ** 9, row['car'], int(row['leg']))
        rows.sort(key=order)
        with open(Path(out) / 'leg_ledger.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, LEG_FIELDS)
            w.writeheader()
            w.writerows(rows)
        return rows

    def summary(self, rows=None):
        rows = self.table() if rows is None else rows
        out = dict(schema=SCHEMA, measure_from_s=self.measure_from_s, hard_brake_thresholds_m_s2=list(HARD_BRAKES),
                   jerk_limit_m_s3=JERK_LIMIT, collisions=len(self._colliding),
                   collision_events=[dict(t=t, cars=c) for t, c in self._colliding[:50]],
                   collision_details=self.collisions[:50])
        for kind, want in (('hivemind', 1), ('regular', 0), ('all', None)):
            out[kind] = fleet(r for r in rows if want is None or r['treated'] == want)
        return out


def fleet(rows):
    """Totals of car_ledger.csv rows (dicts as written or as read back by csv.DictReader)."""
    rows = list(rows)
    f = lambda k: sum(float(r[k]) for r in rows)
    steps, m, fuel_mg = f('steps'), f('distance_m'), f('fuel_mg')
    n = max(steps, 1.)
    lit = litres_per_100km(fuel_mg, m)
    done = [r for r in rows if int(r['trip_done'])]
    trip_lit = litres_per_100km(sum(float(r['trip_fuel_mg']) for r in done), sum(float(r['trip_m']) for r in done))
    return dict(
        cars=len(rows), car_steps=int(steps), km=round(m / 1000., 2),
        mean_speed_m_s=round(sum(float(r['mean_speed_m_s']) * float(r['steps']) for r in rows) / n, 3),
        l_per_100km=None if lit is None else round(lit, 4),
        accel_work_per_km=round(f('accel_work_m2_s2') / (m / 1000.), 2) if m > 0 else None,
        brake_work_per_km=round(f('brake_work_m2_s2') / (m / 1000.), 2) if m > 0 else None,
        hard_brakes_3=int(f('hard_brakes_3')), hard_brakes_4_5=int(f('hard_brakes_4_5')),
        jerk_over_10=int(f('jerk_over_10')),
        hard_brakes_3_per_1k=round(1000. * f('hard_brakes_3') / n, 3),
        hard_brakes_4_5_per_1k=round(1000. * f('hard_brakes_4_5') / n, 3),
        # FleetSafety's names, at its threshold (-4.5), so share_sweep's and this runner's cells read alike
        hard_brakes=int(f('hard_brakes_4_5')), hard_brakes_per_1k=round(1000. * f('hard_brakes_4_5') / n, 3),
        jerk_over_10_per_1k=round(1000. * f('jerk_over_10') / n, 3),
        cars_hard_braking=sum(float(r['hard_brakes_4_5']) > 0 for r in rows),
        peak_decel_m_s2=round(min((float(r['peak_decel_m_s2']) for r in rows), default=0.), 2),
        standing_share=round(f('standing_steps') / n, 5),
        trips_done=len(done), trip_s_mean=round(sum(float(r['trip_s']) for r in done) / len(done), 2) if done else None,
        trip_l_per_100km=None if trip_lit is None else round(trip_lit, 4))


def matched(base_rows, run_rows, slots=None, trips=False):
    """The same places in two runs of a seed (the fuel thread's comparison): `base_rows` and `run_rows` are
    car_ledger.csv rows, `slots` the places to compare (e.g. the run's treated places; None: every place in both).
    With `trips`, only places whose trip finished in BOTH runs, on the trip figures (same start, same goal).
    Returns (base totals, run totals, places compared)."""
    b = {r['slot']: r for r in base_rows}
    r_ = {r['slot']: r for r in run_rows}
    keep = [s for s in (b if slots is None else slots) if s in b and s in r_]
    if trips:
        keep = [s for s in keep if int(b[s]['trip_done']) and int(r_[s]['trip_done'])]

        def tot(rows):
            m, fuel_mg = sum(float(x['trip_m']) for x in rows), sum(float(x['trip_fuel_mg']) for x in rows)
            n = max(len(rows), 1)
            steps = max(sum(float(x['trip_s']) for x in rows) / DT, 1.)
            lit = litres_per_100km(fuel_mg, m)
            return dict(trips=len(rows), trip_s_mean=round(sum(float(x['trip_s']) for x in rows) / n, 2),
                        km=round(m / 1000., 2), fuel_g=round(fuel_mg / 1000., 1),
                        l_per_100km=None if lit is None else round(lit, 4),
                        hard_brakes_3_per_1k=round(1000. * sum(float(x['trip_hard_brakes_3']) for x in rows) / steps, 3),
                        hard_brakes_4_5_per_1k=round(1000. * sum(float(x['trip_hard_brakes_4_5']) for x in rows) / steps, 3),
                        jerk_over_10_per_1k=round(1000. * sum(float(x['trip_jerk_over_10']) for x in rows) / steps, 3))
        return tot([b[s] for s in keep]), tot([r_[s] for s in keep]), len(keep)
    return fleet(b[s] for s in keep), fleet(r_[s] for s in keep), len(keep)


def leg_score(rows):
    """Totals of leg_ledger.csv rows over the legs that count and arrived (the travel-time score after the warm-up)."""
    rows = [r for r in rows if int(r['counted']) and r['status'] == 'arrived' and r['fuel_mg'] not in ('', None)]
    n = len(rows)
    if not n:
        return dict(legs=0)
    f = lambda k: sum(float(r[k]) for r in rows)
    secs, m = f('travel_s'), f('distance_m')
    lit = litres_per_100km(f('fuel_mg'), m)
    steps = max(secs / DT, 1.)
    return dict(legs=n, travel_s_mean=round(secs / n, 2), delay_s_mean=round(f('delay_s') / n, 2),
                tti_mean=round(f('tti') / n, 4), delay_s_per_km=round(1000. * f('delay_s') / m, 3) if m > 0 else None,
                km=round(m / 1000., 2), fuel_g=round(f('fuel_mg') / 1000., 1),
                l_per_100km=None if lit is None else round(lit, 4),
                hard_brakes_3_per_1k=round(1000. * f('hard_brakes_3') / steps, 3),
                hard_brakes_4_5_per_1k=round(1000. * f('hard_brakes_4_5') / steps, 3),
                jerk_over_10_per_1k=round(1000. * f('jerk_over_10') / steps, 3),
                peak_decel_m_s2=round(min(float(r['peak_decel_m_s2']) for r in rows), 2),
                missed_splits=int(f('missed_splits')))


def matched_legs(base_rows, run_rows, slots=None):
    """The same legs in two runs of a seed: leg k of a place, counted and arrived in BOTH runs. Returns
    (base score, run score, legs compared). A run that drives faster reaches later legs, so the legs of two runs
    are not the same set; only the common ones are compared."""
    ok = lambda r: int(r['counted']) and r['status'] == 'arrived'
    b = {(r['slot'], r['leg']): r for r in base_rows if ok(r)}
    r_ = {(r['slot'], r['leg']): r for r in run_rows if ok(r)}
    keep = [k for k in b if k in r_ and (slots is None or k[0] in slots)]
    return leg_score(b[k] for k in keep), leg_score(r_[k] for k in keep), len(keep)
