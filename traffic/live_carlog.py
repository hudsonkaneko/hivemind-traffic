"""Per-car log of the live scene: every policy car, every 0.1 s decision, for analysis.

The user, December 4, 2026: "log every polcy vehicles speed, acceleration, jerk, and any relevant stats for analysis
to be used in this run."

One gzip'd JSON line per car per decision in `<scene>/policy-cars.jsonl.gz`, and a running summary in
`<scene>/policy-cars-summary.json` (rewritten every `SUMMARY_EVERY` decisions and at close). Fields:

- t, car, edge, lane, pos_m (along the lane), x, y, z: where it is (SUMO's front bumper, model metres);
- speed_m_s; accel_m_s2 (realized this step); jerk_m_s3 (change of realized acceleration over the step);
- requested_m_s2 (the driver's), applied_m_s2 (after the environment's guard), ceiling_m_s2 (the guard's limit);
- override (the guard changed the command), override_causes, and safety_override (an override with any cause
  other than the comfort rate limit, as `environments/highway_flow_rl_v05_env.py` separates them);
- lane_request, lane_rejected, lane_change (observed);
- leader, gap_m (bumper to bumper), leader_speed_m_s, headway_s (gap / own speed), ttc_s (gap / closing speed,
  only when closing);
- stopped (speed < 0.5 m/s), stopped_free (stopped with no car within `FREE_M` ahead in its lane);
- motion: 'sumo' (moved by SUMO) or 'physx' (a PhysX car of traffic/live_physics.py drove it that step); the
  log's `motion` may be a function of the car.

The summary counts car-steps, overrides (share), stops, free-road stops, hard braking (<= -4.5 m/s^2), jerk
beyond 10 m/s^3, and the 1st/50th/99th percentile of speed, |acceleration| and |jerk|.

A scene that runs without end (traffic/la_sandbox) bounds the log: `keep_samples` keeps the percentiles to the most
recent values (between that many and twice that many per series), `lines` stops the per-car lines after that many
(the counts go on, and the summary says how many lines were written), `summary_every` rewrites the summary less
often (it sorts every kept value). The defaults keep everything, as before.
"""
from __future__ import annotations

import gzip
import json
import math
from pathlib import Path

FREE_M = 50.
STOP_M_S = .5
HARD_BRAKE = -4.5
JERK_LIMIT = 10.
SUMMARY_EVERY = 500


class CarLog:
    def __init__(self, directory, motion='sumo', *, summary_every=SUMMARY_EVERY, keep_samples=None, lines=None):
        self.summary_every, self.keep_samples, self.lines, self.written = summary_every, keep_samples, lines, 0
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.file = gzip.open(self.directory / 'policy-cars.jsonl.gz', 'at', encoding='utf-8')
        self.motion = motion
        self.last_accel = {}
        self.count = dict(car_steps=0, overrides=0, safety_overrides=0, stopped=0, stopped_free=0, hard_brakes=0, jerk_over_10=0,
                          lane_rejected=0)
        self.causes = {}
        self.samples = dict(speed=[], accel=[], jerk=[])
        self.free_events = []
        self.motions = {}          # car-steps per motion ('sumo' or 'physx')

    def record(self, t, conn, infos, agents):
        """After one environment step: `infos` is env.step's info per car, `agents` the cars that decided."""
        v = conn.vehicle
        present = set(v.getIDList())
        for car in agents:
            if car not in present:
                self.last_accel.pop(car, None)
                continue
            info = infos.get(car, {}) if isinstance(infos, dict) else {}
            speed = float(v.getSpeed(car))
            accel = float(info.get('realized_acceleration', v.getAcceleration(car)))
            prev = self.last_accel.get(car)
            jerk = None if prev is None else (accel - prev) / .1
            self.last_accel[car] = accel
            x, y, z = v.getPosition3D(car)
            lead = v.getLeader(car, 250.)
            gap = lead_speed = headway = ttc = None
            if lead:
                gap = float(lead[1]) + float(v.getMinGap(car))
                lead_speed = float(v.getSpeed(lead[0]))
                headway = gap / speed if speed > .1 else None
                ttc = gap / (speed - lead_speed) if speed - lead_speed > .1 else None
            stopped = speed < STOP_M_S
            free = stopped and (lead is None or gap is None or gap > FREE_M)
            causes = list(info.get('override_causes') or [])
            safety = bool(info.get('override')) and any(c != 'comfort_rate_limit' for c in causes)
            row = dict(t=round(float(t), 2), car=car, edge=v.getRoadID(car), lane=v.getLaneID(car),
                       pos_m=round(float(v.getLanePosition(car)), 2), x=round(x, 2), y=round(y, 2), z=round(z, 2),
                       speed_m_s=round(speed, 3), accel_m_s2=round(accel, 3),
                       jerk_m_s3=None if jerk is None else round(jerk, 3),
                       requested_m_s2=_r(info.get('requested_acceleration')),
                       applied_m_s2=_r(info.get('applied_acceleration')),
                       ceiling_m_s2=_r(info.get('feasible_acceleration_ceiling')),
                       override=bool(info.get('override')), override_causes=causes,
                       safety_override=safety,
                       lane_request=info.get('lane_request'), lane_rejected=bool(info.get('lane_rejected')),
                       lane_change=bool(info.get('lane_change_observed')),
                       leader=lead[0] if lead else None, gap_m=_r(gap), leader_speed_m_s=_r(lead_speed),
                       headway_s=_r(headway), ttc_s=_r(ttc), stopped=stopped, stopped_free=free,
                       motion=self.motion(car) if callable(self.motion) else self.motion)
            if self.lines is None or self.written < self.lines:
                self.file.write(json.dumps(row) + '\n')
                self.written += 1
            self.motions[row['motion']] = self.motions.get(row['motion'], 0) + 1
            c = self.count
            c['car_steps'] += 1
            c['overrides'] += row['override']
            c['safety_overrides'] += safety
            c['stopped'] += stopped
            c['stopped_free'] += free
            c['hard_brakes'] += accel <= HARD_BRAKE + 1e-6
            c['lane_rejected'] += row['lane_rejected']
            if jerk is not None:
                c['jerk_over_10'] += abs(jerk) > JERK_LIMIT
                self.samples['jerk'].append(abs(jerk))
            for cause in causes:
                self.causes[cause] = self.causes.get(cause, 0) + 1
            self.samples['speed'].append(speed)
            self.samples['accel'].append(abs(accel))
            if free and len(self.free_events) < 200:
                self.free_events.append(dict(t=row['t'], car=car, edge=row['edge'], pos_m=row['pos_m'],
                                             leader=row['leader'], gap_m=row['gap_m']))
            if c['car_steps'] % self.summary_every == 0:
                self.write_summary()
        if self.keep_samples:
            for values in self.samples.values():
                if len(values) >= 2 * self.keep_samples:
                    del values[:-self.keep_samples]

    def summary(self):
        c = dict(self.count)
        n = max(c['car_steps'], 1)
        out = dict(motion=self.motion if isinstance(self.motion, str) else 'per car', motions=dict(self.motions), **c, override_share=round(c['overrides'] / n, 5),
                   safety_override_share=round(c['safety_overrides'] / n, 5),
                   stopped_share=round(c['stopped'] / n, 5), stopped_free_share=round(c['stopped_free'] / n, 5),
                   override_causes=dict(sorted(self.causes.items(), key=lambda kv: -kv[1])),
                   first_free_stops=self.free_events[:50], lines_written=self.written)
        for name, values in self.samples.items():
            if values:
                s = sorted(values)
                out[f'{name}_p01_p50_p99'] = [round(s[int(q * (len(s) - 1))], 3) for q in (.01, .5, .99)]
        return out

    def write_summary(self):
        self.file.flush()
        (self.directory / 'policy-cars-summary.json').write_text(json.dumps(self.summary(), indent=1),
                                                                 encoding='utf-8')

    def close(self):
        self.write_summary()
        self.file.close()


def _r(value, digits=3):
    if value is None:
        return None
    value = float(value)
    return round(value, digits) if math.isfinite(value) else None
