"""Why does a hivemind car brake hard? A probe: changes nothing, sorts every hard-braking step by its cause
(December 12, 2026; the user: "why is hard breaking increase when it should all just be based off the lead driver?").

A hard-braking step is one 0.1 s step in which a hivemind car slows by more than 3 m/s^2. For each, in this order:
  own_lane_change   the car itself changed lane in the last 2 s
  cut_in            its leader is not the one it had 1 s ago, and the new one is closer than the old one was
  gap_opening       its time gap was raised in the last 3 s (leaving the short gap: leader no longer a hivemind car,
                    link down, another layer holding it)
  leader_braked     same leader, and that leader slowed by more than 3 m/s^2 within the last 1.5 s
  harder_than_leader  same hivemind leader, which did not brake hard
  behind_regular    same leader, a regular car that did not brake hard
  no_leader         nobody within 100 m (a lane end, a junction, a speed limit)
Each also counts as `single_step` when the steps before and after were not hard (SUMO's one-step speed cuts).
Stack last: ...+traffic.sumo_brake_probe:BrakeProbe. Counts are in run.json's layer_counts.
"""
from __future__ import annotations

from collections import defaultdict, deque

DT = .1
HARD = 3.


class BrakeProbe:
    name = 'brake-probe-v01'

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.v = env, env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.speed = {}                                   # car -> last speed (every car)
        self.decel = defaultdict(lambda: deque(maxlen=16))   # car -> its last 1.6 s of acceleration
        self.lane = {}                                    # hivemind car -> (lane index, edge), time of its last change
        self.changed = {}
        self.leader = defaultdict(lambda: deque(maxlen=11))  # hivemind car -> (leader, gap) of the last 1 s
        self.tau = {}                                     # hivemind car -> (time gap, time it last rose)
        self.pending = {}                                 # car -> cause of a hard step waiting for the next step
        self.counts = defaultdict(int)
        self.steps = 0

    def tick(self):
        states, t, c = self.env.states, self.steps * DT, self.counts
        self.steps += 1
        accel = {}
        for car, st in states.items():
            v = st['speed']
            if car in self.speed:
                accel[car] = (v - self.speed[car]) / DT
                self.decel[car].append(accel[car])
            self.speed[car] = v
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            edge, _, index = st['lane_id'].rpartition('_')
            old = self.lane.get(car)
            if old is not None and old[1] == edge and old[0] != index:
                self.changed[car] = t
            self.lane[car] = (index, edge)
            a = accel.get(car, 0.)
            hard = a < -HARD
            before = self.pending.pop(car, None)
            if before is not None:                        # was the step before a lone hard step?
                cause, was_hard_before = before
                if not hard and not was_hard_before:
                    c['single_step'] += 1
                    c[f'single_step_{cause}'] += 1
            try:
                lead = self.v.getLeader(car, 100.)
                tau = self.v.getTau(car)
            except Exception:
                continue
            was = self.tau.get(car)
            self.tau[car] = (tau, t if was is not None and tau > was[0] + 1e-9 else (was[1] if was else -1e9))
            history = self.leader[car]
            if hard:
                c['hard_steps'] += 1
                c['hard_steps_short_gap' if tau < 1.4 else 'hard_steps_own_gap'] += 1
                first = history[0] if history else None
                if t - self.changed.get(car, -1e9) <= 2.:
                    cause = 'own_lane_change'
                elif lead and first is not None and first[0] != lead[0] and (first[0] is None or lead[1] < first[1]):
                    cause = 'cut_in'
                    c['cut_in_by_hivemind' if lead[0] in self.hive else 'cut_in_by_regular'] += 1
                elif t - self.tau[car][1] <= 3.:
                    cause = 'gap_opening'
                elif not lead:
                    cause = 'no_leader'
                elif min(self.decel[lead[0]], default=0.) < -HARD:
                    cause = 'leader_braked'
                    c['leader_braked_hivemind' if lead[0] in self.hive else 'leader_braked_regular'] += 1
                elif lead[0] in self.hive:
                    cause = 'harder_than_leader'
                else:
                    cause = 'behind_regular'
                c[cause] += 1
                prev = self.decel[car][-2] if len(self.decel[car]) > 1 else 0.
                self.pending[car] = (cause, prev < -HARD)
            history.append((lead[0], lead[1]) if lead else (None, 1e9))

    def release(self):
        pass
