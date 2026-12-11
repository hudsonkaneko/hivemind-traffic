"""The research atlas's fixed-window burden J for one LA sandbox run, kept beside the goal-leg log.

The atlas (research-atlas.html, RM-1, "Complete burden and signed score"):

    r_i  requested departure, clipped to 0 for cars present at the start
    c_i  completion at the declared destination; infinity when unfinished, removed, or teleported
    b_i(H) = min(c_i, H) - max(r_i, 0)          J_H = sum_i b_i(H)          B_H = sum_i (H - max(r_i, 0))
    D = (J_H(0) - J_H(p)) / N    (seconds per request)      x = (J_H(0) - J_H(p)) / B_H

Here, on the sandbox loop:

- **The cohort** is every car the scene asked to place (`rows`), by its place (`slot`, sandbox_k), never by its
  vehicle id: a car's id is agent_i when the policy drives it and sumo_k otherwise, so ids change with the share,
  places do not. A car SUMO refused to place is still a request: it never enters, so it is outstanding through H
  (state 'waiting'), never dropped.
- **The trip** of a car is its first `legs` goal legs (traffic/goal_legs.py: goals drawn from seed, car place and leg
  only, so the same with every share and arm). Its destination is goal `legs - 1`. Every car is on the road at
  t = 0, so r_i = 0 for every placed car (the atlas's "initial cars contribute residual time only").
- **Accounting** is traffic/trip_accounting.TripLedger's (the atlas: "its logic must be retained"): a trip with a
  teleport is not a completion (removal_reason 'arrival_after_teleport'), a car that leaves the road unannounced is
  'removed'. Observed once a second (an arrival is stamped at the next whole second, at most 1 s late, the same in
  every arm).
- H is the run's window from t = 0 (warm-up included: there is no unobserved history in a scene placed at t = 0).

Written by `close()`: burden.json (J, B, counts, split into completed/waiting/active/removed and by treated vs
not) and trips.csv (one row per request: place, id, treated, state, b_i).
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path

from traffic.trip_accounting import TripLedger, TripRequest

SCHEMA = 'window_burden_v01'
OBSERVE_S = 1.


def cohort_hash(slots):
    return hashlib.sha256('\n'.join(sorted(slots)).encode()).hexdigest()[:16]


class WindowBurden:
    """`rows`: the scene's requested cars (dicts with 'slot' and 'vehicle_id'; `placed` the vehicle ids that were
    placed); `treated`: vehicle ids the arm controls. Listen to GoalLegs ('end' events) with `on_leg`, call
    `tick(t, conn)` after every step, `close(H)` at the end."""

    def __init__(self, rows, placed, treated, legs=1, observe_s=OBSERVE_S, inputs=None, labels=None):
        self.inputs = dict(inputs or {})          # what a pair must share: network, cohort, goals, window, seed...
        self.labels = dict(labels or {})          # arm, share: written on every trip row
        self.entered = {}                         # place -> first time seen on the road
        self.goals = {}                           # place -> the trip's goal (edge, pos), from GoalLegs
        self.slot_of = {r['vehicle_id']: r['slot'] for r in rows}
        self.id_of = {r['slot']: r['vehicle_id'] for r in rows}
        self.placed, self.treated = set(placed), set(treated)
        self.legs, self.observe_s = int(legs), float(observe_s)
        requests = [TripRequest(r['slot'], 0., 'treated' if r['vehicle_id'] in self.treated else 'untreated',
                                origin=r.get('edge', 'unspecified'), initial=r['vehicle_id'] in self.placed)
                    for r in rows]
        self.ledger = TripLedger(requests)
        self._arrived, self._tp_start, self._tp_end = set(), set(), set()
        self._next = self.observe_s

    def on_leg(self, event, car, leg):
        """A GoalLegs listener: the trip ends when the car arrives at goal `legs - 1`."""
        if event == 'start' and car in self.slot_of and leg.leg == self.legs - 1:
            self.goals.setdefault(self.slot_of[car], (leg.goal.edge, leg.goal.pos))
        if event == 'end' and leg.end_t is not None and leg.leg == self.legs - 1 and car in self.slot_of \
                and getattr(leg, '_status', 'arrived') == 'arrived':
            self._arrived.add(self.slot_of[car])

    def tick(self, t, conn):
        sim = conn.simulation
        self._tp_start |= {self.slot_of[v] for v in sim.getStartingTeleportIDList() if v in self.slot_of}
        self._tp_end |= {self.slot_of[v] for v in sim.getEndingTeleportIDList() if v in self.slot_of}
        if t + 1e-9 < self._next:
            return
        self._next += self.observe_s
        self._observe(t, conn)

    def _observe(self, t, conn):
        on_road = {self.slot_of[v] for v in conn.vehicle.getIDList() if v in self.slot_of}
        for slot in on_road:
            self.entered.setdefault(slot, t)
        trips = self.ledger.trips
        arrived = {s for s in self._arrived if trips[s]['state'] in ('active', 'teleporting')}
        start = {s for s in self._tp_start if trips[s]['state'] == 'active'}
        end = {s for s in self._tp_end if trips[s]['state'] == 'teleporting' or s in start}
        active = {s for s, tr in trips.items() if tr['state'] in ('active', 'teleporting')} - arrived
        # a teleporting car is off the road but still active; anything else active must be on the road
        active = {s for s in active if s in on_road or s in start or trips[s]['state'] == 'teleporting'}
        self.ledger.observe(t, arrived=arrived, active=active, teleport_started=start, teleport_ended=end)
        self._arrived -= arrived
        self._tp_start -= start
        self._tp_end -= end

    def close(self, H, out):
        if H > self.ledger.time + 1e-9:
            raise ValueError('close(H) needs the last observation at H: observe every second up to H')
        snap = self.ledger.snapshot()
        rows = []
        for tr in snap['trips']:
            slot = tr['vehicle_id']
            goal = self.goals.get(slot)
            rows.append(dict(slot=slot, car=self.id_of[slot], treated=int(tr['role'] == 'treated'), **self.labels,
                             requested_s=tr['requested_at'], entered_s=self.entered.get(slot, ''),
                             origin=tr['origin'], goal=f'{goal[0]}@{goal[1]}' if goal else '',
                             state=STATE[tr['state']], finished_s=tr['arrived_at'] if tr['arrived_at'] is not None else '',
                             removal=tr['removal_reason'] or '', teleported=int(tr['had_teleport']),
                             b_s=round(tr['boundary_time_s'], 2)))
        rows.sort(key=lambda r: int(r['slot'].rsplit('_', 1)[1]))
        out = Path(out)
        with open(out / 'trips.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        J = sum(r['b_s'] for r in rows)
        N = len(rows)
        check = reconcile(rows, H, snap['totals']['boundary_time_s'])
        B = N * H
        by_state = {}
        for r in rows:
            by_state[r['state']] = by_state.get(r['state'], 0.) + r['b_s']
        tot = snap['totals']
        summary = dict(schema=SCHEMA, H_s=H, legs_per_trip=self.legs, requests=N, placed=len(self.placed),
                       treated=len(self.treated), treated_share=round(len(self.treated) / N, 4) if N else None,
                       cohort_sha=cohort_hash(self.id_of), J_s=round(J, 1), B_s=round(B, 1),
                       J_per_request_s=round(J / N, 2) if N else None,
                       completed=tot['completed'], waiting=tot['waiting'], active=tot['active'] + tot['teleporting'],
                       removed=tot['removed'], teleported=tot['teleported'],
                       J_by_state_s={k: round(v, 1) for k, v in sorted(by_state.items())},
                       J_treated_s=round(sum(r['b_s'] for r in rows if r['treated']), 1),
                       J_untreated_s=round(sum(r['b_s'] for r in rows if not r['treated']), 1),
                       comparison_valid=snap['comparison_valid'], checks=check,
                       inputs=self.inputs, inputs_sha=inputs_hash(self.inputs), **self.labels)
        (out / 'burden.json').write_text(json.dumps(summary, indent=1) + '\n', encoding='utf-8')
        return summary


# the ledger's states, as the atlas names them: each request ends in exactly one
STATE = dict(completed='finished', active='on_road', teleporting='on_road', waiting='waiting_to_enter',
             removed='removed', scheduled='not_yet_requested')


def inputs_hash(inputs):
    return hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()[:16]


def reconcile(rows, H, ledger_J):
    """The atlas's required validations: requested = finished + outstanding, every request in exactly one state,
    J = the per-car sum (and the ledger's own), every b_i within [0, H]. Raises on a failure."""
    states = {}
    for r in rows:
        states[r['state']] = states.get(r['state'], 0) + 1
    finished = states.get('finished', 0)
    outstanding = sum(v for k, v in states.items() if k != 'finished')
    if finished + outstanding != len(rows) or set(states) - set(STATE.values()):
        raise ValueError(f'Ledger does not reconcile: {states}')
    J = sum(r['b_s'] for r in rows)
    if abs(J - ledger_J) > .01 * len(rows) + 1e-6:
        raise ValueError(f'J {J} != ledger {ledger_J}')
    bad = [r['slot'] for r in rows if not (-1e-9 <= r['b_s'] <= H + 1e-6) or not math.isfinite(r['b_s'])]
    if bad:
        raise ValueError(f'b_i outside [0, H]: {bad[:5]}')
    unfinished_short = [r['slot'] for r in rows if r['state'] != 'finished' and abs(r['b_s'] - H) > 1e-6]
    if unfinished_short:
        raise ValueError(f'An unfinished request not counted through H: {unfinished_short[:5]}')
    return dict(requested=len(rows), finished=finished, outstanding=outstanding, states=states, J_matches=True)


def burden_at(trips, H):
    """J at a shorter window H from a run's trips.csv rows (finished_s known for every finished trip): the
    atlas's sensitivity check at a second window, without a second run."""
    J = 0.
    for r in trips:
        done = r['finished_s'] not in ('', None) and float(r['finished_s']) <= H
        J += float(r['finished_s']) - float(r['requested_s']) if done else H - float(r['requested_s'])
    return J


def paired(base, other):
    """The atlas's paired contrast of two burden.json summaries of the same inputs (base: share 0). Refused unless
    network, cohort, goals, window and seed are the same."""
    if base['cohort_sha'] != other['cohort_sha'] or base['H_s'] != other['H_s'] \
            or base.get('inputs_sha') != other.get('inputs_sha'):
        raise ValueError('Not a pair: inputs differ (network, cohort, goals, window or seed)')
    d = base['J_s'] - other['J_s']
    return dict(D_s_per_request=d / base['requests'], x=d / base['B_s'],
                percent=100. * d / base['J_s'] if base['J_s'] else math.nan)
