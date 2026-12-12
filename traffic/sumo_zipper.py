"""Cooperative zipper merging on SUMO's driver: hivemind cars take turns at a merge without stopping
(December 11, 2026).

The user queued this after the guarded manoeuvre ("lets queue up 1 and 2"; 1 = cooperative zipper ramp merging:
mainline hivemind cars open gaps ahead of time for merging cars, so they take turns instead of stopping). On this
loop heavy traffic is queues at junctions and ramps, not waves.

Where: every lane two roads feed (`merges`: lanes of different ways that link to the same lane; 10 on the sandbox
network). SUMO decides right of way there itself, at the junction: cars that arrive together brake late, and one
stops. Here the cars know each other's arrival times from 250 m out:

1. Every decision (0.5 s), for each merge: the cars on the lanes that lead to it, with their distance to the merge
   point and their arrival time at their speed.
2. In arrival order, a car that would arrive less than `headway_s` after a car from the OTHER road is late for the
   slot behind it. If it is a hivemind car and still `near_m` or more from the point, it eases off now (at most
   `ease_m_s2`, never under `floor_m_s`) so that it arrives `headway_s` after that car. Cars behind it on its own
   road follow it by SUMO's own car-following, so the slot is passed back along the queue.
3. Cars from the same road are left to SUMO. A regular car is never commanded; a hivemind car behind a regular car
   from the other road still makes the slot for it.

Only speed wishes that slow a car, rate-limited, through `setSpeed` (SUMO caps them at its safe speed). SUMO's
junction logic and every safety check stay on and still have the last word at the point.

The meter runs in every arm (`ZipperSilent` is the layer with the radio off: nobody eases off): cars through each
merge, their mean speed over the last `zone_m` before it, and the car-seconds spent there under `stop_m_s`.

Layer interface: Class(env, legs, seed), tick(), counts, release(). A car another layer is steering
(`env.speed_claims`, set by traffic/sumo_hive.py) is left alone.
"""
from __future__ import annotations

import json
from collections import defaultdict

from traffic.sumo_hive import send_wish

DT = .1
SETTINGS = dict(
    decide_s=0.5,
    range_m=250.,        # cars this far before the merge point are planned
    near_m=25.,          # nearer than this the junction is SUMO's alone
    headway_s=1.6,       # arrival time between two cars from different roads
    ease_m_s2=1.0,       # a car eases off at most this fast for its slot...
    floor_m_s=5.,        # ...and is never asked to go slower than this
    min_speed_m_s=3.,    # arrival times are worked out at this speed at least (a queue)
    zone_m=150.,         # the meter's stretch before the merge point
    stop_m_s=2.,
)


def merges_of(graph):
    """{merge lane: [source lanes]} for every lane that lanes of two or more ways link to."""
    into = defaultdict(set)
    for lane, outs in graph.links.items():
        if graph.lanes[lane]['internal']:
            continue
        for out in outs:
            if not graph.lanes[out]['internal']:
                into[out].add(lane)
    return {lane: sorted(srcs) for lane, srcs in into.items()
            if len({graph.lanes[s]['edge'] for s in srcs}) > 1}


def approaches(graph, sources, range_m):
    """{lane: (branch, metres from the lane's END to the merge point)} for the lanes that lead to the merge within
    `range_m`, walking back from each source lane along lanes that link only toward it."""
    back = defaultdict(list)
    for lane, outs in graph.links.items():
        for out in outs:
            back[out].append(lane)
    table = {}
    for branch, source in enumerate(sources):
        stack = [(source, 0.)]
        while stack:
            lane, after = stack.pop()
            if lane in table or graph.lanes[lane]['internal']:
                continue
            table[lane] = (branch, after)
            reach = after + graph.lanes[lane]['length']
            if reach >= range_m:
                continue
            for prev in back[lane]:
                stack.append((prev, reach))
    return table


def slots(arrivals, s=SETTINGS):
    """`arrivals`: (eta s, distance m, car, branch, speed, commandable) in any order. Returns {car: target eta} for
    the commandable cars that are late for the slot behind a car from another road."""
    out, last_eta, last_branch = {}, None, None
    for eta, distance, car, branch, speed, commandable in sorted(arrivals):
        mine = eta
        if last_eta is not None and branch != last_branch and eta - last_eta < s['headway_s']:
            mine = last_eta + s['headway_s']
            if commandable and distance >= s['near_m'] and speed > s['floor_m_s']:
                out[car] = mine
            else:
                mine = eta                       # it will not move for the slot: plan the cars behind on what it does
        last_eta, last_branch = max(mine, eta), branch
    return out


class Zipper:
    name = 'sumo-zipper-v01'
    comm = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        graph = env.graph
        self.merges = merges_of(graph)
        self.table = {m: approaches(graph, srcs, max(self.s['range_m'], self.s['zone_m']))
                      for m, srcs in self.merges.items()}
        self.lane_merge = defaultdict(list)          # lane -> [(merge, branch, after_m)]
        for m, table in self.table.items():
            for lane, (branch, after) in table.items():
                self.lane_merge[lane].append((m, branch, after))
        self.lengths = {lane: graph.lanes[lane]['length'] for lane in self.lane_merge}
        self.merge_edge = {m: graph.lanes[m]['edge'] for m in self.merges}
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.plans = {}                              # car -> target speed for now (m/s)
        self.counts = defaultdict(int)
        self.meter = {m: dict(passed=0, zone_car_s=0., zone_m_sum=0., stopped_car_s=0.) for m in self.merges}
        self._in_zone = {}                           # car -> merge it was last seen approaching

    # -- who is heading for which merge -----------------------------------------------------------------------------
    def _heading(self, car, lane, options):
        """The merge of `options` the car's route goes through, or None."""
        if len(options) == 1 and len(self.table[options[0][0]]) <= 2:
            return options[0]
        try:
            route, index = self.v.getRoute(car), self.v.getRouteIndex(car)
        except Exception:
            return options[0]
        ahead = set(route[index:index + 8])
        for option in options:
            if self.merge_edge[option[0]] in ahead:
                return option
        return None

    def _decide(self, states):
        s, c = self.s, self.counts
        claims = getattr(self.env, 'speed_claims', {})
        by_merge = defaultdict(list)
        seen = {}
        for car, st in states.items():
            options = self.lane_merge.get(st['lane_id'])
            if not options:
                continue
            option = self._heading(car, st['lane_id'], options)
            if option is None:
                continue
            m, branch, after = option
            distance = after + self.lengths[st['lane_id']] - st['lane_position']
            seen[car] = (m, distance, st['speed'])
            if distance > s['range_m']:
                continue
            eta = distance / max(st['speed'], s['min_speed_m_s'])
            commandable = self.comm and car in self.hive and car not in claims
            by_merge[m].append((eta, distance, car, branch, st['speed'], commandable))
        # the meter: cars that left an approach since the last decision went through its merge
        for car, m in list(self._in_zone.items()):
            if car not in seen or seen[car][0] != m:
                self.meter[m]['passed'] += 1
                del self._in_zone[car]
        for car, (m, distance, speed) in seen.items():
            if distance <= s['zone_m']:
                self._in_zone[car] = m
                meter = self.meter[m]
                meter['zone_car_s'] += s['decide_s']
                meter['zone_m_sum'] += speed * s['decide_s']
                meter['stopped_car_s'] += s['decide_s'] * (speed < s['stop_m_s'])
        plans = {}
        for m, arrivals in by_merge.items():
            if len({a[3] for a in arrivals}) < 2:
                continue
            for car, eta in slots(arrivals, s).items():
                distance = seen[car][1]
                plans[car] = max(s['floor_m_s'], distance / eta)
                c['slot_decisions'] += 1
        for car in [x for x in self.plans if x not in plans]:
            self._hand_back(car)
        for car in plans:
            if car not in self.plans:
                c['slots_made'] += 1
        self.plans = plans

    def _hand_back(self, car):
        self.plans.pop(car, None)
        try:
            send_wish(self.v, car, None)
        except Exception:
            pass

    def tick(self):
        states = self.env.states
        if self.steps % self.every == 0:
            self._decide(states)
        self.steps += 1
        s = self.s
        for car, target in list(self.plans.items()):
            st = states.get(car)
            if st is None:
                self.plans.pop(car, None)
                continue
            v = st['speed']
            # a wish only ever lowers the car's speed; at or under its slot's speed SUMO drives (a wish above a
            # car's speed is a command to speed up: see traffic/sumo_hive.py, the helpers' collisions)
            wish = max(target, v - s['ease_m_s2'] * DT) if v > target else None
            try:
                send_wish(self.v, car, wish)
                self.counts['steps_eased'] += wish is not None
            except Exception:
                pass
        if self.steps % 300 == 0:
            self.write()

    def release(self):
        for car in list(self.plans):
            self._hand_back(car)

    # -- output ---------------------------------------------------------------------------------------------------
    def summary(self):
        merges = {}
        for m, meter in self.meter.items():
            t = meter['zone_car_s']
            merges[m] = dict(sources=self.merges[m], passed=meter['passed'],
                             zone_speed_m_s=round(meter['zone_m_sum'] / t, 2) if t else None,
                             zone_car_s=round(t, 1), stopped_car_s=round(meter['stopped_car_s'], 1))
        total = dict(passed=sum(x['passed'] for x in merges.values()),
                     zone_car_s=round(sum(x['zone_car_s'] for x in merges.values()), 1),
                     stopped_car_s=round(sum(x['stopped_car_s'] for x in merges.values()), 1))
        t = total['zone_car_s']
        total['zone_speed_m_s'] = round(sum(m['zone_m_sum'] for m in self.meter.values()) / t, 2) if t else None
        return dict(schema='sumo_zipper_v01', name=self.name, comm=self.comm, settings=dict(self.s),
                    counts={k: int(v) for k, v in self.counts.items()}, total=total, merges=merges)

    def write(self):
        out = getattr(self.legs, 'out', None)
        if out is not None:
            (out / 'zipper.json').write_text(json.dumps(self.summary(), indent=1), encoding='utf-8')


class ZipperSilent(Zipper):
    """Radio off: the meter runs, nobody eases off (drives as an untouched SUMO car)."""
    name = 'sumo-zipper-v01-silent'
    comm = False
