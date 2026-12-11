"""Cars per hour through the model's bottlenecks, for a sweep cell (experiments/sumo_sweep.py).

December 11, 2026 (the user's target metrics: trip time per goal, bottleneck cars per hour, missed exits, fuel per
km). A bottleneck is watched at the road just past it: a car is counted the step it first appears on that road, so
the count is the cars that got through. Counted after the warm-up, hivemind and regular cars apart, in 5-minute
blocks as well, so a flow that is still changing shows.

Which roads (`BOTTLENECKS`): where the queues stand in all-SUMO runs on the new baseline (1,000 cars, 30 minutes:
84% to 95% of the car-time on the roads just before them is under 5 m/s; documentation/driver-traits-v01.md):

  i10_eb_lane_drop     w1035902840: I-10 eastbound past node n15, where three lanes become two. The head of the queue
                       that stands back through n104 onto the long eastbound road.
  i10_eb_n104_through  w519326494: I-10 eastbound past junction n104 (the junction every collision so far is in).
  i10_eb_n104_exit     w148356776: the one-lane exit to I-110 south at n104.
  san_pedro_connector  w970050655: past the two-lane 45 mph connector w148356688 (I-110 south).
  i110_nb_funnel       w9000000012: past node n129, where two four-lane roads become five lanes.

A count is a flow, not a capacity: it is the bottleneck's capacity only while a queue stands before it, which
`queued_share` says (the share of counted steps on which the road before it has a car under 5 m/s).
"""
from __future__ import annotations

import json
from pathlib import Path

BOTTLENECKS = {
    'i10_eb_lane_drop': dict(past='w1035902840', before='w25448272'),
    'i10_eb_n104_through': dict(past='w519326494', before='w25448113'),
    'i10_eb_n104_exit': dict(past='w148356776', before='w25448113'),
    'san_pedro_connector': dict(past='w970050655', before='w148356688'),
    'i110_nb_funnel': dict(past='w9000000012', before='w9000000014'),
}
BLOCK_S = 300.
QUEUE_SPEED = 5.
QUEUE_EVERY = 10          # steps between looks at the road before a bottleneck


class BottleneckFlow:
    def __init__(self, conn, treated, measure_from_s=120., watch=None, dt=.1):
        self.edge, self.treated = conn.edge, frozenset(treated)
        self.from_s, self.dt = float(measure_from_s), float(dt)
        known = set(conn.edge.getIDList())
        self.watch = {name: spot for name, spot in (BOTTLENECKS if watch is None else watch).items()
                      if spot['past'] in known}
        self.on = {name: set() for name in self.watch}
        self.count = {name: dict(hivemind=0, regular=0) for name in self.watch}
        self.blocks = {name: {} for name in self.watch}
        self.looks = {name: [0, 0] for name in self.watch}       # looks at the road before, looks with a queue
        self.steps, self.seconds = 0, 0.

    def tick(self, t):
        counting = t + 1e-9 >= self.from_s
        if counting:
            self.seconds += self.dt
            self.steps += 1
        for name, spot in self.watch.items():
            now = set(self.edge.getLastStepVehicleIDs(spot['past']))
            if counting:
                new = now - self.on[name]
                if new:
                    c = self.count[name]
                    for car in new:
                        c['hivemind' if car in self.treated else 'regular'] += 1
                    block = int((t - self.from_s) // BLOCK_S)
                    self.blocks[name][block] = self.blocks[name].get(block, 0) + len(new)
                if self.steps % QUEUE_EVERY == 0 and spot.get('before'):
                    look = self.looks[name]
                    look[0] += 1
                    # a standing queue: the road before holds cars and its mean speed is walking pace
                    if self.edge.getLastStepVehicleNumber(spot['before']) and \
                            self.edge.getLastStepMeanSpeed(spot['before']) < QUEUE_SPEED:
                        look[1] += 1
            self.on[name] = now

    def summary(self):
        hours = self.seconds / 3600.
        out = {}
        for name, spot in self.watch.items():
            c = self.count[name]
            cars = c['hivemind'] + c['regular']
            blocks = self.blocks[name]
            n = int(self.seconds // BLOCK_S)
            out[name] = dict(
                past=spot['past'], before=spot.get('before'), hours=round(hours, 4), cars=cars,
                hivemind=c['hivemind'], regular=c['regular'],
                cars_per_hour=round(cars / hours, 1) if hours else None,
                hivemind_per_hour=round(c['hivemind'] / hours, 1) if hours else None,
                regular_per_hour=round(c['regular'] / hours, 1) if hours else None,
                hivemind_share=round(c['hivemind'] / cars, 4) if cars else None,
                queued_share=round(self.looks[name][1] / self.looks[name][0], 3) if self.looks[name][0] else None,
                per_hour_by_block=[round(blocks.get(k, 0) * 3600. / BLOCK_S) for k in range(n)], block_s=BLOCK_S)
        return out

    def write(self, out):
        s = self.summary()
        (Path(out) / 'bottlenecks.json').write_text(json.dumps(s, indent=1) + '\n', encoding='utf-8')
        return s
