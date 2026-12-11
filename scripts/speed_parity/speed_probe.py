"""Run one share-sweep cell and log every car's edge, lane, speed, lane limit, car's own top speed, leader gap
every N steps. Driving untouched (reads state after each step)."""
import argparse, pickle, sys
from pathlib import Path
import os; ROOT = Path(os.environ.get('SIMROOT', '/home/user/integ')); sys.path.insert(0, str(ROOT))
from experiments import share_sweep
from traffic import sweep_safety

ap = argparse.ArgumentParser()
ap.add_argument('--seed', type=int, default=1); ap.add_argument('--share', type=int, default=50)
ap.add_argument('--arm', default='hive'); ap.add_argument('--total', type=int, default=600)
ap.add_argument('--minutes', type=float, default=3.); ap.add_argument('--every', type=int, default=5)
ap.add_argument('--behaviour', default='none'); ap.add_argument('--hook', default=None)
ap.add_argument('--out', required=True)
a = ap.parse_args()
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
rows = []
Base = sweep_safety.FleetSafety
class Rec(Base):
    def __init__(self, conn, treated):
        super().__init__(conn, treated); self.n = 0; self.tr = set(treated)
    def tick(self, t):
        super().tick(t); self.n += 1
        if self.n % a.every: return
        v = self.conn.vehicle
        for car in v.getIDList():
            lane = v.getLaneID(car)
            if not lane or lane.startswith(':'): continue
            lead = v.getLeader(car, 150.)
            rows.append((float(t), car, car in self.tr, v.getRoadID(car), lane, v.getSpeed(car),
                         self.conn.lane.getMaxSpeed(lane), v.getAllowedSpeed(car), v.getMaxSpeed(car),
                         v.getSpeedFactor(car), lead[1] if lead else None,
                         (lead[0] in self.tr) if lead else None, v.getAcceleration(car), v.getLanePosition(car), v.getFuelConsumption(car)))
sweep_safety.FleetSafety = Rec
s = share_sweep.run_cell(a.seed, a.share, a.arm, out / 'cell', total=a.total, minutes=a.minutes,
                         behaviour=a.behaviour, driver_hook=a.hook)
with open(out / 'rows.pkl', 'wb') as f: pickle.dump(rows, f)
print('done', len(rows), s.get('extra', {}).get('safety') if isinstance(s, dict) else '')
