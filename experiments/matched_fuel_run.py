"""Matched fuel: one share-sweep cell with fuel, distance, speed and speed changes of every car by place (slot),
after a 60 s warm-up. Needs experiments/share_sweep.py (the integration branch); outputs must be under outputs/.

    python experiments/matched_fuel_run.py OUT SHARE ARM TOTAL MINUTES HOOK|none SEED

Run share 0 (SUMO drives every car) and share X with the same seed and total, then compare the same places with
experiments/matched_fuel_compare.py BASE_DIR RUN_DIR. Fuel is SUMO's own (vehicle.getFuelConsumption, mg/s; no vType
sets an emission class, so every car has SUMO's default, HBEFA4/PC_petrol_Euro-4 in 1.27.1). Written to OUT/fuel.json."""
import json, sys, math
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from traffic import la_sandbox as S
from experiments import share_sweep as W
WARM = 60.
ACC, BOXES = {}, []
orig = S.Sandbox.step

def step(self):
    if not BOXES:
        BOXES.append(self)
    orig(self)
    env = self.env
    t = env.time - env.start_time
    if t < WARM:
        return
    import libsumo
    v = libsumo.vehicle
    for car in v.getIDList():
        a = ACC.get(car)
        if a is None:
            a = ACC[car] = dict(fuel_mg=0., m=0., steps=0, a2=0., pos=0., neg=0., hb=0, v=0.)
        sp, ac = v.getSpeed(car), v.getAcceleration(car)
        a['fuel_mg'] += v.getFuelConsumption(car) * .1
        a['m'] += sp * .1
        a['steps'] += 1
        a['v'] += sp
        a['a2'] += ac * ac
        a['pos'] += max(ac, 0.) * sp * .1      # m^2/s^2: positive-acceleration work per unit mass
        a['neg'] += max(-ac, 0.) * sp * .1
        a['hb'] += int(ac <= -4.5 + 1e-6)

S.Sandbox.step = step
if __name__ == '__main__':
    out, share, arm, total, minutes, hook, seed = sys.argv[1], int(sys.argv[2]), sys.argv[3], int(sys.argv[4]), float(sys.argv[5]), sys.argv[6], int(sys.argv[7])
    W.run_cell(seed, share, arm, out, total, minutes, 1, 'none', driver_hook=None if hook == 'none' else hook)
    box = BOXES[0]
    slot = {r['vehicle_id']: r['slot'] for r in box.env.sandbox_rows}
    rows = {str(slot[c]): dict(a, car=c) for c, a in ACC.items() if c in slot}
    json.dump(dict(rows=rows, unmatched=sorted(c for c in ACC if c not in slot)[:20],
                   guard=getattr(getattr(box, 'route_guard', None), 'stats', None), og=getattr(box, 'opening_gap', None),
                   approach=getattr(getattr(box, 'smooth_approach', None), 'stats', None)), open(f'{out}/fuel.json', 'w'))
    print('done', len(rows), 'cars; unmatched', len(ACC) - len(rows))
