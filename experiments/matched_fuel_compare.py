"""matched_fuel_compare.py BASE_DIR(share 0) RUN_DIR: the treated places, SUMO-driven (base) against policy-driven (run)."""
import json, sys
RHO = 742.  # g per litre, petrol (SUMO's HBEFA fuel in mg)
def agg(rows, slots):
    R = [rows[s] for s in slots if s in rows and rows[s]['m'] > 50.]
    f, m, n = sum(r['fuel_mg'] for r in R), sum(r['m'] for r in R), sum(r['steps'] for r in R)
    return dict(cars=len(R), L_100km=round(f / 1000. / RHO / (m / 1000.) * 100., 3), km=round(m / 1000., 1),
                mean_v=round(sum(r['v'] for r in R) / n, 2), rms_a=round((sum(r['a2'] for r in R) / n) ** .5, 3),
                accel_work_per_km=round(sum(r['pos'] for r in R) / (m / 1000.), 1),
                brake_work_per_km=round(sum(r['neg'] for r in R) / (m / 1000.), 1),
                hb_per_1k=round(1000. * sum(r['hb'] for r in R) / n, 3))
base, run = (json.load(open(d + '/fuel.json'))['rows'] for d in sys.argv[1:3])
treated = [str(s) for s in json.load(open(sys.argv[2] + '/treated.json'))]
both = [s for s in treated if s in base and s in run]
rest = [s for s in run if s not in set(treated) and s in base]
print('treated places  SUMO-driven :', agg(base, both))
print('treated places  policy      :', agg(run, both))
print('other places    in base     :', agg(base, rest))
print('other places    beside policy:', agg(run, rest))
