# Wave smoothing on the SUMO base: v01 (Dec 11, 2026)

Port of `traffic/wave_smooth.py` (rule-driver version: branch `claude/project-thread-c5270p`, draft PR 123) to the
SUMO-base build (`documentation/sumo-base-plan-v01.md`, milestone M5). Code: `traffic/sumo_wave.py`. Runner:
`experiments/sumo_wave_compare.py`. Tests: `tests/test_sumo_wave.py`, `tests/test_wave_smooth.py`.

## What it does

Hivemind cars share a table of road bins (way, lane, 100 m) with mean speeds, reported by hivemind cars only. A
car looks up the nearest slow stretch ahead on its own route and eases toward that stretch's mean speed early. The
layer owns the speed target only. It never touches lanes and never turns a SUMO safety check off.

## Two things the port found

1. **`setSpeed` drops SUMO's lane-change speed advice.** With the cap sent as a speed wish, a 2-minute smoke
   (1,000 cars, 80%, seed 1) missed 52 splits against 2 with the layer off. With the same caps sent as the car's top
   speed (`setMaxSpeed`, the desired speed of SUMO's IDM driver), missed splits fell to 6-15. This is inferred from
   those runs, not read from SUMO's source. It probably also applies to the cooperation layer's `setSpeed` wishes.
2. **A top speed must slide, not jump.** Setting and restoring the top speed at once gave 6 to 8 times the jerk of
   no layer, nearly all in the steps where a cap started or ended. `top_step` slides it.

## Smoke results (cloud, 3 measured minutes after 60 s, 80% share, smoothing only against no layer)

| Cars, seed | Collisions | Hive hard-brake steps | Hive jerk steps | Hive fuel L/100 km | Hive mean speed | Missed splits | Arrivals |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1,000, s1 | 0 vs 0 | 3,247 vs 5,375 (-40%) | 5,194 vs 6,158 (-16%) | 6.626 vs 6.717 (-1.4%) | 20.06 vs 21.38 m/s (-6.2%) | 9 vs 2 | 314 vs 388 (-19%) |
| 1,000, s2 | 0 vs 0 | 2,711 vs 3,577 (-24%) | 5,334 vs 5,611 (-5%) | 6.620 vs 6.603 (+0.3%) | 20.47 vs 21.81 m/s (-6.1%) | 14 vs 1 | 363 vs 421 (-14%) |
| 1,400, s1 | 0 vs 0 | 4,243 vs 7,265 (-42%) | 8,722 vs 10,971 (-21%) | 6.675 vs 6.790 (-1.7%) | 17.47 vs 19.73 m/s (-11.5%) | 9 vs 7 | 332 vs 451 (-26%) |

Regular cars: hard braking 0% (1,000 s1), -13% (1,000 s2), -10% (1,400); fuel within 0.6% either way.

Read these as smokes: 3 minutes, 1 or 2 seeds, no noise floor (the null-nudge arm came out identical to off on
seed 1, so seeds are the only spread measure). Fuel is per km over all driving by SUMO's emission model, not the
matched-trip method of PR 117, which is not on this branch yet.

## What this means

- Hard braking falls by a quarter to two fifths, and jerk falls a little. That is the part of the bar this layer helps.
- **Fuel is flat.** -1.4%, +0.3%, -1.7% is inside what seeds alone do. This layer does not deliver "hivemind cars
  are more fuel-efficient than SUMO cars".
- **It costs speed**: 6% at 1,000 cars, 11% at 1,400, and 14 to 26% fewer arrivals in the window.
- **Missed splits go up** (9 and 14 against 2 and 1 at 1,000 cars). Leaving cars with a pending lane change uncapped
  (`skip_changing`) did not fix it (17 and 10). Cause not found yet.
- 95% of the slow stretches cars reacted to were fixed bottlenecks, not moving waves. Easing early toward a fixed
  queue saves braking but gives away time; that is where the speed cost comes from.

## Next

1. Find the missed-split cause (trace the capped cars that miss).
2. Cut the speed cost: cap only for moving waves and for the last few hundred metres before a fixed queue.
3. Validation on the PC: `python experiments/sumo_wave_compare.py --totals 1000 1400 --seeds 1 2 3 --minutes 10
   --workers 12 --out outputs/sumo-wave/v01` (24 runs).
