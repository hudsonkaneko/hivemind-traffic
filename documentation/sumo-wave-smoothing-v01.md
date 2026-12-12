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

## Where the gain and the cost come from (1,000 cars, 80%, seed 2, 3 minutes)

| Variant | Capped share of car-steps | Hive hard braking | Hive speed | Missed splits |
| --- | --- | --- | --- | --- |
| No layer | 0 | 3,577 | 21.81 m/s | 1 |
| v01 (any slow stretch, any distance) | 29% | 2,711 (-24%) | 20.47 (-6.1%) | 14 |
| Fixed stretches only within 300 m (`fixed_reach_m`) | 29% | 2,529 (-29%) | 20.36 (-6.6%) | 12 |
| ...and not when already inside one (`fixed_inside` false) | 4% | 3,501 (-2%) | 21.76 (-0.2%) | 1 |
| Moving waves only | 0% | 3,686 (+3%) | 21.79 (-0.1%) | 1 |

The braking gain and the speed cost are the same thing: cars inside a slow stretch held to its mean speed. Take that
away and the layer does nothing, because almost no slow stretch is a moving wave. None of the 14 cars that missed a
split under v01 was capped when it missed; they stalled at the end of a lane at three busy spots (ways 866536431,
9000000007, 1528876153). The cause is not traced further.

## Do moving waves form at all? (the user: "do waves not generate over time with larger densities?")

`experiments/sumo_wave_probe.py`. All-SUMO, seed 1, 20 measured minutes after 2, one run each. A slow episode: a
100 m bin of one lane, normally over 17 m/s, drops under 11 m/s and recovers within 2 minutes. A moving wave front:
the three bins behind it each go slow 5 to 60 s after the one ahead.

| Run | Road-time slow | Slow episodes by 5 min | Moving wave fronts | Mean speed | Hard brakes per car-hour | Fuel L/100 km | Collisions |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1,000 cars | 0.04% | 1, 0, 5, 8 | 0 | 22.9 m/s | 40 | 6.53 | 0 |
| 1,400 cars | 1.5% | 22, 16, 17, 24 | 0 | 21.0 | 62 | 6.62 | 0 |
| 1,400, every car acts every 0.5 s | 1.9% | 35, 18, 18, 36 | 0 | 20.7 | 117 | 6.71 | 0 |
| 1,400, acceleration halved, comfortable braking 2 m/s^2 | 3.3% | 26, 21, 27, 36 | 0 | 19.4 | 145 | 6.87 | 0 |

- No moving wave in any run, and no growth over the 20 minutes. Looser test (one bin back): 10 to 20% of slow onsets
  are followed by the bin behind, about twice as often as by the bin ahead. That is a queue's tail growing, not a wave.
- Why: every SUMO car is IDM with no noise, no reaction time (it acts every 0.1 s) and 2.2 to 3.0 m/s^2 of
  acceleration, which damps a disturbance. And the road gives a wave little room: 66% of the lane-miles are the return
  loops, the main line is short and broken up by ramps, and the slow spots are fixed bottlenecks.
- A reaction time or softer drivers make traffic rougher (hard braking up 88% and 134%) but still no moving waves.
- Limits: one seed; the detector has not been checked against a run known to have waves; with a reaction time SUMO
  switches every car to ballistic integration, so that run changes two things. Mean speed at 1,400 cars is 47 mph in
  this runner, against 34 mph in the density thread's runs (another runner): not reconciled.

## Next

1. Find the missed-split cause (trace the capped cars that miss).
2. Cut the speed cost: cap only for moving waves and for the last few hundred metres before a fixed queue.
3. Validation on the PC: `python experiments/sumo_wave_compare.py --totals 1000 1400 --seeds 1 2 3 --minutes 10
   --workers 12 --out outputs/sumo-wave/v01` (24 runs).
