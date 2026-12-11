# Fuel of policy cars against SUMO-driven cars, matched places (v01)

December 11, 2026. Evaluation only, cloud container, no training. **Stopped unfinished** on Hudson's decision to build
on SUMO's own driver; this is where it stands. LA loop (LA sandbox), integration branch at 9fd88ab with this branch's
route layer; seed 1, 300 cars, 80% policy cars, 4 minutes with the first 60 s left out. One seed: sizes are rough.

## The measurement (kept; reusable)

`experiments/matched_fuel_run.py` and `experiments/matched_fuel_compare.py`. The share sweep places the same cars
with the same goals at every share, so the same 240 places are driven by SUMO in the share-0 run and by the policy
in the share-80 run. Fuel is SUMO's own per-step figure, same emission class for every car. Beside fuel it gives
mean speed and acceleration work per km (sum of max(a, 0) x v x dt, m^2/s^2 per km): how much speeding up a car does.

SUMO's model at steady speed (one car, straight road): 6.07 L/100 km at 18 m/s, 6.10 at 20.1, 6.24 at 22, 6.47 at
24, 6.92 at 26.8, 7.38 at 29. One 20.1 to 16 to 20.1 m/s brake-and-recover costs 4.8 g more than holding speed, the
fuel of about 100 m. The rate of acceleration matters little (18 to 26 m/s costs about 13 g extra at 0.5 or 1.0 m/s^2).

## Results (same 240 places)

| Who drives | L/100 km | Mean speed m/s | Accel work per km | Hard brakes per 1,000 steps |
| --- | ---: | ---: | ---: | ---: |
| SUMO | 6.68 | 24.0 | 36 | 0.63 |
| Rule driver as shipped | 6.84 | 21.5 | 150 | 0.66 |
| + route layer (opening-gap bound on) | 7.04 | 21.0 | 178 | 0.45 |
| Rule driver, pace rule off | 7.36 | 22.2 | 203 | 0.56 |
| + route layer, pace rule off | 7.47 | 21.6 | 224 | 0.56 |
| Rule driver, free-road target off ramps | 6.92 | 22.4 | 164 | 1.08 |
| Rule driver, free-road target, pace off | 7.37 | 23.4 | 207 | 1.13 |

0 collisions in every run. The variants were made by hooks in the run script, not by code changes.

## What this says

1. The policy cars lose on fuel while driving slower. Hard braking is not the reason (it is at SUMO's level after
   the opening-gap fix); ordinary speed changes are, 4 to 6 times SUMO's per km.
2. The route layer adds about 3% fuel (its gap seeking: 'ease' and 'pull').
3. Two causes were found and neither is the whole of it. (a) The pace rule (`ramp_driver._pace_term`) makes a car hunt
   18.6 to 19.9 m/s every 4 s. (b) `RuleExpert._target` follows the environment's v14 training target on the open road
   (91% of decisions); it is capped at 45 mph and can fall at 2 m/s^2 with nothing ahead (a traced car went 26.8 to
   10 m/s). Switching either or both off raises speed a little and fuel a lot. The speed thread found the same at 600
   cars (documentation/policy-speed-parity-v01.md on claude/project-thread-du0y66).
4. Not tested (runs ended when the work stopped): the curve slowdown (2.5 m/s^2 sideways; about a fifth of the road
   slows a policy car, SUMO's cars do not slow for curves; one 26.8 to 20 m/s curve is 159 m^2/s^2, the size of the
   gap). It was the next suspect.

## Also on this branch, off by default, not settled

- `traffic/smooth_approach.py` (`route_guard.SMOOTH_APPROACH`): slows in good time for a lower limit on the plan's
  next way. Works for cars that mean to exit; too few cases to measure.
- `RouteGuard._follow_plan` (`route_guard.FOLLOW_PLAN`): on a lane that leads both to the plan's way and to an exit,
  SUMO's route is set back to the plan. Found because cars whose plan went straight left by the exit and were braked
  by SUMO at 4.5 m/s^2 (junction lanes :n59_0_0, :n14_2_0, :n50_2_0). With both on, hard braking was 0.71 (50%) and
  0.38 (80%) against 0.77 and 0.53, 0 collisions, but the junction cases were still there, so the cause is not closed.
