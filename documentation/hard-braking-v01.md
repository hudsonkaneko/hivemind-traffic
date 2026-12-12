# Hard braking of the policy cars at 50% and 80% share (v01)

December 11, 2026. Evaluation only, in a cloud container; no training. Measured on the integration branch
(`claude/project-thread-4p1z0m` at 9fd88ab) with `experiments/share_sweep.py`'s cell runner: seed 1, 300 cars,
3 minutes, 1-leg trips, arms `plain` (rule driver as shipped) and `rule` (route layer, cooperation off). One run per
cell, so differences of a tenth are not evidence. Hard braking: policy car-steps at or below -4.5 m/s^2 per 1,000.

## What was found

| Share | plain | rule | rule + this fix (leader 9 m/s^2) | rule + looser (leader 4.5 m/s^2) |
| ---: | ---: | ---: | ---: | ---: |
| 50% | 0.95 | 1.08 | 0.77 | 0.67 |
| 80% | 0.70 | 0.83 | 0.53 | 0.43 |

0 collisions in all eight runs. Missed splits unchanged by the fix (22 to 24 at 50%).

1. The route layer is not the cause. With it hard braking is 1.14x (50%) and 1.18x (80%) the plain driver's on this
   seed; the 2.0x of the first integration smoke was not seen again (its own re-run gave 1.03 to 1.08 vs 0.95).
2. About 85% of the hard-braking steps, in both arms, had no car within 60 m ahead in the lane by SUMO's own
   leader. Traced one by one (50% plain, first minute, 12 of 14 events): one of SUMO's cars in the next lane, 2 to
   6 m/s faster, begins a lane change into the policy car's lane 3 to 30 m ahead. The environment counts it as the
   car in front from its first 2 cm of sideways movement, about 1.5 s before SUMO changes its lane, and the
   following bound asks for the 1.5 s gap back within one step. The rule driver asks for the same -4.5. The policy
   car sheds 4 to 8 m/s behind a car that is pulling away.
3. `traffic/opening_gap.py` (sandbox only; the training environments are untouched): when the leader is at least
   as fast and the gap already covers the car's stopping distance against a leader braking at 9 m/s^2 (the
   lane-change mask's own worst case, 0.3 s reaction), the following bound is held at -2 m/s^2. Otherwise the
   environment's bound stands. The looser column assumes the leader brakes no harder than the car (4.5); it is
   measured for comparison and is not the default, because it drops the project's worst-case assumption.

## What is left (50%, with the fix, 208 steps)

| Steps | Cause |
| ---: | --- |
| 102 | The same cut-ins with a gap too short for the stopping test (3 to 15 m): braking the worst case needs |
| 64 | SUMO itself braking the car on three junction lanes (`:n59_0_0`, `:n14_2_0`, `:n50_2_0`), 14 steps a car, with a mild request: the car arrives too fast for the junction |
| 36 | The lane-end bound: a car still on an ending lane close to its end |
| 6 | Other (start of the run, a lower speed limit) |

The junction and lane-end groups are the next to fix, and both are in the driver's own approach speed. The first
group cannot go without accepting a shorter gap than the worst case, or changing how SUMO's cars cut in.

## How to run

    python experiments/share_sweep.py cell --seed 1 --share 80 --arm rule --total 300 --minutes 3 --legs 1 \
        --driver-hook traffic.intent_coop:install --out outputs/share-sweep/x

On with the route layer since Hudson's decision of December 11, 2026 (strict version): `traffic/route_guard.install`
turns it on; `route_guard.OPENING_GAP = False` turns it off.

`box.opening_gap` holds the counts (bound calls, softened steps). Tests: `tests/test_opening_gap.py` (7, no SUMO).
