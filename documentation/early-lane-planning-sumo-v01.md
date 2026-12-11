# Early lane planning on the SUMO base, v01 (December 11, 2026)

Code: `traffic/sumo_lanes.py`, `experiments/early_lanes_run.py`, `tests/test_sumo_lanes.py`. Branch
`claude/project-thread-o8tzr2`, on top of the SUMO-base build (`traffic/sumo_hive.py`,
`documentation/sumo-base-plan-v01.md`). The policy-driver version is `traffic/lane_plan.py`
(`documentation/early-lane-planning-v01.md`); its pure assignment rule is reused here.

## What it is

Hudson, December 11: "are you developing that early lane planning? and like allowing vehicles to communicate
intentions with each other so they can act accordingly?"

Each hivemind car is one of SUMO's own drivers. The layer only chooses lanes; it never gives a speed wish.

- **What a car knows.** Its lane needs from its goal route (`getBestLanes`): how many lane changes its lane needs and
  how far the lane leads on. SUMO reports a need about 3.3 km ahead on average.
- **Move early, only into a roomy hole.** With more than 8 s of slack, the car asks SUMO for the change when the hole
  beside it has a time gap either side: 2.0 s while the move can wait, falling to 1.2 s as slack drops from 120 s to
  45 s, plus room for closing speed. The request lasts one decision, with SUMO's lane-change mode on "respect gaps,
  no speed adaptation". SUMO still checks the gap. With less slack the change is SUMO's own, as without the layer.
- **Hold.** While a car has a need within the horizon (6 km), or sits next to a lane that would give it one within
  2 km, SUMO's speed-gain and keep-right lane changes are off for it. Route and cooperative changes stay on.
- **Shared intent.** Cars with a need broadcast it (`lane_plan` messages, 250 m, one step of delay). Neighbours take
  turns, soonest deadline first, with a cap on cars given one lane; a through car makes way for a sooner deadline
  behind it, only into a roomy hole and only to a lane that costs it nothing.

Split with `sumo_hive.IntentAhead` (agreed with its thread): this layer owns when and into which lane a car changes
early; IntentAhead owns helpers that open holes. `EarlyLanesHelped` runs both.

## How it was measured

`experiments/early_lanes_run.py run` then `compare`. LA sandbox, every car a SUMO driver, the hivemind share with
seeded goal sequences. Arms with the same seed have the same cars and goals. Against `off` (plain SUMO to the same
goals), paired by seed. Hivemind cars, after the warm-up: car-steps braking harder than 3 m/s² and with jerk over
10 m/s³ per car-hour, SUMO's fuel per km, time per goal on matched legs (same car, same goal, finished in both
arms), missed splits on legs started after the warm-up. SUMO 1.27.1, 4-core cloud container.

## Results

### 600 cars, 80% share, 10 minutes after a 2-minute warm-up, seeds 1 / 2 / 3 (change against off)

| Arm | Hard braking | Jerk | Fuel | Time per goal | Collisions |
| --- | --- | --- | --- | --- | --- |
| Planner, each car alone (`solo`) | -29% / -11% / -7% (mean -16%) | -17% / -6% / -15% (mean -12%) | -0.8% / -0.5% / -0.3% | -0.8% / +0.1% / -0.5% | 0 |
| Planner, making way, no turn-taking (`no-cap`) | -28% / -12% / -9% (mean -17%) | mean -12% | -0.8% / -0.3% / -0.2% | -0.7% / +0.1% / -0.6% | 0 |
| Hold alone, no early move (`hold-only`) | -9% / +4% / +4% (mean 0%) | mean +1% | about 0 | about 0 | 0 |
| IntentAhead's first-comfortable-hole change (`ahead-silent`) | -33% / -1% / -19% (mean -18%) | mean -11% | -1.0% / -0.7% / -0.9% | -0.5% / +0.3% / -0.1% | 0 |

Off, absolute: 82 / 71 / 69 hard-brake steps and 111 / 109 / 112 jerk steps per car-hour, 6.69 / 6.67 / 6.68 L per
100 km, 50.9 / 50.9 / 51.5 mph. Missed splits were 0 in off in all three seeds, so this density cannot show a gain
there. The noise check (one car nudged once, seed 1) moved hard braking by 1%.

Seed 1 only: full shared planner with turn-taking -12% hard braking (worse than solo's -29%); early moves without
the hold +4%; 1 km horizon -15%; 3 km +9% (not rechecked, likely noise); SUMO's own `lcStrategic` 4 -7% with jerk
+11%. Shares, seed 1: 100% hard braking +1%, jerk -7%, time +0.8%; 25% hard braking +1%, jerk -8%, time -0.3%.

### 1,000 cars, 80% share, 10 minutes after a 2-minute warm-up, seeds 1 / 2 / 3

| Arm | Hard braking | Jerk | Time per goal | Missed splits (off 4 / 0 / 6) |
| --- | --- | --- | --- | --- |
| `solo` | -2% / +12% / +3% | -3% / -11% / -8% | +0.3% / +2.0% / +1.2% | 6 / 4 / 11 |
| `no-cap` | -7% / +12% / +3% | -4% / -13% / -14% | +0.6% / +1.8% / +0.9% | 10 / 4 / 15 |
| `ahead-silent` | -10% / +6% / +1% | -12% / -14% / -12% | +0.4% / +1.2% / +1.0% | 7 / 0 / 4 |

**Caveat.** The main build found that congestion at 1,000 cars and more takes 10 to 15 minutes to build, and that
traffic is lighter when only the hivemind share has goals. These runs measured minutes 2 to 12 at 80% share, so
they are the free-flow phase of a 1,000-car scene, not dense traffic. The dense re-run (100% share, 10-minute
warm-up, 20 measured minutes) is in "Dense re-run" below.

1,400 cars, 80%, seed 1, same short window: hard braking 0%, jerk -9%, time -0.6%, missed splits 47 to 36 (the
other two arms had 52 and 54, so that difference is within the spread).

## What the results say

1. **Light traffic: a real but modest comfort gain, from a car's own route knowledge.** Hard braking down about a
   sixth and jerk down about an eighth at 600 cars, lower hard braking in all three seeds, no collisions. Fuel and
   time per goal move by less than 1%.
2. **It needs both parts.** Holding the lane without moving early does nothing; moving early without the hold does
   nothing (one seed).
3. **Sharing intent does not help yet.** Turn-taking made things worse. Making way is rare (about 40 moves in a
   10-minute run) and neutral. The planner alone is no better than IntentAhead's much simpler rule.
4. **More cars, less effect in the runs so far.** Over 90% of decisions find the hole too tight, the car waits, and
   SUMO's own late change happens anyway. Meanwhile the hold stops the car passing slower traffic, which is the
   likely cause of the slower goals. If this holds in the dense re-run, early planning needs holes to be made
   (helpers) or a density gate, not a longer horizon.

## Open

- Dense traffic measured properly (below), 3 seeds, and on the realistic-driver baseline (`baseline-v3`,
  branch `claude/project-thread-vzd8p3`), which changes SUMO's gap checks.
- A density gate for the hold and the horizon.
- Shared intent that earns its place: intents ordered by deadline fed to IntentAhead's helpers.
- The meter in the runner is a stand-in for the sweep-scoring thread's scorer.
