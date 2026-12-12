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
  how far the lane leads on, measured from the car.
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

All numbers are after the distance fix (SUMO's `getBestLanes` measures how far a lane leads on from the start of
the car's lane, not from the car; found by the SUMO-base thread; deadlines were overstated by up to kilometres
before it). Drivers are the old SUMO driver set, not `baseline-v3`, which became the default afterwards (PR 130):
the numbers show mechanisms and are not comparable with runs on the new baseline.

### Light traffic: 600 cars, 80% share, 10 minutes after a 2-minute warm-up, seeds 1 / 2 / 3 (change against off)

| Arm | Hard braking | Jerk | Fuel | Time per goal | Collisions |
| --- | --- | --- | --- | --- | --- |
| Planner, each car alone (`solo`) | -25% / -7% / -17% (mean -16%) | -18% / -9% / -18% (mean -15%) | -0.8% / -0.7% / -0.8% | +0.2% / +0.7% / +0.1% | 0 |
| IntentAhead's first-comfortable-hole change (`ahead-silent`) | -33% / -21% / -24% (mean -26%) | -15% / -7% / -19% (mean -13%) | -1.0% / -0.9% / -0.9% | -0.5% / -0.1% / -0.1% | 0 |
| Hold alone, no early move (`hold-only`) | +2% / -5% / +7% (mean +1%) | mean 0% | about 0 | -0.2% / +0.5% / +0.4% | 0 |

Off, absolute: 82 / 71 / 69 hard-brake steps and 111 / 109 / 112 jerk steps per car-hour, 6.69 / 6.67 / 6.68 L per
100 km, 50.9 / 50.9 / 51.5 mph. Missed splits: 0 in off in all three seeds and 0 to 1 in every arm, so this density
cannot show a gain there. The noise check (one car nudged once, seed 1) moved hard braking by 1%.

Before the fix, seed 1 only (directions, not sizes): the shared planner with turn-taking did worse than solo (-12%
against -29% hard braking); making way was rare (about 40 moves in a run) and neutral; early moves with no hold
gave no gain; SUMO's own `lcStrategic` 4 gave -7% hard braking with jerk +11%.

### Dense traffic: 1,000 cars, 100% share, 20 minutes after a 10-minute warm-up, seed 1

Congestion at 1,000 cars takes 10 to 15 minutes to build and is lighter when only a share of cars have goals (the
main build's finding), hence this setup. Speed in off falls from 47 to 37 mph over the run.

| Arm | Hard braking | Jerk | Fuel | Time per goal | Missed splits (off 104) | Completed goals (off 3,129) |
| --- | --- | --- | --- | --- | --- | --- |
| `solo` (6 km, hold on) | -8% | -28% | -0.6% | +0.3% | **174** | 3,043 |
| `solo-no-hold` | -6% | -6% | -0.5% | +0.3% | 105 | 3,163 |
| `solo-1km` (hold on) | -1% | -12% | +0.4% | -0.5% | **159** | 3,028 |
| `ahead-silent` (40 s pin after a move) | -3% | -7% | +0.2% | -0.3% | 117 | 3,048 |

0 collisions and 0 teleports in every run. One seed: sizes are not established, the direction on missed splits is
large enough to act on.

## What the results say

1. **Light traffic: a real comfort gain from a car's own route knowledge.** Hard braking and jerk down by a sixth
   to a quarter in all three seeds, fuel down just under 1%, no collisions.
2. **This planner does not beat the simpler rule.** IntentAhead's "change at the first comfortable hole, then keep
   the lane 40 s" cuts hard braking more (-26% against -16%) and costs no time; the planner's roomier hole and
   longer hold cost 0.4% in time per goal. The simpler rule should be the default early lane change.
3. **It needs both parts in light traffic.** Holding the lane without moving early does nothing; moving early
   without holding did nothing (pre-fix, one seed).
4. **In dense traffic the hold is the problem.** With speed-gain and keep-right changes off for every car that has
   a need within 6 km, missed splits rose by two thirds (104 to 174); without the hold they did not rise (105) and
   more goals were completed than in off. The hold is also where the jerk gain comes from (-28% against -6%). A
   shorter horizon does not fix it (159). The cause is not traced; the working guess is that held cars stop
   reshuffling, so holes stop appearing next to the cars that need them.
5. **Sharing intent has not earned its place.** Turn-taking hurt and making way was neutral. In dense traffic over
   90% of decisions find the hole too tight, so the car waits and SUMO's own late change happens anyway: there the
   gain has to come from holes being made (IntentAhead's helpers and its guarded late manoeuvre), not from more
   planning.

## Recommendation after round 1

- Early lane change: use IntentAhead's rule. Keep this planner as the test bench for horizon, hole size and hold.
- Re-validate on `baseline-v3` through `experiments/sumo_sweep.py`: done in round 2 below.

## Round 2: the simple rule on the new baseline, with and without the pin, and gated (December 11 to 12)

Hudson chose "validate the simple rule, gated". Arms in `traffic/sumo_lanes.py`, all IntentAhead's early change
with no helpers: `EarlyChangeNoPin` (no pin), `EarlyChange` (40 s pin), `EarlyChangeGated` (pinned only while the
car's own speed over its lane's limit, smoothed over 10 s, is 0.8 or more).

On whether a gate invalidates results (Hudson's question): it does not if it is part of one fixed rule. The gate
reads only the car's own speedometer and its lane's limit, never the run's car count or share; the same rule and
threshold run in every cell; the threshold was fixed before the validation seeds (0.8, set beforehand: the one
tuning seed, seed 11, was too noisy to tune on, so nothing was fitted); and the ungated arms are reported beside
it. What would invalidate results is choosing the threshold per density, or on the seeds it is scored on.

Setup: `experiments/sumo_sweep.py cell`, `baseline-v3` drivers, every car has goals, 80% share, hivemind cars are
the uniform AV type (`traffic.driver_traits:UniformAV` before the layer), base arm `av-off` (the same AV cars, no
layer), 30 minutes with scores from minute 10, validation seeds 1 / 2 / 3. Hard braking is about 1 step per
car-hour on this baseline in every arm, so it is no longer a useful score.

### 600 cars

| Arm | Hivemind missed exits | Time per goal (matched) | Jerk | Fuel | Regular cars' missed exits |
| --- | --- | --- | --- | --- | --- |
| `av-off` | 48 / 44 / 42 | | 109 / 121 / 115 per car-hour | 7.39 / 7.36 / 7.43 L per 100 km | 26 / 10 / 12 |
| No pin | 33 / 32 / 46 (mean -17%) | -1.2% / +2.0% / +0.2% | -1% / -7% / 0% | -0.1% / +0.7% / +0.3% | 14 / 18 / 22 |
| Pin | 29 / 50 / 31 (mean -18%) | -2.5% / +1.3% / -1.3% | -1% / -9% / -6% | -0.9% / -0.1% / -0.7% | 7 / 21 / 14 |
| Gated | 38 / 47 / 42 (mean -5%) | -0.6% / +3.2% / -0.5% | -4% / 0% / +6% | -0.1% / +1.0% / +0.6% | 18 / 13 / 18 |

### 1,000 cars (busy: 36 mph in `av-off`)

| Arm | Hivemind missed exits | Time per goal (matched) | Jerk | Fuel | Regular cars' missed exits |
| --- | --- | --- | --- | --- | --- |
| `av-off` | 130 / 123 / 143 | | 117 / 118 / 126 per car-hour | 8.06 / 8.27 / 8.18 L per 100 km | 24 / 21 / 22 |
| No pin | 111 / 110 / 125 (mean -13%) | +4.8% / -2.4% / +1.6% | -6% / -3% / -14% | +1.4% / -1.2% / +0.2% | 29 / 34 / 39 |
| Pin | 116 / 106 / 114 (mean -15%) | +5.6% / +2.0% / +3.4% | -6% / -4% / -4% | +1.5% / -0.4% / -0.4% | 38 / 29 / 31 |
| Gated | 112 / 109 / 107 (mean -17%) | +2.8% / -1.3% / +1.2% | -7% / -2% / -2% | +1.5% / -0.3% / +1.1% | 38 / 21 / 27 |

Collisions: 0 to 3 events a run in every arm including `av-off`, all side contacts at 0 to 1 m/s inside junction
n104 (the standing-queue map problem the driver-traits thread reported; fixed later on the main branch, network
la-sandbox-net-02, which these runs do not have). The one collision elsewhere is a start-up one: seed 3, cars
sumo_348 into sumo_344 on w9000000007_3 at 2.3 to 2.4 s, at 600 and 1,000 cars, in every arm including `av-off`
(two cars placed too close for their speeds). No layer adds a collision.

### What round 2 says

1. **Early lane changes cut hivemind missed exits by about a sixth** on the new baseline: lower in all three seeds
   for every variant at 1,000 cars, in two of three at 600.
2. **They do not make goals faster.** Time per goal is unchanged at 600 cars and 1 to 4% slower at 1,000. The pin
   is the worst on time (slower in all three seeds at 1,000 cars).
3. **Part of the gain is moved onto regular cars at 1,000 cars**: their missed exits rise from 67 to 86-102 over
   the three seeds (200 regular cars), while hivemind cars' fall from 396 to 328-346 (800 cars). All cars
   together: 463 to 414-448, a 3 to 11% fall.
4. **The gate works as designed but is not needed.** Gated and no-pin are the same within the spread; the pin does
   not raise missed exits on this baseline (the dense finding on the old drivers came from the planner's much
   longer hold). Dropping the pin is the simpler rule with the same result.

### Starting the early change later (tuning seed 11 only, not validated)

Changing as early as possible parks cars in the exit lane kilometres ahead, behind slower traffic. `EarlyChangeFrom60`
and `EarlyChangeFrom30` (no pin) start the early change only inside 60 s or 30 s of slack.

| Cars | Arm | Hivemind missed exits (`av-off` 56 at 600, 133 at 1,000) | Time per goal |
| --- | --- | --- | --- |
| 600 | From first sight / 60 s / 30 s | 43 / 40 / 59 | +0.8% / +1.0% / +1.8% |
| 1,000 | From first sight / 60 s / 30 s | 109 / 107 / 102 | +3.0% / +1.8% / +1.4% |

On that one seed, 60 s looked like it kept the fall in missed exits at half the time cost. **It did not hold up
on the validation seeds 1 / 2 / 3:**

| Cars | Arm | Hivemind missed exits | Time per goal |
| --- | --- | --- | --- |
| 600 | `av-off` / from first sight / from 60 s | 48 / 44 / 42, 33 / 32 / 46, 53 / 53 / 50 | from 60 s: -1.3% / +2.7% / +0.5% |
| 1,000 | `av-off` / from first sight / from 60 s | 130 / 123 / 143, 111 / 110 / 125, 126 / 120 / 115 | from 60 s: +6.6% / +0.7% / +0.7% |

Starting later loses most of the missed-exit gain (worse than off at 600 cars) and is no faster. The early change
should start when the need is first seen. The tuning-seed result was noise, which is the reason single-seed leads
are not acted on here.

## Open

- Why the hold raises missed splits in dense traffic (trace the cars that miss).
- Dense results on 3 seeds and on `baseline-v3`, which changes SUMO's gap checks.
- A density gate for the hold.
- Shared intent that earns its place: intents ordered by deadline fed to IntentAhead's helpers.
- The meter in the runner is a stand-in for the sweep-scoring thread's scorer.
