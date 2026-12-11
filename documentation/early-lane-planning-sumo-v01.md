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

## Recommendation

- Early lane change: use IntentAhead's rule. Keep this planner as the test bench for horizon, hole size and hold
  (`experiments/early_lanes_run.py` arms), not as the shipped layer.
- No hold in dense traffic. Gate the hold (and the pin in IntentAhead) on local speed or density before it ships.
- Re-validate on `baseline-v3` through `experiments/sumo_sweep.py` (every car has goals), 3 seeds, 20 minutes
  after a 10-minute warm-up, at 600 / 1,000 / 1,400 cars.

## Open

- Why the hold raises missed splits in dense traffic (trace the cars that miss).
- Dense results on 3 seeds and on `baseline-v3`, which changes SUMO's gap checks.
- A density gate for the hold.
- Shared intent that earns its place: intents ordered by deadline fed to IntentAhead's helpers.
- The meter in the runner is a stand-in for the sweep-scoring thread's scorer.
