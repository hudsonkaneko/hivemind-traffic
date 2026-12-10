# Learned driver for the LA loop: record v01

December 9, 2026, branch `2026-12-03-isaac-live-test`. The record of `documentation/learned-driver-goal-v01.md`.
Every run is SUMO, kinematic.

**Where it stands: PROBLEM STOP 1 (step 0's estimate is over the cap). No network was trained and no network
drove a car. 490.0 of 15,000 s of SUMO time is spent.**

## 1. Step 0: the two sizing runs

Rule driver `rule:hivemind-v20-ramp`, seed 841, 180 s of traffic each, run one after the other on an idle machine,
below-normal priority.

| Run | Wall seconds | What it showed |
| --- | --- | --- |
| Loop scene, 2,000 cars, 80 policy cars | 339.6 | 175 ms a step, 0.57 of real time, 21.9 s to build. No contact, no teleport. Policy cars 41.0 mph, SUMO's 43.9. Six of the seven checks hold; "no car had stood for over 30 s at a minute mark" fails for the rule driver (one policy car, `agent_61`, stood 61.3 s). Guard steps 26.3 a car of 1,800, hard-braking events 0.68 a car, 0.17 merges a car, 0 lane changes |
| Adams ramp scene, 1,500 cars, 24 policy cars | 150.4 | No collision, 11 ramp passes, slowest 44.5 mph, no guard override |

The loop ran faster than the goal file's given value (264 ms a step, about 60 s to build, from a 20-minute run of
seed 1). The other three ramp scenes were not timed; the estimate below takes Adams's time for them (unverified).

Files: `outputs/learned-driver/size/loop-s841/` (`summary.json`, `cost.json`),
`outputs/live-loop/learned-driver/size/adams-s841/` (`totals.json`, `trace.json`) and
`outputs/learned-driver/size/adams-s841/cost.json`. The coordination record's start entry names
`--dir ../learned-driver/size` for the Adams run; the command run used `--dir learned-driver/size`, which is why
its trace is under `outputs/live-loop/`.

## 2. The estimate, and why it is over the cap

The cap counts the sum of every run's wall seconds. Runs side by side do not lower that sum.

| Part | Runs | Seconds |
| --- | --- | --- |
| **Step 5, one confirmation set, as the goal file fixes it:** loop on 4 seeds and each of 4 ramp scenes on 16 seeds, network and rule driver | 8 loop, 128 ramp | **21,968** (2,717 + 19,251) |
| Step 0, spent | 1 loop, 1 ramp | 490 |
| Step 1, the same two runs with recording on | 1 loop, 1 ramp | 490 |
| Step 2, rule-driver data on 4 of the 32 training seeds at each ramp and 2 in the loop (my smallest plan) | 2 loop, 16 ramp | 3,086 |
| Step 3, one car, six, all 24 at Adams and all 80 in the loop, with the rule driver's own runs of seed 873 | 2 loop, 4 ramp | 1,281 |
| Step 4, rule driver on 4 development seeds at each ramp and 1 in the loop | 1 loop, 16 ramp | 2,746 |
| Step 4, one DAgger round: rollouts as step 2, then the development runs | 3 loop, 32 ramp | 5,832 |
| **Whole job with one DAgger round and one confirmation set** | | **about 35,900** |
| The same with three rounds | | about 47,600 |

One confirmation set alone is 21,968 s, 1.46 times the 15,000 s cap, before any training. For the set alone to
fit, a ramp run would have to take 96 s or less; Adams took 150.4 s. Each further confirmation set (B, C) would
add about 22,000 s.

The cap was my proposal in the goal file. I set it before timing a ramp run and without totalling step 5's 128
ramp runs. That was my error, not a property of the method.

## 3. What was built before the stop (no SUMO time)

- `traffic/learned_driver.py`: the hook in front of the rule driver's `decide` (the rule driver is always asked,
  so its messages between cars stay rules; each decision is kept as a sample; the network's answer replaces the
  rule driver's for the cars and moments chosen), the network's inputs (the environment's own 121-value
  observation of the car; variants without its last acceleration and request, and with 0.5 s and 1.0 s of
  history), the fit (PyTorch, CPU, random start, AdamW, 30 epochs, batch 1,024) and an offline score.
- `experiments/learned_driver_run.py`: one runner for the loop and the four ramp scenes (the ramp's lengths are
  read from its network, as the scratch scripts behind section 41 of the slowdowns note did), batches, the pass
  mark of the goal file as a comparison, and the cost table.
- `tests/test_learned_driver.py`: 7 tests pass. They use no SUMO.

**Not checked:** the runner has not been run against SUMO. Whether recording leaves a run unchanged, whether the
121-value observation carries what the rule driver uses, and whether history is needed are all still open (step 1).

Settled by reading the code, without a run: a network can be put in front of the driver in both scenes with no
edit to a protected file (the scene's driver object gets a new `decide`, as `experiments/live_merge_check.py`
already does for its decision log), and the network can drive some policy cars while the rule driver drives the
rest.

## 4. Cost table

| Run | Wall seconds |
| --- | --- |
| `size/loop-s841` | 339.6 |
| `size/adams-s841` | 150.4 |
| **Total** | **490.0 of 15,000** |

## 5. What the user has to decide

Nothing more is run until the user answers. The choices, with my recommendation first:

1. **Raise the cap to 50,000 s and keep everything else.** Covers three DAgger rounds and one confirmation set
   with a little room; a second confirmation set would need about 22,000 s more and a new yes. With ramp runs
   eight at a time the clock time is far less than the sum (not measured: side-by-side runs may each take longer).
2. **Shrink the confirmation set to 4 seeds at each ramp and 2 in the loop, and raise the cap to 30,000 s.** One
   set then costs about 6,200 s. The price: about 125 Pasadena trips a driver in place of about 500, so the
   10 mph mark there is decided on a few trips.
3. **Stop the learned driver here.**
