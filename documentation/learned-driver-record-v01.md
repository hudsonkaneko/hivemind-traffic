# Learned driver for the LA loop: record v01

December 9, 2026, branch `2026-12-03-isaac-live-test`. The record of `documentation/learned-driver-goal-v01.md`.
Every run is SUMO, kinematic. "Measured" means read from a run's files; anything else is marked.

**Where it stands: PROBLEM STOP 4 (a car the network was driving was in a collision). Steps 0 to 2 are done and
step 3 stopped at its last stage. 10,035.6 of 50,000 s of SUMO time is spent. No DAgger round was run, no
confirmation set was touched.**

## 1. What happened, in order

| Step | Result |
| --- | --- |
| 0. Size it | Loop run 339.6 s, Adams ramp run 150.4 s. The whole job was over the 15,000 s cap (one confirmation set alone: 21,968 s). Problem stop 1. The user: "1. please", the cap is 50,000 s (goal file, section 10) |
| 1. Inputs and labels | Recording leaves both scenes unchanged (section 2). The network is given the environment's own 121-value observation of the car, with the observations of 0.5 s and 1.0 s earlier. First fit: section 3 |
| 2. Behaviour cloning | One network, random start, 911,896 rule-driver decisions from 18 runs (training seeds 841 to 844 at the four ramps, 841 and 842 in the loop) |
| 3. One car first | Adams, seed 873: the network drove 1, then 6, then all 24 policy cars. No collision, no trip losing 10 mph. Then the loop, seed 873, all 80: **a network-driven car collided at 135.8 s.** Stopped |
| 4 to 6 | Not run |

## 2. Recording leaves the run unchanged (measured)

Seed 841, rule driver, with and without the recording hook:

- Adams: all 74,753 trace rows (time, car, lane, position, speed, acceleration) identical.
- Loop: speed, acceleration and lane of all 2,000 cars over 1,800 steps identical.

## 3. The first fit, and why the network is fitted on the change

The rule driver keeps its request within 0.3 m/s² of the car's measured acceleration (`rate_m_s2`, a jerk limit).
So the request hardly moves from one decision to the next. Measured on seed 841: repeating the car's last request
explains 96% of the request in the loop and 98% at Adams, and a network fitted on the request itself did worse
than that (92% and 87%). "How much of the request it explains" therefore says little.

The network's first output is now the request less the car's measured acceleration (not clamped), and it is
judged on that change. On development seeds 873 to 876, rule-driver runs, offline:

| Scene | Decisions | Share of the change explained | Direction right when the rule driver moved | Mean error, m/s² |
| --- | --- | --- | --- | --- |
| Loop (2 seeds) | 288,000 | 83% | 87% | 0.032 |
| Adams | 161,930 | 59% | 83% | 0.007 |
| Centre | 165,319 | 60% | 90% | 0.013 |
| Pasadena | 171,473 | 56% | 86% | 0.015 |
| NW loop | 150,052 | 75% | 94% | 0.013 |

Without the two earlier observations the same fit explains 73% in the loop and 36 to 65% at the ramps: recent
history helps, as the goal file asked to measure.

Other things measured here:

- The rule driver asked for no lane move in any of the 1.9 million decisions recorded. The lane output has
  nothing to learn from.
- A rule term the earlier logs did not have, `pace` (go no faster than the slowest car within 250 m ahead, in any
  lane), sets the request in 43% of decisions at Adams and 36% in the loop (seed 841). The observation holds the
  nearest cars in the car's own lane and the lanes beside it, not every car within 250 m. Whether that costs
  anything in driving is not measured.

## 4. Step 3: the network drives (development seed 873, network `bc-history`)

| Stage | Collision | Trips losing 10 mph | Largest loss | Policy cars' speed | Guard stepped in | Network's request against the rule driver's, same moment |
| --- | --- | --- | --- | --- | --- | --- |
| Adams, rule driver | none | 0 of 38 | 1.4 mph | 50.1 mph | 0% | |
| Adams, network drives 1 of 24 | none | 0 of 35 | 2.7 mph | 50.0 mph | 0.005% | 0.23 m/s² apart on average |
| Adams, network drives 6 of 24 | none | 0 of 33 | 2.4 mph | 49.8 mph | 0.06% | 0.21 |
| Adams, network drives all 24 | none | 0 of 33 | 4.9 mph | 50.3 mph | 0.3% | 0.20 |
| Loop, rule driver | none | | | 40.8 mph | 16.5 steps a car | |
| Loop, network drives all 80 | **yes, at 135.8 s** | | | not measured (run stopped) | not measured | 0.25 |

**The collision (measured from the run's samples).** `agent_45` was coming off a give-way lane onto a main road.
From 129.5 s on the network asked for 0.3 to 0.5 m/s² more acceleration than the rule driver would have asked at
the same moments, for over 6 s. In the last 2.5 s the rule driver's request was set by its `side` term (a car
alongside on the road being joined) at 0.9 to 1.3 m/s²; the network asked 1.4 to 1.8, which is its own measured
acceleration carried on. The environment's guard allowed up to 1.76 and did not step in. The car reached 30 mph
and hit SUMO car `sumo_714` inside junction `n129`. The rule driver's own run of this seed has no collision.

**What it shows.** Offline the network was 0.01 to 0.03 m/s² from the rule driver. As soon as it drove, it was
0.20 to 0.25 apart, at Adams with a single car too. A small error carries the car into a state the rule driver
never produced, where the network mostly repeats its own acceleration and the rule driver would be pulling back
by the full 0.3 a step. That is the known weakness of behaviour cloning and the thing the DAgger rounds of step 4
exist to fix. It also shows the guard does not cover a merge into crossing traffic: my estimate of about 90% for
"no collision, because the guard stays" was wrong on the first loop rollout.

Not known: whether DAgger removes it. No round was run.

## 5. Why the stop

The goal file, section 5: "A car the network is driving is in a collision, in any rollout or evaluation." Stop,
report and wait. That rule was written by me before any network had driven. It stops the work at the exact point
DAgger is meant to start from: DAgger's rollouts are where a half-trained network is expected to make mistakes.

## 6. Cost table

| Group | Runs | Wall seconds |
| --- | --- | --- |
| Sizing (step 0) | 2 | 490.0 |
| Recording checks and a 40 s probe (step 1) | 3 | 547.3 |
| Rule-driver data, training seeds 841 to 844 (step 2) | 16 | 3,753.0 |
| Rule driver on development seeds 873 to 876 | 18 | 4,327.8 |
| Step 3 stages | 4 | 917.5 |
| **Total** | **43** | **10,035.6 of 50,000** |

Runs side by side took about 40% longer each than alone (Adams 150 s alone, 210 to 235 s with five others; the
loop 340 s alone, 533 to 549 s beside six ramp runs; three Adams runs together: 215 s each). The cap counts summed
wall seconds, so width costs budget. At these rates one confirmation set is 22,000 s one run at a time (about 6
hours of clock) or about 31,000 s six wide.

Per-run list: `python experiments/learned_driver_run.py cost`.

## 7. What stayed rules

The environment's guard, lane-change rule and manoeuvres; SUMO driving a policy car near a junction where paths
cross; and the rule driver's messages between policy cars (calls, offers, status): the rule driver is still asked
at every decision so that these go out, and only its acceleration and lane request are replaced.

## 8. Code

`traffic/learned_driver.py` (hook, inputs, fit, offline score), `experiments/learned_driver_run.py` (runner for the
loop and the four ramps, batches, pass-mark comparison, cost table), `tests/test_learned_driver.py` (8 tests,
no SUMO). Networks: `outputs/learned-driver/nets/bc-full.npz`, `bc-history.npz` (not tracked).

## 9. What the user has to decide

Nothing more is run until the user answers. The choices, with my recommendation first:

1. **Go on with DAgger; a collision during training and development runs is counted and reported, not a stop.**
   The pass mark is unchanged: no collision at confirmation where the rule driver has none. A run still ends at
   its first collision. If a network still collides on development seeds after three rounds, that is the "three
   attempts with no improvement" stop.
2. **Stop the learned driver here** and report the copy as: drives the Adams ramp like its teacher, collides in
   the loop.
