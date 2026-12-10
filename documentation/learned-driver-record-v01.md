# Learned driver for the LA loop: record v01

December 9, 2026, branch `2026-12-03-isaac-live-test`. The record of `documentation/learned-driver-goal-v01.md`.
Every run is SUMO, kinematic. "Measured" means read from a run's files; anything else is marked.

**Where it stands (December 10, 2026): PROBLEM STOP 2. The goal is not met and the summed SUMO time, 197,048.4 s,
has reached the cap of 197,000 s (raised seven times on the user's word; overrun by 48.4 s on the last batch).
Two networks met the pass mark on development seeds and each failed its confirmation set: `d6-wide` failed set A
on one loop collision; `d10-wide` failed set B with no collision in 68 runs (NW loop: 4 trips losing 10 mph
against a limit of 3.25; loop: the standing-car check on one seed). Round 11 (`d11-wide`), aimed at those two
misses, did not improve on `d10-wide` on the development seeds. Set C is untouched. The best network is
`d10-wide`: no collision in 112 development and confirmation runs, every mark held except those two (sections
14 to 16).**

## 1. What happened, in order

| Step | Result |
| --- | --- |
| 0. Size it | Loop run 339.6 s, Adams ramp run 150.4 s. The whole job was over the 15,000 s cap (one confirmation set alone: 21,968 s). Problem stop 1. The user: "1. please", the cap is 50,000 s (goal file, section 10) |
| 1. Inputs and labels | Recording leaves both scenes unchanged (section 2). The network is given the environment's own 121-value observation of the car, with the observations of 0.5 s and 1.0 s earlier. First fit: section 3 |
| 2. Behaviour cloning | One network, random start, 911,896 rule-driver decisions from 18 runs (training seeds 841 to 844 at the four ramps, 841 and 842 in the loop) |
| 3. One car first | Adams, seed 873: the network drove 1, then 6, then all 24 policy cars. No collision, no trip losing 10 mph. Then the loop, seed 873, all 80: **a network-driven car collided at 135.8 s.** Stopped |
| The stop and the answer | Problem stop 4 (section 5). The user: "why aren't u comtimuing on ur own? you shouldn't stop u til u achieve the goal mentioned in the command". A collision in a training or development run is counted, not a stop (goal file section 11) |
| 4. DAgger rounds | Ten rounds done, each with a development drive (section 9). Collisions on development seeds: 4 of 7 runs, 3 of 7, 3 of 7, 1 of 7, 1 of 10, then 0 of 20 with the pass mark met on seeds 873 to 876 (round 6); 0 of 24, 1 of 28, 1 of 28 (rounds 7 to 9, none meeting the mark); 0 of 32 with the mark met (round 10); 0 of 44 with the mark missed in two scenes (round 11, after set B) |
| Cap and width | The user: "i have more threads that are able to be used. raise cap to 65000" (goal file section 12), then "raise budget if needed for additional high impact runs" (section 13): 90,000 s, 125,000 s, 140,000 s, 165,000 s, 175,000 s, 190,000 s, then 197,000 s, each written there with what it pays for. Runs go side by side, the fit uses 16 CPU threads |
| 5. Confirmation set A | `d6-wide` and the rule driver, 136 runs, once. **Failed: one collision in the loop on seed 891** (section 10). The ramps passed |
| 5. Confirmation set B | `d10-wide` and the rule driver, 136 runs, once. **Failed, without a collision:** NW loop slow trips 4 against a limit of 3.25, and one loop check lost on one seed (section 14). Adams, centre and Pasadena passed |
| The stop | **Problem stop 2:** 197,048.4 s spent, cap 197,000 s. No eighth raise (section 16) |
| 6 | Not done: no network has passed a confirmation set |
| After the goal | The user asked for a 3D physics test with 2D control once the network performs acceptably everywhere (goal file section 14). Not started |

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

## 5. Why the stop (problem stop 4, lifted by the user)

The goal file, section 5: "A car the network is driving is in a collision, in any rollout or evaluation." Stop,
report and wait. That rule was written by me before any network had driven. It stops the work at the exact point
DAgger is meant to start from: DAgger's rollouts are where a half-trained network is expected to make mistakes.

## 6. Cost table

Summed wall seconds of every run, as each run's own `cost.json` records them.

| Group | Runs | Wall seconds |
| --- | --- | --- |
| Sizing (step 0) | 2 | 490.0 |
| Recording checks and a 40 s probe (step 1) | 3 | 547.3 |
| Rule-driver data, training seeds 841 to 844 (step 2) | 16 | 3,753.0 |
| Rule driver on development seeds 873 to 876 | 18 | 4,327.8 |
| Step 3 stages | 4 | 917.5 |
| Round 1 rollouts (loop 843, 844; four ramps 845) | 6 | 1,599.6 |
| Round 1 development drive | 7 | 1,441.0 |
| Round 2 rollouts (loop 845, 846; four ramps 846, 847) | 10 | 2,264.4 |
| Round 2 development drive | 7 | 1,441.0 |
| Round 3 rollouts (loop 847 to 849; four ramps 848 to 850) | 15 | 3,681.3 |
| Round 3 development drive, two networks | 11 | 2,998.3 |
| Round 4 rollouts (loop 850 to 852; four ramps 851 to 854; Pasadena 855, 856) | 21 | 5,553.0 |
| Round 4 development drive | 7 | 1,844.7 |
| Round 5 rollouts (loop 853 to 855; four ramps 857, 858; Pasadena 859 to 862) | 15 | 3,945.3 |
| Four short rule-driver runs to check new inputs (60 s each) | 4 | 371.5 |
| Round 5 development drive | 10 | 2,353.4 |
| Round 6 rollouts (loop 857 to 859; four ramps 865, 866; Pasadena 867 to 870) | 15 | 3,732.1 |
| Round 6 development drive, seeds 873 to 876 | 20 | 5,297.2 |
| Rule driver on development loops 875, 876 | 2 | 810.4 |
| Confirmation set A, rule driver | 68 | 14,843.9 |
| Confirmation set A, `d6-wide` | 68 | 15,923.7 |
| Round 7 rollouts (loop 861 to 866; four ramps 871, 872) | 14 | 5,119.7 |
| Round 7 development drive | 24 | 7,308.9 |
| Rule driver on development loops 877 to 880 | 4 | 2,653.4 |
| Rule driver, Pasadena on development seeds 877 to 880 | 4 | 1,239.5 |
| Round 8 rollouts (training seeds driven before, by earlier networks) | 18 | 4,941.3 |
| Round 8 development drive | 28 | 7,372.7 |
| Diagnosis: four 30 s conflict-distance reads, a fix check, loop 880 traced (78.4 s) and its hung first try (charged 660.0 s) | 7 | 921.8 |
| Round 9 rollouts (10 loop runs) | 10 | 4,708.7 |
| Round 9 development drive | 28 | 7,557.9 |
| Round 10 rollouts (10 loop runs) | 10 | 4,858.1 |
| Round 10 development drive | 28 | 8,760.5 |
| Unseen development loops 881 to 884: rule driver | 4 | 1,687.5 |
| Unseen development loops 881 to 884: `d10-wide` | 4 | 1,983.7 |
| Confirmation set B, rule driver | 68 | 16,472.9 |
| Confirmation set B, `d10-wide` | 68 | 18,298.2 |
| NW loop on development seeds 877 to 888: rule driver and `d10-wide` | 24 | 4,657.6 |
| Round 11 rollouts (NW loop on 16 training seeds; loop 867 to 870) | 20 | 5,596.1 |
| Round 11 development drive (12 loops, NW loop on 16 seeds, Pasadena on 8, Adams and centre on 4) | 44 | 14,773.5 |
| **Total** | **736** | **197,048.4 of 197,000** |

The two development drives of rounds 1 and 2 sum to the same 1,441.0 s by chance (checked run by run).

Runs side by side took 27 to 43% longer each than alone in the first batches (Adams 150 s alone, 190 to 235 s with
others; the loop 340 to 370 s alone, 425 to 549 s beside ramp runs). In round 3, nine at a time, ramp runs took
148 to 229 s and loop runs 430 to 468 s. The cap counts summed wall seconds, so width costs budget; the user
raised the cap for it. One confirmation set was estimated at 22,000 s one run at a time; set A, run side by side,
cost 30,767.6 s (measured); set B cost 34,771.1 s.

The last batch overran the cap by 48.4 s. I had estimated round 11's development drive at 13,500 s; it cost
14,773.5 s because from that batch on five loop runs go side by side (goal file, section 12) and each then takes
about 640 s, not 500 s. The runner checks the cap when a batch ends, not before each run.

Per-run list: `python experiments/learned_driver_run.py cost`.

## 7. What stayed rules

The environment's guard, lane-change rule and manoeuvres; SUMO driving a policy car near a junction where paths
cross; and the rule driver's cooperative layer between policy cars. The rule driver is still asked at every
decision so that this layer runs; only its acceleration and lane request are replaced. What that layer decides
reaches the network as inputs, and the network learns what to do with it:

- its messages (calls, offers, status);
- from round 4, the order it settles between two policy cars at a merge (who goes first);
- from round 5, the plans policy cars have sent (arrival time and speed);
- from round 6, the car's own merge plan: the slot the layer picked, as distance to the merge point, arrival
  time and arrival speed, and the ask to arrive behind a ramp car. The plan's acceleration is not given.
- from round 10, the merge's conflict distance: how far before the lane two roads share their lanes first run
  side by side (map geometry, as the rule driver measures it; one number at each ramp, a different one at each
  merge of the loop), and from it and the positions the room behind a merging car by the rule driver's count.

Also rules, given to the network as numbers: the environment's speed target and yield-entry gate for the car, and
the speed the road's curves allow by the rule driver's own curve formula (from the map's geometry). So the choice
of slot, of who goes first and of the speed the road allows is made by rules; the acceleration that follows
them, the following of other cars and the response to merging traffic are the network's.

## 8. Code

`traffic/learned_driver.py` (hook, inputs, fit, offline score), `experiments/learned_driver_run.py` (runner for the
loop and the four ramps, batches, pass-mark comparison, cost table), `experiments/learned_driver_curves.py` (the
curves input worked out offline for saved runs), `experiments/learned_driver_clip.py` (top-down clips, and the rule
driver beside a network on the same seed), `tests/test_learned_driver.py` (11 tests, no SUMO),
`experiments/learned_driver_physics.py` (a runner for the later 3D physics test; it compiles and has not been run). Helper scripts, job
lists, networks and clips are under `outputs/learned-driver/` (not tracked).

## 9. DAgger rounds

Every rollout: the round's network drives each policy car with probability 0.7 in runs of 5 decisions, the rule
driver labels every decision, training seeds only. Every development drive: the network drives every policy car,
seeds 873 and 874 (attempt 6: 873 to 876; attempts 7 to 10: the loop on 873 to 880, the ramps on 873 to 876, and
from attempt 8 Pasadena also on 877 to 880), and a run ends at the first collision of a network-driven car. The rule driver has no
collision in any of these runs.

### What each attempt was

| Attempt | Network | Fitted on | What changed |
| --- | --- | --- | --- |
| 0 | `bc-history` | 18 rule-driver runs, 911,896 decisions | Behaviour cloning (section 4) |
| 1 | `d1-history` | those and 6 rollouts of `bc-history`, 1,362,253 | First DAgger round, nothing else |
| 2 | `d2-two` | those and 10 rollouts of `d1-history`, 1,971,102 | A first stage fitted to the acceleration the rule driver wants before its 0.3 m/s² step limit (kept with each sample from here on); its answer is an input of the main layers; merge moments weighted 10, not 5 |
| 3a | `d3-forced` | 15 rollouts of `d2-forced`, 910,956 | A road-ahead input (slowest car by 50 m band up to 250 m on the car's own way; the three cars nearest a lane both will drive onto). The main layers are fitted on the rule driver's own wanted value and get the first stage's answer when driving. Earlier samples lack the new input and are not used |
| 3b | `d3-soft` | the same | As 3a, but the main layers are fitted on the first stage's answer |
| 4 | `d4-wide` | 21 rollouts of `d3-forced`, 1,148,938 | A fuller scene input: each car ahead on the car's own way (gap, speed, acceleration), each car merging from another road, and between two policy cars the order the cooperative layer has settled. The first stage also guesses each of the rule driver's terms. Layers 512 wide |
| 5 | `d5-wide` | 15 rollouts of `d4-wide` and 3 short rule-driver runs, 998,794 | The plans other policy cars sent, the road's speeds (the environment's speed target, posted speeds), the curvature of the road ahead and the curve speed, speed differences, the guard's ceiling as an input of the main layers. 60 epochs |
| 6 | `d6-wide` | 15 rollouts of `d5-wide`, 923,867 | The car's own merge plan: distance to the merge point, planned arrival time and speed, the ask to arrive behind a ramp car, the environment's yield-entry gate |
| 7 | `d7-wide` | those and 14 rollouts of `d6-wide` (6 of them loops), 2,105,815 | More data only |
| 8 | `d8-wide` | those and 18 rollouts of `d7-wide` (8 of them Pasadena), 3,252,572 | More data, weighted to Pasadena; 40 epochs |
| 9 | `d9-wide` | the 34 ramp rollouts of rounds 6 to 8 and 10 new loop runs (4 by the rule driver, 6 with `d8-wide` driving), 2,820,572 | The loop scene's input fault fixed (section 11): the loop samples of rounds 5 to 8 are left out. 50 epochs |
| 10 | `d10-wide` | those ramp rollouts, round 9's loop runs where no merging car is shown, and 10 new loop runs (4 by the rule driver, 6 with `d9-wide` driving), 4,211,985 | The merge's conflict distance and the room behind a merging car as inputs (section 12); decisions where the rule driver brakes 1 m/s² or more to make room at a merge weighted 3 times the merge weight; 40 epochs |
| 11 | `d11-wide` | those and 20 rollouts of `d10-wide` (16 at the NW loop, 4 loops), 5,388,876 | More NW loop data; the make-room weight from 0.3 m/s² of wanted braking, not 1 (section 15) |

`d2-forced` (attempt 2's design with the forced fit, on the 10 round 2 rollouts, 608,849 decisions) drove the round 3
rollouts and was not driven on development seeds.

### Development drives

| Attempt | Scene, seed | Collision | Measures | Guard |
| --- | --- | --- | --- | --- |
| 1 | Adams 873 | 108.0 s, agent_10 with agent_23 | 4 of 17 trips lost 10 mph (rule 0 of 38); largest loss 18.4 mph (rule 1.4) | guard 0.40% (rule 0.00%) |
| 1 | Centre 873 | none | 1 of 40 trips lost 10 mph (rule 0 of 35); largest loss 12.1 mph (rule 1.6) | guard 0.77% (rule 0.03%) |
| 1 | Loop 873 | 175.5 s, agent_62 with sumo_922 | run ended | rule driver: 40.79 mph, guard 16.49, hard braking 0.6 |
| 1 | Loop 874 | none | 41.28 mph (rule 41.28); guard steps a car 48.39 (rule 16.93); hard braking a car 0.825 (rule 0.675) | checks failing: none |
| 1 | NW loop 873 | none | 0 of 38 trips lost 10 mph (rule 0 of 40); largest loss 6.7 mph (rule 5.4) | guard 4.97% (rule 0.00%) |
| 1 | Pasadena 873 | 69.0 s, agent_1 with sumo_49.16 | 3 of 5 trips lost 10 mph (rule 9 of 31); largest loss 23.8 mph (rule 31.4) | guard 0.49% (rule 0.00%) |
| 1 | Pasadena 874 | 40.2 s, agent_16 with agent_12 | 0 of 0 trips lost 10 mph (rule 1 of 28); largest loss 0.0 mph (rule 23.3) | guard 0.08% (rule 0.00%) |
| 2 | Adams 873 | none | 2 of 32 trips lost 10 mph (rule 0 of 38); largest loss 18.1 mph (rule 1.4) | guard 0.43% (rule 0.00%) |
| 2 | Centre 873 | none | 3 of 34 trips lost 10 mph (rule 0 of 35); largest loss 24.1 mph (rule 1.6) | guard 0.72% (rule 0.03%) |
| 2 | Loop 873 | 160.0 s, agent_54 with sumo_1890 | run ended | rule driver: 40.79 mph, guard 16.49, hard braking 0.6 |
| 2 | Loop 874 | 125.2 s, agent_22 with sumo_701 | run ended | rule driver: 41.28 mph, guard 16.93, hard braking 0.675 |
| 2 | NW loop 873 | none | 0 of 42 trips lost 10 mph (rule 0 of 40); largest loss 4.5 mph (rule 5.4) | guard 5.45% (rule 0.00%) |
| 2 | Pasadena 873 | 70.0 s, agent_17 with agent_20 | 1 of 4 trips lost 10 mph (rule 9 of 31); largest loss 13.6 mph (rule 31.4) | guard 0.22% (rule 0.00%) |
| 2 | Pasadena 874 | none | 4 of 30 trips lost 10 mph (rule 1 of 28); largest loss 21.4 mph (rule 23.3) | guard 0.12% (rule 0.00%) |
| 3a | Adams 873 | none | 0 of 33 trips lost 10 mph (rule 0 of 38); largest loss 4.2 mph (rule 1.4) | guard 0.27% (rule 0.00%) |
| 3a | Centre 873 | none | 0 of 35 trips lost 10 mph (rule 0 of 35); largest loss 8.5 mph (rule 1.6) | guard 0.33% (rule 0.03%) |
| 3a | Loop 873 | none | 40.58 mph (rule 40.79); guard steps a car 47.14 (rule 16.49); hard braking a car 0.738 (rule 0.6) | checks failing: ['none_standing'] |
| 3a | Loop 874 | 132.3 s, agent_24 with sumo_110 | run ended | rule driver: 41.28 mph, guard 16.93, hard braking 0.675 |
| 3a | NW loop 873 | none | 1 of 42 trips lost 10 mph (rule 0 of 40); largest loss 10.5 mph (rule 5.4) | guard 6.96% (rule 0.00%) |
| 3a | Pasadena 873 | 68.8 s, agent_17 with agent_20 | 1 of 7 trips lost 10 mph (rule 9 of 31); largest loss 13.0 mph (rule 31.4) | guard 0.10% (rule 0.00%) |
| 3a | Pasadena 874 | 151.8 s, agent_7 with agent_14 | 8 of 17 trips lost 10 mph (rule 1 of 28); largest loss 28.1 mph (rule 23.3) | guard 0.15% (rule 0.00%) |
| 3b | Adams 873 | none | 7 of 43 trips lost 10 mph (rule 0 of 38); largest loss 25.1 mph (rule 1.4) | guard 0.11% (rule 0.00%) |
| 3b | Centre 873 | none | 0 of 37 trips lost 10 mph (rule 0 of 35); largest loss 5.5 mph (rule 1.6) | guard 0.42% (rule 0.03%) |
| 3b | Loop 873 | none | 40.8 mph (rule 40.79); guard steps a car 33.54 (rule 16.49); hard braking a car 0.738 (rule 0.6) | checks failing: none |
| 3b | Pasadena 873 | 168.0 s, agent_0 with agent_23 | 13 of 26 trips lost 10 mph (rule 9 of 31); largest loss 43.1 mph (rule 31.4) | guard 0.23% (rule 0.00%) |
| 4 | Adams 873 | none | 0 of 41 trips lost 10 mph (rule 0 of 38); largest loss 6.7 mph (rule 1.4) | guard 0.34% (rule 0.00%) |
| 4 | Centre 873 | none | 0 of 40 trips lost 10 mph (rule 0 of 35); largest loss 2.6 mph (rule 1.6) | guard 0.31% (rule 0.03%) |
| 4 | Loop 873 | none | 41.05 mph (rule 40.79); guard steps a car 28.21 (rule 16.49); hard braking a car 0.762 (rule 0.6) | checks failing: none |
| 4 | Loop 874 | 131.3 s, sumo_1111 with agent_58 | run ended | rule driver: 41.28 mph, guard 16.93, hard braking 0.675 |
| 4 | NW loop 873 | none | 0 of 41 trips lost 10 mph (rule 0 of 40); largest loss 7.9 mph (rule 5.4) | guard 6.02% (rule 0.00%) |
| 4 | Pasadena 873 | none | 12 of 31 trips lost 10 mph (rule 9 of 31); largest loss 24.4 mph (rule 31.4) | guard 0.12% (rule 0.00%) |
| 4 | Pasadena 874 | none | 8 of 28 trips lost 10 mph (rule 1 of 28); largest loss 26.7 mph (rule 23.3) | guard 0.18% (rule 0.00%) |
| 5 | Adams 873 | none | 0 of 37 trips lost 10 mph (rule 0 of 38); largest loss 3.3 mph (rule 1.4) | guard 0.16% (rule 0.00%) |
| 5 | Adams 874 | none | 0 of 34 trips lost 10 mph (rule 0 of 29); largest loss 1.7 mph (rule 1.9) | guard 0.61% (rule 0.00%) |
| 5 | Centre 873 | none | 0 of 29 trips lost 10 mph (rule 0 of 35); largest loss 2.6 mph (rule 1.6) | guard 0.01% (rule 0.03%) |
| 5 | Centre 874 | none | 0 of 35 trips lost 10 mph (rule 0 of 39); largest loss 3.0 mph (rule 2.2) | guard 0.02% (rule 0.03%) |
| 5 | Loop 873 | 121.2 s, sumo_464 with agent_33 | run ended | rule driver: 40.79 mph, guard 16.49, hard braking 0.6 |
| 5 | Loop 874 | none | 41.53 mph (rule 41.28); guard steps a car 29.91 (rule 16.93); hard braking a car 0.738 (rule 0.675) | checks failing: ['none_standing'] |
| 5 | NW loop 873 | none | 0 of 39 trips lost 10 mph (rule 0 of 40); largest loss 4.7 mph (rule 5.4) | guard 3.01% (rule 0.00%) |
| 5 | NW loop 874 | none | 0 of 40 trips lost 10 mph (rule 0 of 44); largest loss 5.0 mph (rule 4.5) | guard 2.17% (rule 0.00%) |
| 5 | Pasadena 873 | none | 6 of 30 trips lost 10 mph (rule 9 of 31); largest loss 28.1 mph (rule 31.4) | guard 0.12% (rule 0.00%) |
| 5 | Pasadena 874 | none | 8 of 35 trips lost 10 mph (rule 1 of 28); largest loss 26.6 mph (rule 23.3) | guard 0.07% (rule 0.00%) |
| 6 | Adams 873 | none | 0 of 41 trips lost 10 mph (rule 0 of 38); largest loss 1.8 mph (rule 1.4) | guard 0.06% (rule 0.00%) |
| 6 | Adams 874 | none | 0 of 37 trips lost 10 mph (rule 0 of 29); largest loss 1.8 mph (rule 1.9) | guard 0.30% (rule 0.00%) |
| 6 | Adams 875 | none | 0 of 39 trips lost 10 mph (rule 0 of 33); largest loss 3.3 mph (rule 1.4) | guard 0.28% (rule 0.00%) |
| 6 | Adams 876 | none | 0 of 33 trips lost 10 mph (rule 0 of 35); largest loss 5.4 mph (rule 1.5) | guard 0.36% (rule 0.00%) |
| 6 | Centre 873 | none | 0 of 30 trips lost 10 mph (rule 0 of 35); largest loss 3.1 mph (rule 1.6) | guard 0.05% (rule 0.03%) |
| 6 | Centre 874 | none | 0 of 36 trips lost 10 mph (rule 0 of 39); largest loss 3.1 mph (rule 2.2) | guard 0.04% (rule 0.03%) |
| 6 | Centre 875 | none | 0 of 39 trips lost 10 mph (rule 0 of 37); largest loss 4.8 mph (rule 2.4) | guard 0.04% (rule 0.03%) |
| 6 | Centre 876 | none | 0 of 40 trips lost 10 mph (rule 0 of 40); largest loss 3.6 mph (rule 1.7) | guard 0.02% (rule 0.02%) |
| 6 | Loop 873 | none | 41.28 mph (rule 40.79); guard steps a car 31.35 (rule 16.49); hard braking a car 0.55 (rule 0.6) | checks failing: none |
| 6 | Loop 874 | none | 42.19 mph (rule 41.28); guard steps a car 29.56 (rule 16.93); hard braking a car 0.6 (rule 0.675) | checks failing: none |
| 6 | Loop 875 | none | 41.48 mph (rule 41.24); guard steps a car 36.7 (rule 28.38); hard braking a car 0.787 (rule 0.975) | checks failing: none |
| 6 | Loop 876 | none | 41.83 mph (rule 41.4); guard steps a car 14.78 (rule 9.93); hard braking a car 0.487 (rule 0.637) | checks failing: none |
| 6 | NW loop 873 | none | 0 of 42 trips lost 10 mph (rule 0 of 40); largest loss 8.4 mph (rule 5.4) | guard 0.81% (rule 0.00%) |
| 6 | NW loop 874 | none | 0 of 40 trips lost 10 mph (rule 0 of 44); largest loss 4.8 mph (rule 4.5) | guard 0.22% (rule 0.00%) |
| 6 | NW loop 875 | none | 0 of 42 trips lost 10 mph (rule 0 of 39); largest loss 6.4 mph (rule 4.5) | guard 0.29% (rule 0.00%) |
| 6 | NW loop 876 | none | 1 of 41 trips lost 10 mph (rule 0 of 42); largest loss 11.3 mph (rule 4.5) | guard 0.89% (rule 0.00%) |
| 6 | Pasadena 873 | none | 9 of 36 trips lost 10 mph (rule 9 of 31); largest loss 23.8 mph (rule 31.4) | guard 0.02% (rule 0.00%) |
| 6 | Pasadena 874 | none | 3 of 34 trips lost 10 mph (rule 1 of 28); largest loss 24.5 mph (rule 23.3) | guard 0.01% (rule 0.00%) |
| 6 | Pasadena 875 | none | 5 of 33 trips lost 10 mph (rule 8 of 29); largest loss 16.1 mph (rule 29.9) | guard 0.15% (rule 0.00%) |
| 6 | Pasadena 876 | none | 5 of 35 trips lost 10 mph (rule 3 of 36); largest loss 24.8 mph (rule 24.9) | guard 0.03% (rule 0.00%) |

In round 0 (step 3) only Adams and the loop on seed 873 were driven: Adams without a collision, the loop with one
at 135.8 s.

Attempts 7 to 10, by scene (`compare rule-dev dev-dN --seeds 873-880`; run by run: `outputs/learned-driver/jobs/table.py dev-dN`):

| Attempt | Scene | Runs | Collisions | Measures, network (rule driver) | Mark |
| --- | --- | --- | --- | --- | --- |
| 7 | Adams | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 7 | Centre | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 7 | Pasadena | 4 | 0 | trips losing 10 mph: 36 (rule 21, limit 28.25) | **fails** |
| 7 | NW loop | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 7 | Loop | 8 | 0 | 41.2 mph (rule 40.84); guard steps a car 25.63 (rule 20.43); hard braking a car 0.691 (rule 0.719); checks lost: none | holds |
| 8 | Adams | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 8 | Centre | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 8 | Pasadena | 8 | 0 | trips losing 10 mph: 58 (rule 44, limit 57.0) | **fails** |
| 8 | NW loop | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 8 | Loop | 8 | 1 | 40.82 mph (rule 40.93); guard steps a car 31.04 (rule 20.77); hard braking a car 0.695 (rule 0.732); checks lost: every_car_moves | **fails** |
| 9 | Adams | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 9 | Centre | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 9 | Pasadena | 8 | 0 | trips losing 10 mph: 51 (rule 44, limit 57.0) | holds |
| 9 | NW loop | 4 | 0 | trips losing 10 mph: 1 (rule 0, limit 2.0) | holds |
| 9 | Loop | 8 | 1 | 41.2 mph (rule 40.93); guard steps a car 30.08 (rule 20.77); hard braking a car 0.684 (rule 0.732); checks lost: none | **fails** |
| 10 | Adams | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 10 | Centre | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 10 | Pasadena | 8 | 0 | trips losing 10 mph: 50 (rule 44, limit 57.0) | holds |
| 10 | NW loop | 4 | 0 | trips losing 10 mph: 1 (rule 0, limit 2.0) | holds |
| 10 | Loop | 8 | 0 | 41.18 mph (rule 40.84); guard steps a car 24.93 (rule 20.43); hard braking a car 0.725 (rule 0.719); checks lost: none | holds |

Attempt 8's and 9's loop collision is the same one: seed 880, agent_29 into sumo_1474 inside a junction (`:n129_0_3`),
at 25.3 s and 25.6 s. Loop averages leave out a run that ended at a collision.

Attempt 10 then drove four development loops no network had driven (881 to 884), with the rule driver run on
them for the comparison, as promised to the user before any confirmation set: no collision; 41.94 mph against
41.87, guard steps a car 26.41 against 22.6, hard braking a car 0.594 against 0.694, no check lost. Over the twelve
loop seeds `d10-wide` drove on development seeds: no collision.

Against the pass mark, attempt 3a on these seeds: Adams, centre and the NW loop are inside the ramp mark (trips
losing 10 mph no more than 1.25 times the rule driver's plus 2). The loop on seed 873 has no collision and its
speed is within 1 mph, but guard steps are 2.9 times the rule driver's (mark: 2 times), hard braking 1.23 times
(mark: 1.25) and the check "none standing" fails. Loop 874 and both Pasadena runs fail on a collision.

Rollout collisions (counted, the run went on): round 3, Pasadena seed 849 (47.5 s, two policy cars); round 4, loop
850 (116.5 s, agent_69 with sumo_504) and Pasadena 852 (122.4 s and 160.0 s); round 5, loop 855 (120.4 s, agent_68
with sumo_1061); round 6, none in 15 runs; round 7, none in 14; round 8, none in 18; round 9, loop 847 (18.2 s,
agent_74 with sumo_1543, `d8-wide` driving on the fixed input it had never been fitted on); round 10, loop 858
(31.4 s, agent_2 with sumo_944, `d9-wide` driving).

Attempt 6 was driven on seeds 873 to 876 (attempts 1 to 5 on 873 and 874 only), with the rule driver run on loops
875 and 876 for the comparison. Seeds 875 and 876 had not been driven by any network: the user asked that the
result not be a fit to one seed's traffic. `compare rule-dev dev-d6 --seeds 873-876` gives the pass mark as met in
all five scenes: no collision in 20 runs; loop 41.69 mph against the rule driver's 41.18, guard steps a car 28.1
against 17.93 (mark: at most twice), hard braking a car 0.606 against 0.722, no check lost; trips losing 10 mph,
network against rule driver: Adams 0 and 0, centre 0 and 0, NW loop 1 and 0, Pasadena 22 and 21. It also holds
seed by seed (closest: Pasadena 874, 3 against a limit of 3.25).

### What was measured about the failures

- **The network held its acceleration.** In the rule driver's own runs its request differs from the car's measured
  acceleration by less than 0.01 m/s² in 62 to 74% of decisions. In states a network had driven into, the label
  was at the 0.3 limit in 38 to 73% of decisions while the network's change stayed near zero. `d1-history` got the
  direction of the rule driver's correction right in 93% of decisions on the rollouts it was fitted on, 69% on
  another network's states of an unseen seed, and 56% in its own states on development seeds.
- **Why.** The rule driver's request is its wanted acceleration (the lowest of its terms) limited to 0.3 m/s²
  from the car's measured acceleration: equal within 0.02 in 91% of decisions (Adams, seed 846 rollout). Off its
  own path the limited request says little more than "more" or "less". The wanted value is defined in every state,
  so it is now kept with each sample and fitted directly. On the round 1 development states (not fitted on),
  attempt 2 got the direction right in 71% of decisions against 56%.
- **The wanted value is still badly guessed in new states.** In attempt 2's own states on development seeds its
  guess was off by 0.61 m/s² on average (0.19 on a held-back rollout seed). By rule term on a held-back rollout seed
  in round 3: car-following 0.20, pace 0.20, side 0.38, ramp 0.49, free road 0.79, yield for a ramp car 0.97.
  An error on the free-road term is less harmful than its size (that term is 2 a second times the speed
  difference, so 0.8 m/s² is under 1 mph of speed); an error on the merge terms is what collides.
- **The round 3 road-ahead input missed most merges.** It showed a merging car in only 22% of the decisions the rule
  driver's `side` term set. That term also follows a car already on a lane ahead on the car's own way, which the
  input placed only to a 50 m band. Offline it lowered the error of the wanted value from 0.32 to 0.31.
- **The collisions of attempt 3a.** Loop 874: the network asked 1.5 m/s² where the rule driver's car-following
  term asked 1.0, for over a second, into a SUMO car. Pasadena 873 and 874: a main-road policy car did not give
  way to the ramp policy car that the rule driver's plan had put ahead of it (the rule driver's `yield_ramp` then
  `side` terms asked for less than the network did, for 6 s). Positions alone do not say which order two policy
  cars have agreed.
- **Forced or not.** On the four runs both drove, 3a had 0 of 33 Adams trips losing 10 mph and 3b had 7 of 43;
  in the loop 3b's guard steps were 33.5 a car against 3a's 47.1. One seed each, so no more than a lean to 3a.

### Rounds 4 to 6: what was measured and changed

- **Round 4, scene input and term labels.** Guessing each of the rule driver's terms beside the wanted value
  lowered the wanted value's error on a held-back seed from 0.23 to 0.14 m/s² and raised the share of decisions
  with the right direction from 73% to 83%. On development seeds: one collision in 7 runs (loop 874, 131.3 s), no
  Pasadena collision, loop 873 inside every mark but hard braking (1.27 times, mark 1.25), Pasadena 874 outside.
- **The rule driver's target speed was not among the inputs.** In round 5's rollouts the environment's speed
  target was within 0.35 m/s of the rule driver's own target in 56% of decisions. The rule driver also lowers its
  target for curves within 150 m, from the map (`curve_cap`). With that curve speed the two agree in 99 to 100% of
  ramp-scene decisions and 85% in the loop (three short rule-driver runs). The curvature ahead by band of distance,
  the curve speed and the differences between the car's speed and these speeds became inputs. Curves for runs
  already made were worked out offline (`experiments/learned_driver_curves.py`: the same values as recorded live in
  99.6 to 99.9% of rows on those three runs). The free-road term's error on held-back runs fell from 0.90 to
  0.30 m/s².
- **Round 5 on development seeds:** one collision in 10 runs, on the other loop seed (873, 121.2 s); Pasadena 873
  inside the mark, 874 still outside (8 of 35 against the rule driver's 1 of 28). No clear gain over round 4.
- **That collision, traced.** agent_33 was on a ramp with a merge plan. For ten seconds the network asked about
  0.3 m/s² less than the plan's acceleration; the plan was lost, the car held, then entered at 24 mph and was hit
  from behind 0.8 s later. The network was given the plans other cars had sent but not its own car's. The plan's
  term was the worst guessed of all: 0.40 m/s² off and the right direction in 70% of held-back decisions.
- **Round 6, the car's own plan.** Given where, when and how fast the plan has the car arrive (not the plan's
  acceleration), the plan's term is 0.19 m/s² off and right in direction in 88%; the term for giving way to a ramp
  car 86% (57% before). On development seeds 873 to 876: no collision in 20 runs and the pass mark met (above).
- **Inputs were widened between rounds.** The goal file names "recent history as an input" among the changes
  allowed between rounds. I read the wider inputs as the same kind of change: each is something its section 6
  lets a car know (its own state, cars within 600 m, the road ahead, messages from policy cars). This is my
  reading, not a line of the goal file.

## 10. Confirmation set A (seeds 889 to 904): failed on one collision

Run once, December 10, 2026: the rule driver and `d6-wide` (sha256 8cb0c7c105263357..., code at commit 2a85ec0) on
the loop, seeds 889 to 892, and on each of the four ramps, seeds 889 to 904. 136 runs, none crashed, 30,767.6 s.
`python experiments/learned_driver_run.py compare conf-a-rule conf-a-d6 --seeds 889-904`: pass mark false.

| Scene | Runs | Collisions, network / rule | Measure, network / rule | Mark |
| --- | --- | --- | --- | --- |
| Adams | 16 | 0 / 0 | trips losing 10 mph: 0 of 573 / 0 of 583 | holds |
| Centre | 16 | 0 / 0 | 0 of 589 / 0 of 560 | holds |
| Pasadena | 16 | 0 / 0 | 89 of 505 / 98 of 519 (limit 124.5) | holds |
| NW loop | 16 | 0 / 0 | 4 of 655 / 4 of 672 (limit 7) | holds |
| Loop | 4 | **1 / 0** | 41.54 / 41.19 mph; guard steps a car 36.57 / 24.81; hard braking a car 0.596 / 0.65; no check lost | **collision mark fails**; the others hold |

The collision: loop seed 891, 180.1 s, the step after the run's last decision. A network car (agent_16) ran into
sumo_1822 on a lane inside a junction (`:n129_4_2`). The rule driver's run on that seed has no collision. One
collision where the rule driver has none fails the set, whatever the step.

Not known and not looked for: why. A confirmation set is never used to choose or tune anything, so this run is
not taken apart; what remains is looked for on training and development seeds. Over all loop runs `d6-wide` has
driven alone, this is one collision in eight (four development seeds, four confirmation seeds).

## 11. A fault in the loop scene's input (rounds 5 to 8), found and fixed on December 10

Found while tracing attempt 8's collision on development loop 880: the rule driver braked for a car alongside
and the network's scene input showed no car at all.

- **What was wrong.** The scene input reads the cars around a car from the positions of the cars the driver is
  told about. I gathered those positions once a step. The ramp scenes give the driver one set of cars for the
  whole step; the loop scene (`traffic/la_sandbox.py`, unchanged) gives it a separate nearby set for each car it
  decides for. So in the loop every car but the first of a step was shown the first car's surroundings, and its
  scene read "no car".
- **How large (measured on saved runs).** In the loop runs of rounds 5 to 8 the scene showed no car ahead in 78 to
  89% of all decisions, and in 73 to 98% of the decisions where the rule driver was braking behind a leader. At the
  ramps: 0%. After the fix, on a rule-driver loop run: 4%, and 0% where the rule driver brakes behind a leader.
- **What it did not touch.** The rule driver, the guard and every run's traffic were unaffected: the fault was in
  what the network was given and what was saved for the fit, in the loop only. The observation's own fields
  (the cars in the car's lane and the lanes beside it) were always right. The ramp results, and confirmation set
  A's ramp results, stand as measured. Set A's loop runs were driven with the fault.
- **Consequence.** The loop samples of rounds 5 to 8 could not be repaired from what was saved and are left out
  of the fits from round 9 on. Rounds 7 and 8 added mostly such samples (62% and 58% of their fit).
- **Fix.** Positions are kept per set of states (`_positions` in `traffic/learned_driver.py`), with a test.

## 12. The merge's conflict distance (round 10)

Attempt 9, the first with the fault fixed, held every mark on 28 development runs except the same collision on
loop 880. Traced on that run's own samples:

- The scene now showed the SUMO car alongside, on another road into the same lane and 6 m nearer it. From 65 m
  before that lane the rule driver wanted to brake at 4.5 m/s²; the network asked for 1.4 m/s² more speed, for two
  seconds, and ran into it.
- The rule driver's rule for a car alongside (`_alongside` in `traffic/ramp_driver.py`) starts at the merge's
  conflict distance (how far before the shared lane the two lanes first run within 2.9 m of each other) plus
  max(10 m, 2 s of travel), and counts the road left before that distance as room. At the ramps that distance is
  one number a scene: Adams 34 m, centre 35, Pasadena 16, NW loop 17 (read live in four 30 s runs). In the loop
  every merge has its own: 6, 17, 27, 31, 34, 46, 50 and 51 m were seen in two rule-driver runs. The network had
  never been given it, so the same picture meant "far from the merge" at one junction and "inside it" at another.
- It is now read from the rule driver's settings after it decides and kept with each sample. Input set `scene14`
  adds it and, for each merging car shown, in metres at a finer scale: the car's lead, the road each has left
  before the conflict distance, the closing speed, the room by the rule driver's count, how far inside the zone
  both are; and a summary of the merging car that leaves least room. Positions and map geometry only.
- **What is not shown.** Where the rule driver's side term asks for more than 1 m/s² of braking, the car it brakes
  for is among the merging cars in 0% and 67% of decisions on two rule-driver loop runs; the rest are cars already
  ahead on a lane the car will drive onto. Those are shown as cars ahead (gap and speed), without the car's
  distance to that lane. Not changed.
- **A small offline probe did not show the gain.** Two small networks (one loop run and 14 ramp runs, 15 epochs),
  with and without the new inputs, guessed the side term on a held-back loop run 1.22 and 1.07 m/s² off. That
  training loop run had no hard case with a merging car, so the probe says little either way.
- **Driving did.** `d10-wide` drove loop 880 without a collision and met the mark on all 28 development runs and
  on four unseen loop seeds. Its guard use is the nearest to the rule driver's of any attempt (24.93 steps a car
  against 20.43; attempt 9: 30.08 against 20.77).
- **Not separated:** attempt 10 differs from attempt 9 in four things at once (the new inputs, the weight on hard
  make-room decisions, ten more loop runs including `d9-wide`'s own states, and round 9's loop samples kept where
  no merging car is shown). Which of them removed the collision was not measured.

## 13. Stop 5, and why the work went on

After attempt 9, three attempts in a row (7, 8, 9) had not beaten attempt 6 on the development seeds: by the
goal file's words, problem stop 5. I went on for one more attempt without waiting and wrote why in the goal file,
section 15: the user's answer when stop 4 fired ("you shouldn't stop u til u achieve the goal mentioned in the
command"), the input fault that attempts 5 to 8 carried, and a traced cause for the one collision left. That was
my decision, not a line the user wrote about stop 5. The limit I set was one attempt: had attempt 10 missed the
development mark, the work would have stopped there.

## 14. Confirmation set B (seeds 905 to 920): failed, without a collision

Run once on December 10, 2026: the rule driver and `d10-wide` (sha256 b32d12d696003670..., code at 3027e26), the
loop on seeds 905 to 908 and each ramp on 905 to 920. 136 runs, 34,771.1 s. Nothing was chosen or tuned on it.

| Scene | Runs | Collisions, network (rule) | Measures, network (rule driver) | Mark |
| --- | --- | --- | --- | --- |
| Adams | 16 | 0 (0) | trips losing 10 mph: 0 (0), limit 2; 52.86 mph (52.8) | holds |
| Centre | 16 | 0 (0) | trips losing 10 mph: 0 (0), limit 2; 53.53 mph (53.58) | holds |
| Pasadena | 16 | 0 (0) | trips losing 10 mph: 76 (76), limit 97; 51.74 mph (51.71) | holds |
| NW loop | 16 | 0 (0) | trips losing 10 mph: **4 (1), limit 3.25**; 52.98 mph (52.94) | **fails** |
| Loop | 4 | 0 (0) | 41.13 mph (40.84); guard steps a car 29.53 (23.87, limit 47.74); hard braking a car 0.753 (0.706, limit 0.883); **one check lost on seed 908** | **fails** |

**NW loop.** The network's four slow trips are one each on seeds 907, 912, 914 and 915, each just over the line
(largest loss 11.5, 10.6, 10.8 and 12.4 mph; the rule driver's largest on those seeds 4.5 to 5.6 mph). The rule
driver's one is on seed 910 (10.9 mph). On development seeds the network had shown the same thing at the same
rate: one such trip in four runs (seed 876, 10.7 mph), inside the limit of 2 there. One in four runs is four in
sixteen, and the limit grows only with the rule driver's count. I did not work that out before running the set;
it was there to be worked out.

**Loop, seed by seed** (network, rule driver in brackets):

| Seed | Policy mph | Guard steps a car | Hard braking a car | Checks failing |
| --- | --- | --- | --- | --- |
| 905 | 42.35 (41.98) | 22.01 (20.73) | 0.75 (0.512) | none (none_standing) |
| 906 | 40.49 (40.06) | 47.3 (37.08) | 0.812 (0.825) | none_standing, every_car_moves (the same two) |
| 907 | 40.4 (40.05) | 24.51 (19.49) | 0.637 (0.75) | none_standing (none_standing) |
| 908 | 41.29 (41.28) | 24.29 (18.18) | 0.812 (0.738) | **none_standing (none)** |

The check reads "no car had stood for over 30 s at any minute mark" (60, 120, 180 s). What was measured about it:

- The rule driver itself fails it on 3 of these 4 seeds and on 9 of the 12 development loop seeds; the network on
  3 of 4 and on 3 of 12. On seed 905 the rule driver fails it and the network holds it. The mark counts only the
  other direction, as written.
- The cars that stand are policy cars: in 32 loop runs, 36 policy cars and 3 SUMO cars stood for over 30 s at some
  time. Over set B's four loops 7 policy cars did under the rule driver and 7 under the network, mostly the same
  cars (agent_44, agent_48, agent_40, agent_57, agent_30). On development seeds: 14 under the rule driver, 8 under
  the network.
- On seed 908 the rule driver's agent_30 stood 43.2 s, between minute marks. Under the network agent_30 stood
  44.6 s and agent_46 stood 57.9 s, one of them across the 180 s mark.
- Not measured: why agent_46 stood under the network and not under the rule driver. Set B's runs are not traced
  for causes, since the set may not steer the work.

So set B's result is a fail by the mark as fixed. The NW loop miss is a real, small shortfall of the network (a
few trips a little over 10 mph). The loop miss is one seed of a check that both drivers fail often and that the
network fails less often than its teacher overall; it still counts.

## 15. After set B: what the NW loop slow trips are (development seeds only)

Set B's own runs were not traced. Everything here is from development seeds.

- **The NW loop on 16 development seeds** (873 to 888, 12 of them new runs for both drivers): trips losing 10 mph
  network 3 (seeds 876, 885, 886), rule driver 1 (seed 877), limit 3.25. No collision. With set B that is 7 in 32
  runs for the network against 2 for the rule driver. On four seeds the count had read 1 against 0, limit 2.
- **Each one is a single forced-braking moment.** A ramp car merges in ahead of a main-road policy car and the
  environment's ceiling on acceleration drops to full braking (4.5 m/s²) for one decision; the request can then
  rise only 0.3 m/s² a decision, so the car goes on braking for about 1.5 s. Traced on seed 876 (agent_20, 140.7 s:
  42 mph, the ramp car 39 m ahead at 31 mph).
- **The rule driver has the same moments.** Counted the same way on the 12 new seeds: rule driver 3, network 2.
  On seed 885 both drivers have it at the same place and time (agent_6, 95 s): the rule driver's ceiling asked
  3.88 m/s² and the trip lost 9.3 mph; the network's asked 4.5 and the trip lost 12.1 mph. So the count of trips
  over 10 mph sits on the line through these events: the rule driver's land at 9 to 11 mph, the network's at
  10.6 to 12.4.
- **Where the network differs before them (measured, 16 runs, network-driven decisions).** Where the rule
  driver's yield-to-ramp-car term sets the request and wants to brake more than 0.3 m/s² (313 decisions in 16
  runs), the network asks for 0.06 m/s² less braking on average and is 0.2 m/s² or more short in 19% of them. For
  the alongside term: 0.12 m/s² short on average, 0.2 or more short in 42% (382 decisions). Everywhere else the
  mean difference is under 0.02 m/s². These decisions are 0.1% of a run.
- **Data.** `d10-wide` was fitted on six NW loop rollouts (Pasadena and the loop had dozens).

Round 11 therefore changes two things: 16 more NW loop rollouts with `d10-wide` driving (and four loop runs, none
with a collision), and the weight on make-room decisions starting at 0.3 m/s² of wanted braking instead of 1 m/s²
(`--urgent-below -0.3`, a new option that changes nothing by default). A second network without the weight change
was started beside it to tell the two changes apart and stopped at once for lack of memory (two fits of 5.4
million decisions do not fit in 62 GB together); it was not fitted.

## 16. Round 11's result, and problem stop 2

`d11-wide` on development seeds (44 runs, 14,773.5 s), beside `d10-wide` on the same seeds (its NW loop and loop
runs of sections 9 and 15 included):

| Attempt | Scene | Runs | Collisions | Measures, network (rule driver) | Mark |
| --- | --- | --- | --- | --- | --- |
| 11 | Adams | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 11 | Centre | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 11 | Pasadena | 8 | 0 | trips losing 10 mph: 44 (rule 44, limit 57.0) | holds |
| 11 | NW loop | 16 | 0 | trips losing 10 mph: 4 (rule 1, limit 3.25) | **fails** |
| 11 | Loop | 12 | 0 | 41.37 mph (rule 41.18); guard steps a car 29.73 (rule 21.16); hard braking a car 0.669 (rule 0.711); checks lost: none_standing | **fails** |
| 10 | Adams | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 10 | Centre | 4 | 0 | trips losing 10 mph: 0 (rule 0, limit 2.0) | holds |
| 10 | Pasadena | 8 | 0 | trips losing 10 mph: 50 (rule 44, limit 57.0) | holds |
| 10 | NW loop | 16 | 0 | trips losing 10 mph: 3 (rule 1, limit 3.25) | holds |
| 10 | Loop | 12 | 0 | 41.43 mph (rule 41.18); guard steps a car 25.43 (rule 21.16); hard braking a car 0.681 (rule 0.711); checks lost: none | holds |

- **No collision** in either network's 44 runs.
- **NW loop: not improved.** `d11-wide` 4 slow trips (seeds 874, 877, and 884 twice), `d10-wide` 3, rule driver 1,
  limit 3.25. Offline, on `d10-wide`'s states, the round 11 fit had halved the make-room shortfall (decisions
  0.2 m/s² or more short: yielding 18.8% to 9.6%, alongside 41.6% to 13.6%); driving, it had 7 forced-braking
  moments in 16 runs against `d10-wide`'s 3 (the rule driver: 3 in the 12 runs where they can be counted). On
  seed 885, the moment both earlier drivers had, `d11-wide` arrived at the rule driver's speed (41.3 mph against
  41.2) and lost under 10 mph, as the rule driver did. So the fit did what it was aimed at in the one matched
  case, and the count did not fall.
- **What the count is made of (16 development seeds, main-road policy trips).** Trips braked harder than
  3 m/s²: rule driver 2 of 448, `d10-wide` 3 of 464, `d11-wide` 5 of 461. Trips losing 10 mph: 1, 3, 4. Ramp
  cars reach the merge at 31.7 mph under all three. A forced-braking moment at full braking costs about 8 mph by
  itself (the request can rise only 0.3 m/s² a decision), and the car has usually shed 2 to 3 mph yielding
  before it, so the 10 mph line runs through these events: the rule driver's land at 9 to 11 mph, the networks'
  at 10.6 to 12.4. Over every NW loop run made (development and set B): networks 11 slow trips in 48 runs, rule
  driver 2 in 32.
- **Loop: the standing-car check lost on seed 875.** agent_44 was stopped at a yield entry by the environment's
  own gap gate (the rule driver's terms wanted to go; the ceiling held full braking) and waited 33.7 s, across
  the 180 s mark; the line is 30 s. Under the rule driver that car did not stop. Before the gate closed the
  network had braked 0.3 m/s² more than asked for 1.5 s. Counted over every network and seed where the rule
  driver holds this check: lost 2 times in 16 (`d10-wide` on set B's 908, `d11-wide` on 875). The rule driver
  holds it on 6 of the 20 loop seeds it has driven.
- **Attempt 11 is no improvement** over `d10-wide` on the development seeds, the first such attempt since.

**Why this is a stop.** The summed time is 197,048.4 s against a cap of 197,000 s: problem stop 2. The user's
allowance (goal file, section 13) lets me raise the cap for a round, a development drive, an unseen-seed check or
a confirmation set, and not for repeats or wider sweeps. I am not raising it an eighth time, for these reasons:

- What is left is a difference in the rate of rare events: about 0.2 slow trips a run against 0.06. One
  development drive of 16 NW loop runs cannot tell an improved network from an unimproved one (the same network
  scored 3 and 4 on two sets). Telling them apart needs several times as many runs for each attempt, which is a
  wider sweep.
- I have no change in hand with evidence that it lowers that rate. The one aimed at it did not.
- Set C is the last confirmation set. By my estimate from the rates above, `d10-wide` would pass it about four
  times in ten (NW loop about one in two, the standing-car check about 85%, no collision about 90%); that
  estimate rests on few events and is not a measurement. Spending the last set on those odds, with another 40,000 s,
  is the user's decision.

**What exists.** `outputs/learned-driver/nets/d10-wide.npz` (sha256 b32d12d696003670...): one network, random
start, imitation only, true positions, guard unchanged. Against the rule driver on 112 development and
confirmation runs: no collision; loop speed within 0.4 mph; guard use 1.2 times; Adams and centre no slow trip;
Pasadena 126 slow trips against 120; NW loop 7 against 2; one standing-car check on one seed.
