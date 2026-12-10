# Learned driver for the LA loop: record v01

December 9, 2026, branch `2026-12-03-isaac-live-test`. The record of `documentation/learned-driver-goal-v01.md`.
Every run is SUMO, kinematic. "Measured" means read from a run's files; anything else is marked.

**Where it stands (round 3 of DAgger done, round 4 running): no network meets the pass mark on the development
seeds yet. The best so far, `d3-forced`, drives the loop on seed 873 without a collision and matches the rule driver
at the Adams and centre ramps, but still collides in 3 of 7 development runs (loop 874, Pasadena 873 and 874).
23,461.2 of 65,000 s of SUMO time is spent. No confirmation set was touched.**

## 1. What happened, in order

| Step | Result |
| --- | --- |
| 0. Size it | Loop run 339.6 s, Adams ramp run 150.4 s. The whole job was over the 15,000 s cap (one confirmation set alone: 21,968 s). Problem stop 1. The user: "1. please", the cap is 50,000 s (goal file, section 10) |
| 1. Inputs and labels | Recording leaves both scenes unchanged (section 2). The network is given the environment's own 121-value observation of the car, with the observations of 0.5 s and 1.0 s earlier. First fit: section 3 |
| 2. Behaviour cloning | One network, random start, 911,896 rule-driver decisions from 18 runs (training seeds 841 to 844 at the four ramps, 841 and 842 in the loop) |
| 3. One car first | Adams, seed 873: the network drove 1, then 6, then all 24 policy cars. No collision, no trip losing 10 mph. Then the loop, seed 873, all 80: **a network-driven car collided at 135.8 s.** Stopped |
| The stop and the answer | Problem stop 4 (section 5). The user: "why aren't u comtimuing on ur own? you shouldn't stop u til u achieve the goal mentioned in the command". A collision in a training or development run is counted, not a stop (goal file section 11) |
| 4. DAgger rounds | Three rounds done, each with a development drive (section 9). Collisions on development seeds: 4 of 7 runs, then 3 of 7, then 3 of 7 with fewer slowdowns and the first loop run without one |
| Cap and width | The user: "i have more threads that are able to be used. raise cap to 65000" (goal file section 12). Runs go side by side, the fit uses 16 CPU threads |
| 5 and 6 | Not run |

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
| **Total** | **99** | **23,461.2 of 65,000** |

The two development drives of rounds 1 and 2 sum to the same 1,441.0 s by chance (checked run by run).

Runs side by side took 27 to 43% longer each than alone in the first batches (Adams 150 s alone, 190 to 235 s with
others; the loop 340 to 370 s alone, 425 to 549 s beside ramp runs). In round 3, nine at a time, ramp runs took
148 to 229 s and loop runs 430 to 468 s. The cap counts summed wall seconds, so width costs budget; the user
raised the cap for it. One confirmation set is about 22,000 s one run at a time and an estimated 28,000 s side by
side (not measured as a whole).

Per-run list: `python experiments/learned_driver_run.py cost`.

## 7. What stayed rules

The environment's guard, lane-change rule and manoeuvres; SUMO driving a policy car near a junction where paths
cross; and the rule driver's cooperative layer between policy cars: its messages (calls, offers, status) and,
from round 4 on, the order it settles between two policy cars at a merge (a ramp car's plan, or the order a pair
keeps). The rule driver is still asked at every decision so that this layer runs; only its acceleration and lane
request are replaced. From round 4 the network reads that order as an input, so the choice of who goes first
between two policy cars is still made by rules and the network learns what to do with it.

## 8. Code

`traffic/learned_driver.py` (hook, inputs, fit, offline score), `experiments/learned_driver_run.py` (runner for the
loop and the four ramps, batches, pass-mark comparison, cost table), `tests/test_learned_driver.py` (9 tests,
no SUMO). Helper scripts, job lists and networks are under `outputs/learned-driver/` (not tracked).

## 9. DAgger rounds

Every rollout: the round's network drives each policy car with probability 0.7 in runs of 5 decisions, the rule
driver labels every decision, training seeds only. Every development drive: the network drives every policy car,
seeds 873 and 874, and a run ends at the first collision of a network-driven car. The rule driver has no
collision in any of these runs.

### What each attempt was

| Attempt | Network | Fitted on | What changed |
| --- | --- | --- | --- |
| 0 | `bc-history` | 18 rule-driver runs, 911,896 decisions | Behaviour cloning (section 4) |
| 1 | `d1-history` | those and 6 rollouts of `bc-history`, 1,362,253 | First DAgger round, nothing else |
| 2 | `d2-two` | those and 10 rollouts of `d1-history`, 1,971,102 | A first stage fitted to the acceleration the rule driver wants before its 0.3 m/s² step limit (kept with each sample from here on); its answer is an input of the main layers; merge moments weighted 10, not 5 |
| 3a | `d3-forced` | 15 rollouts of `d2-forced`, 910,956 | A road-ahead input (slowest car by 50 m band up to 250 m on the car's own way; the three cars nearest a lane both will drive onto). The main layers are fitted on the rule driver's own wanted value and get the first stage's answer when driving. Earlier samples lack the new input and are not used |
| 3b | `d3-soft` | the same | As 3a, but the main layers are fitted on the first stage's answer |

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

In round 0 (step 3) only Adams and the loop on seed 873 were driven: Adams without a collision, the loop with one
at 135.8 s.

Against the pass mark, attempt 3a on these seeds: Adams, centre and the NW loop are inside the ramp mark (trips
losing 10 mph no more than 1.25 times the rule driver's plus 2). The loop on seed 873 has no collision and its
speed is within 1 mph, but guard steps are 2.9 times the rule driver's (mark: 2 times), hard braking 1.23 times
(mark: 1.25) and the check "none standing" fails. Loop 874 and both Pasadena runs fail on a collision.

Rollout collisions (counted, the run went on): one, in round 3, Pasadena seed 849, 47.5 s, between two policy cars.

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

### Round 4 (running)

A fuller scene input, kept whole with each sample so a later fit can use more or less of it without new runs:
each car ahead on the car's own way in any lane (gap, speed, acceleration, same lane or not), each car merging
from another road (both distances to the shared lane, speed, acceleration), and between two policy cars the
order the rule driver's cooperative layer has settled (section 7). Each of the rule driver's terms is kept too.
21 rollouts with `d3-forced`: loop seeds 850 to 852, four ramps on 851 to 854, Pasadena also on 855 and 856.
