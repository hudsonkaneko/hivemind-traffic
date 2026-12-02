# Why the nearby cars brake on the I-110 rows

Decision v17-9, answered "Yes, analyze" (December 2, 2026). The question was which lane each braking car is in, how
close it is to a lane end, and whether a car changes lanes in front of it, to tell whether these rows are ours to fix
or a question about the simulator and the check.

All SUMO 1.27.1, from saved runs only. Nothing was simulated, nothing was charged (0 s; 19.0 s of study time left),
and no gate, verdict or recorded result changed. The runs are expert v11's study-01 runs
(`outputs/highway-merge-v16/benchmark/study-01/`). Rows 70 and 84 are cross-checked against Phase B's v11 reruns with
A1's braking log.

## The result

Six I-110 study rows fail the nearby-braking check. Each has 18 failing samples: a nearby car below −3 m/s² inside
the graded window. **Every one of those cars is a SUMO car. None is one of ours.**

| Row | Braking car | Its lane | From our car (front to front) | Speed before → after | What makes it brake |
|---|---|---|---|---|---|
| 70 | main_2 (IDM, attentive) | sb3_2 / sb4_1, through | 66 and 125 m ahead | 16.81 → 16.47, 16.97 → 16.61 | SUMO's no-overtaking-on-the-right rule |
| 84 | main_2 (IDM, balanced) | sb3_1, through | 105 m behind | 16.67 → 16.22 (4 times) | SUMO's no-overtaking-on-the-right rule |
| 392 | main_3 (IDM, balanced) | sb3_2, through | 118 m ahead | 16.69 → 16.39 | SUMO's no-overtaking-on-the-right rule |
| 406 | main_10 (IDM, attentive) | sb2_2, through | alongside, one car length ahead | 16.67 → 16.36, 16.70 → 16.39 | SUMO's no-overtaking-on-the-right rule |
| 294 | main_2 (IDM, attentive) | sb3_1, through | 65 m behind | 12.52 → 12.07, 12.51 → 12.17 | most likely SUMO's merge cooperation with SUMO's own ramp car |
| 266 | ramp_0 (IDM, balanced) | sb3_0, ends 133 m ahead | 33 m ahead, same lane | 16.01 → 12.86 over 0.7 s | merging behind **our agent_2**, which passes it at 18 m/s |

**Four rows (70, 84, 392, 406): SUMO's rule against overtaking on the right.** SUMO forbids a car to pass a car in
the lane to its left on the right side, unless traffic is "congested". It counts a car as congested when its speed is
under 60 km/h (16.67 m/s). Here is what the braking car does:

- It reaches 60 km/h behind a car in the lane to its left that has a lower top speed.
- SUMO gives it a speed advice not to pass that car.
- It brakes for one 0.1 s step, by up to 4.5 m/s², and drops below 60 km/h.
- Now counted as congested, it speeds up again, and the cycle repeats every 1 to 1.5 s.

The pattern shows across the six braking cars: 33 of their 37 hard-braking episodes over the whole run start at
16.67–16.97 m/s.
- Row 406: 11 drops from 0.6 s to 10.7 s.
- Row 84: 10 drops from 9.3 s to 22.2 s.
- Row 70: 6 drops.

The car it may not pass is a SUMO car with a top speed 0.54 m/s lower than its own:
- row 70: main_4, 23–25 m ahead;
- row 392: main_6, 18 m ahead;
- row 406: main_9, 8–9 m ahead.

On row 84 that car is out of our cars' view (see below). On all four rows, none of our cars is in that lane within
150 m ahead. On rows 70 and 84, A1's log puts the braking car's own leader about 105 m or more away, or finds none
within 200 m.

On three of the four rows, no car changes into the braking car's lane within 3 s of a sample. On row 84, our graded
car's own merge into main_2's lane, 100 m ahead of it, falls within 3 s: it starts at 21.6 s and SUMO logs it at
23.1 s. main_2's drops at 16.67 m/s run the same way from 9.3 s on, before and after that merge starts.

**Row 294: braking below 60 km/h, most likely SUMO's merge cooperation.** main_2 is the main-road car behind the gap
our car (agent_4) merges into, 65 m behind it.
- At 13.8 s it brakes at −4.5 m/s² for 1.1 s, from 16.52 to 11.57 m/s.
- It then holds about 12.5 m/s. The graded samples are two more drops from there, at 19.1 and 19.5 s.
- Its leader is about 70 m ahead, and no lane change is logged near it at 13.8 s.
- Near the graded drops, the only lane change is our agent_0's merge into the same lane at 19.5 s, 134 m ahead of
  main_2. It merges in front of main_6, 37 m behind it then (SUMO logs a 35.8 m follower gap), not in front of main_2.

SUMO's ramp car ramp_2 merges into main_2's lane at 22.8 s. Its follower then is at 12.34 m/s, main_2's held speed.
When a merging car is blocked by the car behind its target gap, SUMO asks that car to slow, often by a full 4.5 m/s²
step (`informFollower`). That matches what main_2 does. **This is likely, not proven:** ramp_2 is out of our cars'
view from 6.2 to 21.3 s.
- **Bounded by the speeds seen** (8.5–15.2 m/s): at 13.7 s its front is 0.4 to 24 m ahead of main_2's front, in the
  lane to main_2's right.
- **Bounded only by its top speed:** anywhere from 17 m behind to 42 m ahead.

Our cars can't be the ones asking. They run with lane-change mode 0, and SUMO applies the mode before it asks a
follower to slow.

**Row 266: SUMO's ramp car slows to merge behind one of our other cars.** ramp_0 is first in the ending lane sb3_0,
133 m from its end and 33 m ahead of our graded car.
- At 20.3 s, our agent_2 (a main-road car of our fleet, not the graded car) comes up beside it at 18.0 m/s, against
  ramp_0's 16.0. That puts agent_2's front 1.6 m behind ramp_0's rear, in the lane ramp_0 must move into.
- On the next step ramp_0 brakes at −4.5 m/s² for 0.7 s, down to 12.9 m/s, and holds about 13 m/s.
- It then brakes at −1.9 m/s² from 21.9 to 23.5 s. agent_2 is fully past it at 22.7 s.
- At about 23.6 s it starts moving across behind agent_2. SUMO logs its lane change at 25.0 s.

SUMO doesn't log why a car slows to merge, so that it slows for agent_2 is read from the timing. This row is the one
that involves our fleet. Its graded car also fails on its own: jerk 29.3 m/s³, speed match 0.80, and two per-car
gates.

## What-if on the same traces (sizing only, not a prediction)

Each graded car is re-graded under option 1 with its nearby-braking samples left out. No gate changes.
- **Rows 70, 84, 294, 392 and 406:** the car passes every other check (no stop, jerk at most 3.0 m/s³, no override,
  speed match 1.0). This check is the only gate each of those rows fails.
- **Row 266:** the car still fails.

On these traces, expert v11 would pass 230 of the 240 study merge rows instead of 225. That's an upper bound, not a
forecast. Without SUMO's rule the background traffic would move differently, and only a run can say what then
happens.

## What it means

- **Five of the six rows aren't ours to fix by driving.** They fail because a SUMO car brakes for a SUMO reason: a
  rule between SUMO cars on four rows, and most likely a SUMO ramp car's merge on one. The braking car is 5 to 125 m
  from ours.
  - The check takes the nearest car in each of the three lanes, at any distance, whatever that car is reacting to.
  - So it counts braking our car didn't cause.
- **The 60 km/h rule bites because of the speed cap.** These episodes cap the main road at 18 m/s (64.8 km/h), just
  above 60 km/h, and the background cars' preferred speeds (16.9–18 m/s) straddle it.
  - With a cap at or under 60.1 km/h, SUMO would count every car as congested, and the rule would never apply. That's
    from the code; it wasn't run.
- **The rule is European, the road is in Los Angeles.** California allows passing on the right on multilane highways
  when it's safe ([Vehicle Code 21754](https://law.justia.com/codes/california/code-veh/division-11/chapter-3/article-3/section-21754),
  with 21755 on safety). SUMO's default forbids it, and our runs don't change that default.
- **Row 266 is partly ours.** A fleet that makes room for the ramp car (the hive-mind track's idea) could change it.
  That car also fails checks of its own.

## What isn't verified

- **Row 84:** the car main_2 may not pass is out of view. None of our cars sees the stretch of lane 2 beside main_2.
  - The nearest car seen ahead in that lane, main_11 99 m ahead, can't trigger the rule: same top speed, and faster.
  - None of our cars is in that lane within 150 m.
  - So it's a SUMO car out of view, and which one isn't known.
- **Row 294:** ramp_2's request isn't seen.
  - SUMO doesn't log lane-change speed advice.
  - ramp_2 is out of view while main_2 brakes; its position then is only bounded (above).
- **Row 266:** the cause is read from timing, as above.
- **Positions are approximate,** to a few metres: they come from gaps, and junction lanes are ignored.
- **SUMO's code was read at tag `v1_27_1`, not run.** We don't set `--lanechange.overtake-right`, and the runs show the
  rule active.
  - What wasn't checked: how a TraCI lane-change request under mode 0 interacts with the cooperation request. Our
    nearby cars made no request while main_2 braked on row 294.
- **A SUMO replay with SUMO's lane-change debug output would settle rows 84 and 294.** That needs study time.

## SUMO 1.27.1 code behind this (read, paraphrased)

- `MSVehicle::congested()`: true when the car's speed is under 60/3.6 m/s, or its lane's limit is under 60.1/3.6.
- `MSAbstractLaneChangeModel::avoidOvertakeRight()`: true unless the network allows overtaking on the right
  (`--lanechange.overtake-right`, read into `myAllowOvertakingRight`) or the car is congested.
  - It also has a per-type probability, `SUMO_ATTR_LCA_OVERTAKE_RIGHT`, default 0.
- `MSLCM_LC2013::_wantsChange`, block "VARIANT_20 (noOvertakeRight)": with a leader on the left and that check true,
  `canOvertakeRight()` sets a speed, which goes in as a speed advice (`addLCSpeedAdvice`).
  - That block has no lane-change-mode check.
- `MSAbstractLaneChangeModel::canOvertakeRight()`: deltaV is the larger of the two cars' top-speed difference and their
  speed difference. When it's positive, the advised speed is one of:
  - a following speed behind the left car;
  - the speed after one step of full braking;
  - the left car's speed less 10 km/h.
- `MSLCM_LC2013::informFollower()`: a merging car blocked by the car behind its target gap asks that car for a speed.
  This is often its speed after one step at full braking, 4.5 m/s² for these cars (help deceleration = maximum
  deceleration).
  - `influenceChangeDecision` (the lane-change mode) runs before it.

## Checks

- **Each of the 18 samples matches exactly one car,** whose rebuilt acceleration equals the sample to within 0.05
  m/s². The script raises otherwise.
- **On rows 70 and 84, A1's log names the same car,** time and value for every sample.
- **No braking car is one of ours.** The script raises otherwise.
- **Motion was watched,** not only the samples: each braking car's speed every 0.1 s around its drops, and all its hard
  braking over the run (`hard_drops_whole_run`).
  - Row 84's main_2 climbs gently (+0.24 to +0.42 m/s²) from 16.22 to 16.68 m/s, then loses 0.45 m/s in one step, ten
    times.
  - Row 266's ramp_0 holds about 16 m/s until agent_2 arrives beside it.

## Files

- `collect.py`: rebuilds everything here from the saved runs. Usage:
  `python documentation/evidence/v17-merge/braking-cause/collect.py`, with the traffic environment's Python. It
  raises if a number above changes.
- `braking-cause.json`: per row:
  - the window and the samples;
  - the named car with lane, speeds, distance and the car to its left;
  - all its hard braking;
  - lane changes within 3 s;
  - A1's names;
  - the what-if re-grade;
  - on rows 266 and 294, the merge and cooperation details.
