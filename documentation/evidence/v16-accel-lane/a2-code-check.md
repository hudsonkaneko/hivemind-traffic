# Acceleration lane, step A2: expert v11 on the new roads

Step A2 of [the acceleration-lane plan](../../highway-merge-accel-lane-plan.md), approved with decision v16-11 ("Yes,
start A0–A2", November 30, 2026). It's a code check: uncharged, outside the ledger, no held-out row. The full record
is [`a2-code-check.json`](a2-code-check.json) beside this file. The run's files are in
`outputs/highway-merge-v16/code-check-accel-a2/` (not tracked).

Everything here is SUMO, a kinematic simulation. No physics drive and no 3D model are involved.

## What ran

- **Driver:** expert v11, the driver study-01 ran on these rows.
- **Rows:** ten rows of `v16-study-accel`:
  - rows 8–13 at seed 6959001: the four LA merge cases, following (12) and passing (13);
  - rows 22–25 at seed 6959002: the four LA merge cases.
- **Baseline:** the same rows, driver and seeds on today's roads, from study-01.
- **How:** one worker at below-normal priority, in-process, as v13's code checks ran.
- **When:** 10:48:33–10:49:36 on November 30, 57.1 s of episodes and 13,666 decisions. It ran between the hive-mind
  session's runs, with start and done lines in the coordination master.

## What the code check confirms

- **Roads:** each case loaded its pinned network; the environment checks the checksum.
- **Traffic in the 8 merge rows:** study-01's, with one difference. Each row has the same 16 vehicles, with the same
  depart times, routes, speeds and draws. Only the ramp cars' start positions differ:
  - they start 1.84 m further along the ramp northbound and 1.93 m southbound;
  - the ramp lane is that much longer, from the same first point, and ramp cars are placed from its end.
  - A1's note said 1.9 m and 2.3 m. The 2.3 m was how far the ramp's end moved measured along the mainline, not
    along the ramp. The plan now says 1.84 m and 1.93 m.
- **Traffic in rows 12 and 13:** not the same. See [A start-point difference A1 missed](#a-start-point-difference-a1-missed).
- **The lane-change path:** every ramp car left the lane by a lane change into the right lane.
  - SUMO's lane-change log shows each change from `sb2_0` or `sb3_0` to lane 1, requested through TraCI.
  - No car had a yield-line record.
  - The merge grade took each change as the merge: the car's entry time is 0.1 s after it.

## Results

New road against today's road, per grading:

| Row | Case | Recorded gate | v15's rules | Approved rule | Option 1 |
|---|---|---|---|---|---|
| 8 | northbound merge, 8 of 16 | fail / pass | pass / pass | pass / pass | pass / pass |
| 9 | southbound merge, 8 of 16 | fail / pass | pass / pass | pass / pass | pass / pass |
| 10 | northbound merge, focused | fail / pass | pass / pass | pass / pass | pass / pass |
| 11 | southbound merge, focused | fail / pass | pass / pass | pass / pass | pass / pass |
| 12 | northbound following | pass / pass | pass / pass | pass / pass | pass / pass |
| 13 | southbound passing | fail / fail | fail / fail | fail / fail | fail / pass |
| 22 | northbound merge, 8 of 16 | fail / pass | fail / pass | fail / pass | fail / pass |
| 23 | southbound merge, 8 of 16 | fail / pass | fail / pass | fail / pass | fail / pass |
| 24 | northbound merge, focused | fail / pass | fail / pass | fail / pass | fail / pass |
| 25 | southbound merge, focused | fail / pass | fail / pass | fail / pass | fail / pass |
| **Passed, of 10** | | **1 / 9** | **5 / 9** | **5 / 9** | **5 / 10** |

**The failures on the new roads:**
- **Rows 8–11** fail the recorded gate on rolling merge quality only, and pass under v15's re-baselined rules.
- **Row 22:** rolling merge quality. One car's speed match is 0.853, and the other stopped for 1.1 s before
  merging.
- **Row 23:** rolling merge quality, per-car comfort and the raw request jerk.
- **Rows 24 and 25:** stable merge (insufficient progress after a late merge) and rolling merge quality.
- **Row 13** fails the passing gate on both roads. Option 1's Adams waiver clears today's run only. On the new road,
  its reach check finds the pass reachable: agent_3 could pass 2.5 s before the slow leader leaves.

**Events:**
- New roads: 7 cut-ins (rows 8, 9, 11, 23, and 3 in row 22), 2 stops (one on a free road) and 1 override episode.
- Today's roads: none.

## How the ramp cars drove

The 10 ramp cars in the 8 merge rows:

| Row, car | New: lane change at | Speed | Before the lane's end | Today: crossed the line at | Speed | Below 10 mph before, new / today |
|---|---|---|---|---|---|---|
| 8, agent_0 | 23.6 s | 3.3 m/s | 22.8 m | 3.5 s | 17.5 m/s | 8.1 / 0.0 s |
| 9, agent_0 | 15.5 s | 5.1 m/s | 32.4 m | 17.0 s | 1.9 m/s | 0.0 / 13.2 s |
| 10, agent_0 | 11.8 s | 10.4 m/s | 60.1 m | 3.5 s | 17.5 m/s | 0.0 / 0.0 s |
| 11, agent_0 | 23.1 s | 3.3 m/s | 23.7 m | 3.7 s | 16.8 m/s | 8.3 / 0.0 s |
| 22, agent_6 | 28.7 s | 0.04 m/s | 11.2 m | 18.7 s | 5.3 m/s | 11.2 / 12.8 s |
| 22, agent_0 | 19.3 s | 7.6 m/s | 73.4 m | 24.8 s | 8.2 m/s | 0.0 / 10.1 s |
| 23, agent_6 | 26.5 s | 1.7 m/s | 18.5 m | 17.8 s | 5.7 m/s | 8.7 / 7.8 s |
| 23, agent_0 | 17.0 s | 8.6 m/s | 88.8 m | 23.6 s | 8.1 m/s | 0.0 / 7.7 s |
| 24, agent_0 | 26.9 s | 3.3 m/s | 38.7 m | 27.1 s | 7.7 m/s | 1.0 / 10.1 s |
| 25, agent_0 | 26.3 s | 0.6 m/s | 24.4 m | 23.7 s | 6.6 m/s | 2.1 / 9.4 s |

- **Speed at the change:** 0.04–10.4 m/s, median 3.3 m/s. Today's yield-line crossings were 1.9–17.5 m/s, median
  7.9 m/s.
- **Where:** 11–89 m before the lane's end, median 28.4 m. The compiled lane from the ramp's join to the drop is
  160.6 m northbound and 140.3 m southbound, junctions excluded.
- **Time below 10 mph before merging:** 39.4 s in all, against 71.1 s today.
- **When:** 4 cars merged sooner (by 0.2–6.6 s) and 6 later (by 2.6–20.1 s).

## Why v11 slowed on the lane

- **v11's target is the environment's merge-speed plan,** everywhere and here too
  (`traffic/highway_flow_rl_v14_rewards.merge_speed_target`; source `v14` in the driver log). The merge grade
  measures the speed match against the same target.
- **On the ramp,** before the lane, the plan works to the ramp's 45 mph limit (20.1 m/s). The cars held
  10.7–18.1 m/s.
- **On the lane:**
  - A change to the left was pending from the first decision on the lane.
  - For most decisions, the plan chose to fall in behind the next car coming up the left lane (slot `behind_rear`)
    at a speed that lets it by: per-car medians of 3.4–13.4 m/s. The left lane's front car ran at per-car medians of
    12–27 m/s.
  - The safety test (MOBIL, on the new follower's braking) refused the change for 2.2–21.3 s per car.
  - The lane-end brake (the dilemma rule) never fired.
- **The plan's rule, checked offline** with the function itself, for a car at 25 m/s beside a stream at 25 m/s:

  | Gap each side | Lane end | Plan | Slot |
  |---|---|---|---|
  | 30 m | 150 m or 100 m | 5.0 m/s | `behind_rear` |
  | 60 m | 150 m or 100 m | 23.5 m/s | `between` |
  | 100 m | 150 m | 23.5 m/s | `between` |
  | 100 m | 100 m | 20.1 m/s | `between` |

  - The gap it requires at 25 m/s is 44.7 m.
  - Its runway term also lowers the target as the lane's end nears: the preparation travel, plus 3.1 s at the target
    speed, plus 2.5 m, must fit before the end.
- **So in these streams the plan rarely accepts a gap at speed.** A driver that ignored it would still be graded
  against it.

## SUMO's own ramp cars on the same lanes

- **19 background ramp cars,** driven by SUMO's own models (LC2013 lane changing, Krauss following), changed lanes off
  the acceleration lane in these episodes.
- **Their speeds:** median 6.6 m/s, from 0 to 17.2 m/s. They merged slowly in these streams too.
- **Not comparable with today's roads:** the episodes keep no trajectories for background cars, so their speeds at
  today's yield line aren't recorded.

## A start-point difference A1 missed

A1 said the new row set changes only the road. That holds for the ramp cars, not always for the mainline cars.

- **What happens:** the demand starts each mainline car at a distance along the through lanes from the start of
  `sb1` (`traffic/highway_v05_demand._main_position`). That distance counts edge lengths only, not junctions, and keeps
  each car at least 10 m from an edge's ends. The through lanes cross junctions of different lengths on the two roads:

  | Through-lane junction | Northbound | Southbound |
  |---|---|---|
  | Today's merge junction (`n1`) | 20.92 m | 43.32 m |
  | The new split where the lane starts (`n1`) | 3.41 m | 3.20 m |
  | The new lane drop (`n3`) | 8.03 m | 8.01 m |

  So a mainline car that starts past the merge point starts elsewhere on the new road.
- **How often:** checked offline for every LA row of both row sets (the environment's own demand writer, no SUMO
  run), comparing each vehicle's start point in world coordinates:

  | Case | Rows where only the ramp cars moved |
  |---|---|
  | Northbound merge, 8 of 16 | 13 of 15 |
  | Southbound merge, 8 of 16 | 11 of 15 |
  | Northbound merge, focused | 14 of 15 |
  | Southbound merge, focused | 11 of 15 |
  | Northbound following | 4 of 15 |
  | Southbound passing | 0 of 15 |

  - In the other rows, 84 mainline cars start 14.9–61.6 m from their start on today's road. In four merge rows
    (163, 177, 204 and 205), one of them is a controlled car.
  - Rows 134, 136, 204 and 206 also differ in the ramp cars' depart speed, by about 1e-14 m/s (rounding).
- **For A2:** the 8 merge rows here are all "only the ramp cars moved" rows. Rows 12 and 13 aren't: row 12's slow
  leader starts 18.4 m away, and in row 13 three mainline cars start about 39 m away and the slow leader 31.5 m.
- **For A3:** 11 of its 60 rows would not be road-only comparisons. The fix is to start every car at its world start
  point on today's road, mapped onto the new road's lanes: a small addition to the new row set's demand, with a
  test. It's not built.

## What this means for A3

- **A3 as planned measures this behaviour.** It runs v11 on the 60 LA-merge rows, for about 47 s of the study time
  left. On these rows it's a loss under v15's rules: 5 passes to 9 on all 10, and 4 to 8 on the 8 merge rows, with
  7 cut-ins.
- **A fair test of the lane needs three changes:**
  - **A driver that uses the lane:** on the lane, run toward the stream's speed and take a gap the safety test
    accepts. Claude can build and check that without charge.
  - **The same start points as today** for every car (above). Also Claude's to fix, without charge.
  - **A merge grade that doesn't measure that driver against the fall-in-behind plan:** a gate change, which is your
    call.

## Not checked

- **More rows or seeds.** That's A3.
- **Physics.** Everything here is SUMO; no 3D model or physics drive.
- **A driver with a lane mode.** Not built.
- **Background ramp cars at today's yield line.** Their speeds aren't recorded.
