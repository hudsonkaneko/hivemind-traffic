# Hive-mind showcase: the merge into the close line

Written December 4, 2026. The user: "Yes, start it", in answer to "Start the merge into this line at the I-110 lane
end, with up to 600 s of SUMO?". This is piece 3 of [what the driving would have to do](hivemind-showcase-driving-v01.md),
after [the close line](hivemind-close-line-v01.md).

**This is one staged run in SUMO.** The cars were placed by hand, all eight are ours, and there is no other
traffic. It is not a benchmark result, and nothing was driven with physics.

## The short version

- **One of our cars came off the on-ramp and merged into a line of seven of ours driving 0.2 s apart.** It asked
  for a place by radio at 2.0 s. The car that would be behind it agreed at 2.4 s, and that car and the two behind
  it braked gently to open a hole of 19.8 m. The ramp car moved over from 12.2 to 15.2 s at 17.9 m/s (40 mph),
  0.08 m/s off the car ahead of its place, with 212 m of its lane left.
- **The line of eight was steady 3 s later.** It ended the run 6.1 to 6.2 m apart at 17.9 m/s.
- **It passed all ten lines fixed in code before it ran.** No collision, emergency braking, cut-in or stop, and no
  car braked harder than 1.6 m/s².
- **It took one run and 17.3 s of SUMO.** The merge piece has used 102.2 of its 600 s.
- **The road is the old I-110 MLK corridor, not the LA model.** The benchmark's I-110 lane end is there, and it is
  the lane end the question named. A picture of it can only draw the road from the SUMO network, as the close
  line's film did.
- **The benchmark's own gate fails the run on four checks,** as it fails every staged line. Its stable-merge check
  asks for 1.5 s behind the merged car and finds 0.35 s.
- **One still picture was sent. There is no film.**

## The scene

- **The road:** row 2 of `hivemind-stage` (`M1-line-merge`), built on the benchmark's I-110 lane-end case
  `v05-validation-i110-merge`.
  - The on-ramp `mlk_on` is 297 m long, with a 13.4 m/s (30 mph) limit.
  - It joins the freeway's right-hand lane, which ends about 368 m later.
  - The row's speed ceiling is 18.0 m/s (40 mph).
- **The line:** seven of our cars in the lane beside the one that ends, 0.2 s apart at 17.5 m/s, under the close
  line's rule (0.1 s allowed for the radio and the brakes). The first car starts about 68 m before the ramp joins.
- **The ramp car:** one of ours, 76 m from the end of the ramp, at 13 m/s.
  - The start is worked out so that at constant speeds the first car of the line is 36 m before the join when the
    ramp car is 4 s (52 m) from the end of the ramp.
  - That is where the ramp car asks for a place.
- **The driver:** `rule:hivemind-v05-join02`. It is the hive-mind driver v05 with the close line's gaps and the
  merge logic on. A car asks 4 s before it reaches a lane it will have to leave, and asks again 0.3 s after a
  refused change.
- **Names:** `agent_0` is the ramp car. `agent_1` to `agent_7` are the line, first car first.

## What the cars did

Read from the recording. Times are from the start of the run.

| Time | What happened |
|---|---|
| 0 to 2 s | The line sped up from 17.5 to 18.0 m/s, the row's ceiling |
| 2.0 s | The ramp car asked for a place |
| 2.2 s | A place between `agent_4` and `agent_5` was confirmed |
| 2.4 s | `agent_5`, the car behind the place, acknowledged |
| 2.5 to 3.4 s | The ramp car slowed from 13.4 to 12.8 m/s. Along the road it was 19 m ahead of its place |
| 2.5 to 6 s | `agent_5`, `agent_6` and `agent_7` braked at about 1.0 m/s², from 17.9 to 14.8 m/s (33 mph). The smallest gap in the line was 5.65 m |
| 6 s | The ramp car reached the freeway's right-hand lane at 13.4 m/s and sped up |
| 6 to 12 s | The three cars behind the hole sped up again. The hole reached 19.8 m |
| 12.1 s | The place's own test passed. The gap to the car ahead was 6.76 m (6.08 m needed) and to the car behind 8.26 m (6.04 m needed). By the prediction, both were still enough 3.1 s later |
| 12.2 to 15.2 s | The lane change, at 17.9 m/s. Once in, the gaps were 6.83 m ahead and 8.58 m behind |
| 15.2 to 17 s | The first car of the line eased off to 16.9 m/s, braking at up to 1.59 m/s², and the others followed 0.1 s apart (below) |
| 18.2 s | Steady: every gap 5 to 8 m, every car at 17 m/s or more |
| 32.1 s | The end: gaps 6.09 to 6.24 m, every car at 17.9 m/s |

**Why the line slowed after the merge.** It is the close line's own rule. I read it from the driver's record of
each decision.

- **The rule:** only the first car of a line eases off, for whichever car of its line is furthest behind its place.
- **The exception:** a car holding a hole open for a merging car is left out of that until its call ends.
- **What happened:**
  - The call ended at 15.2 to 15.3 s.
  - The 8.6 m gap behind the merged car then became a gap to close. It was 2.5 m over the line's 6.1 m.
  - The first car's easing rose from 0.01 to 1.25 m/s in 0.2 s.
  - The gap closed to 6.2 m over the next 14 s, while the line sped back up.
- **How it compares:** the slowdown passes every line, and it is the run's hardest braking. A film would show the
  line slowing for a moment just after the merge.

## The lines

Fixed in `experiments/hivemind_join.py` before the run.

| Line | Measured | Passed |
|---|---|---|
| No collision, emergency braking or stop | None, and no cut-in | Yes |
| The ramp car changes lane into the line | 12.2 to 15.2 s | Yes |
| Its place is agreed by radio first: the car behind it acknowledges before the change starts, and the change starts on the place's own test | Asked 2.0 s, confirmed 2.2 s, acknowledged 2.4 s; started on the test | Yes |
| It moves over at 16 m/s or more, within 1.5 m/s of the car ahead of its place | 17.88 m/s, 0.08 m/s off | Yes |
| The hole it moves into is 25 m or less | 19.83 m | Yes |
| Once it is in, its gaps ahead and behind are 9 m or less | 6.83 m and 8.58 m | Yes |
| Within 10 s the line of eight is steady to the end of the run: every gap 5 to 8 m, every car at 17 m/s or more (judged only with 10 s of run left) | Steady after 3.0 s, with 16.9 s of run left | Yes |
| No car of ours brakes harder than 2 m/s² | 1.59 m/s² | Yes |
| The change ends 100 m or more before the lane ends | 211.9 m | Yes |
| Braking room in the line: a car braking as hard as it can and the car behind it 0.1 s later stop 2 m apart or more (margin −0.5 m or more) | Tightest margin +1.14 m (`agent_1` and `agent_2` at 15.8 s, 6.05 m apart) | Yes |

## The benchmark's gate

The run's saved report, graded by the benchmark's own function, fails four checks:

- **`stable_merge`:** the shortest headway in the 8 s after the merge is 0.35 s, where the check asks for 1.5 s. A
  line 0.2 s apart fails it by design.
- **`rolling_merge_quality`:** its list of quality merges is empty. Not traced.
- **`per_car_route_comfort_or_control` and `raw_request_jerk`:** not traced.

The staged close-line runs fail the same gate. Staged runs are judged by their own lines, not by this gate.

## What this does not show

- **More than one run.** One start and one seed. No second run was made.
- **Other traffic.** All eight cars are ours. No human driver is in the line, behind it, or in the lane beside it.
- **Highway speed.** The row's ceiling is 40 mph. The close line ran at 60 mph, on another road.
- **Radio faults during a merge.** Every message arrived on time.
- **The LA model.** The two LA ramps of the benchmark have no lane to run beside the line. They were ruled out for
  a merge at the line's speed in [what the driving would have to do](hivemind-showcase-driving-v01.md). A lane end
  elsewhere on the LA model was found later, and the merge was staged there:
  [the merge staged on the LA model](hivemind-line-merge-la-v01.md).
- **Physics.** These are SUMO positions.

## The still picture

One picture went to the user before any film: the run at 13.7 s, halfway through the lane change, seen from the
side.

- **How it was made:** drawn by the project's replay renderer, unchanged. It is a kinematic replay.
- **What it shows:**
  - The ramp car is amber, the line is cyan, and traffic moves left to right.
  - The amber car is across the lane line between the fourth and fifth cars, and the line reads as close.
- **The second view:** a view from behind the last car was drawn and not sent.
- **Where it is:** `outputs/hivemind-mappo/line-merge-01/renders/`. The picture files are not in Git.

## What was built

- **`traffic/hivemind_stage.py`:** a group of cars can start on the on-ramp (`ramp`), at its own speed
  (`speed_m_s`).
  - The writer's changes act only on ramp cars, so scenes without one write their route files as before.
  - A test checks their routes.
- **`traffic/hivemind_scenarios.py`:** the staged row `M1-line-merge` on the I-110 lane-end case. The two close-line
  rows are unchanged.
- **`experiments/hivemind_pool.py`:** the driver name `rule:hivemind-v05-join02`.
- **`experiments/hivemind_join.py`:** the runner and the ten lines.
  - It counts the SUMO seconds on the merge piece's allowance.
  - It refuses when under 45 s would be left.
  - It stops after two judged runs without a clean merge.
- **`tests/test_hivemind_join.py`:** 13 tests, none using SUMO.

## The SUMO time

| Runs | Clock seconds |
|---|---|
| The close line's three leftover checks (four runs, December 3) | 84.9 |
| This merge (one run) | 17.3 |
| Used of the piece's 600 s | 102.2 |

Not charged to the study's ledger.

## Decisions for you

- **M-1, the film: answered "Stage on LA model"** (December 4). It was staged on the LA model's one lane end of
  this kind, the I-10 eastbound collector's added lane in the 10/110 stack. Both runs failed: the first through my
  staging fault, and the second on one line, by 0.14 m. See
  [the merge staged on the LA model](hivemind-line-merge-la-v01.md), and its decision M-2 about filming.
- **Still open from before:** SC-1 to SC-6 of the showcase plan, and H-13.

## Where the numbers come from

- **The lines and the measurements:** `documentation/evidence/hivemind-line-merge/M1-merge.json`. Measure again
  with `python -m experiments.hivemind_join measure M1-merge`.
- **The SUMO seconds:** `documentation/evidence/hivemind-line-merge/runs.json`.
- **Why the line slowed after the merge:** the run's `expert.jsonl`, the driver's record of each decision (the
  first car's `close.ease`). It is not in Git.
- **The gate:** the run's saved report, graded by the benchmark's own function.
