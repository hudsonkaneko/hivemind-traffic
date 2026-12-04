# Hive-mind showcase: the merge into the close line, staged on the LA model

Written December 4, 2026. The user: "Stage on LA model", in answer to "Film this merge on this road, or stage it on
the LA model first?" (decision M-1 of [the merge into the close line](hivemind-line-merge-v01.md)).

**These are two staged runs in SUMO, on a corridor cut from the LA model's lane graph. Both failed.** The cars were
placed by hand, all eight are ours, and there is no other traffic. It is not a benchmark result, and nothing was
driven with physics. The check's stop rule (two judged runs without a clean merge) has stopped it. After "Yes, film
it" (decision M-2), run 2 was filmed as it is, and the film says on screen that it missed one line: see
[the film](#the-film).

## The short version

- **The place:** the I-10 eastbound collector in the 10/110 stack. There, the connector from CA-110 and Adams
  Boulevard joins as a lane of its own, and that lane ends beside the through lane about 145 m later. It is the only
  lane end of that kind in the model.
- **Run 1 failed 5 of its 10 lines, through my staging fault.**
  - I started the ramp car inside the connector's loop at 19.5 m/s. There the driver's curve rule holds a car to
    about 12 m/s.
  - It braked at 2.8 m/s², the line passed it, and the car behind its place gave the place up at 3.2 s.
  - It went in behind the whole line at 19 s.
- **Run 2 started the ramp car after the loop. It failed 1 line, by 0.14 m.**
  - The ramp car asked for a place at 0.1 s, and the car behind the place agreed at 0.5 s. That car and the two
    behind it braked at 1 m/s² to open a hole.
  - The ramp car moved over from 7.8 to 10.8 s at 19.9 m/s (44.5 mph), 0.03 m/s off the car ahead of its place and
    82.6 m before its lane ended.
  - Once it was in, the gap behind it was 9.14 m, over the 9 m line. The hole had kept opening to 20.7 m, 1.4 m
    more than the place rule asks for.
- **The line of eight was steady 3.5 s after the change.** It ended the run 6.3 to 6.5 m apart at 20.0 m/s.
- **No collision, emergency braking, cut-in or stop happened in either run.**
- **The two runs took 22.4 s of SUMO.** The merge piece has used 124.6 of its 600 s.
- **A still picture and then a film of run 2 were sent,** both drawn over the LA road model. Both are kinematic
  replays. The film is 26 s long and says on screen that the run missed one of its ten lines.

## The road

- **Where it is:** way 25448272 of the model, the I-10 eastbound collector up in the 10/110 stack. It has three lanes
  there:
  - lane 0, the leftmost, goes on along I-10. It is left out of the corridor, because no car of the scene uses it;
  - lane 1 is the through lane, the line's lane. About 115 m after the added lane ends, it leaves the freeway at the
    Grand Avenue / Olive Street / Convention Center exit;
  - lane 2 is the added lane, fed by the connector from CA-110 and Adams Boulevard.
- **The corridor** (`traffic/hivemind_la_site.py`):
  - Every SUMO lane is a chain of the model's own lanes, with the model's points, heights and speed limits.
  - The limits are 29.1 m/s (65 mph) on the collector and 20.1 m/s (45 mph) on the connector and the exit.
  - The added lane is 145 m long in SUMO. In the model it is full width for its first 65 m and then narrows into
    the through lane.
  - The added lane has no link beyond its end, so a car on it must change lanes before the lane ends.
  - The built network is pinned by its checksum, and a test rebuilds it to the same checksum.
- **The connector curls round in a loop.** It is 396.6 m long and turns 221° in all, at a radius of about 60 m from
  30 m to 210 m along it.

## The scene

- **The row:** `M2-la-line-merge`, row 3 of `hivemind-stage`, 33 s long. The cars start at 19.5 m/s under the row's
  ceiling of 20.0 m/s, just under the connector's 20.1 m/s limit.
- **The line:** seven of our cars in the through lane, 0.2 s apart (6.4 m) under the close line's rule.
- **The ramp car:** one of ours on the connector.
- **The place:** at steady speeds, the ramp car would reach the added lane beside the gap between the line's fourth
  and fifth cars. That gap must open from 6.4 m to about 19 m for it.
- **The starts:**

| | Run 1 | Run 2 |
|---|---|---|
| The ramp car, along the connector | 126.8 m, inside the loop | 255.5 m, after the loop: 144 m (7.4 s) from the added lane |
| The line's first car, along the collector | 239.0 m | 367.7 m |

Run 2 moved both groups on by the same 128.7 m, so the place and its margins are the same in both runs.

- **The driver:** `rule:hivemind-v05-join02-early`, the I-110 merge's driver with two changes:
  - It asks 15 s before the lane it must leave, not 4 s, so the ramp car asks at once.
  - An agreed call may last 30 s, not 15 s, so the call cannot run out while the change runs.
- **Names:** `agent_0` is the ramp car. `agent_1` to `agent_7` are the line, first car first.

## Run 1: the ramp car started inside the loop

Read from the recording. Times are from the start of the run.

| Time | What happened |
|---|---|
| 0.1 s | The ramp car asked for a place |
| 0.3 to 0.5 s | A place between `agent_4` and `agent_5` was confirmed, and `agent_5` acknowledged. It and the two cars behind it started braking at 1.0 m/s² |
| 0.5 to 3.5 s | The ramp car braked at up to 2.8 m/s², from 19.5 to 11.7 m/s (26 mph): the speed the driver's curve rule allows on the loop |
| 3.2 s | `agent_5` withdrew. It had passed the point where the ramp car was projected to arrive |
| 3.4 to 5 s | The 13.5 m hole was no longer held, so the line had a gap to close. The first car eased off by 2.0 m/s, the rule's most, and the first four cars braked at 2.0 to 2.1 m/s² to 18.0 m/s |
| 6.5 to 16.3 s | The ramp car asked four more times, 3.2 s apart. Each ask was declined |
| 19.0 to 22.0 s | It changed lane behind the whole line, at 17.5 m/s, without an agreed place. The gap to the last car was 28 m when the change started and 43 m when it ended |
| 22 to 24 s | The first car eased off by 2.0 m/s again, for that gap |
| 33.1 s | The end: the line of seven 6.1 m apart at 18.0 m/s, and the ramp car 45 m behind it |

**The cause.** The driver keeps a car's sideways acceleration on a curve to 2.5 m/s², looking 150 m ahead. On the
loop that means 11.4 to 12.6 m/s.

- I recomputed the rule offline from the lane shapes. It gives the curve values the driver logged at each decision.
- I had checked the start against the road's grade and speed limit, but not against its curve. The fault was in the
  staging, not in the driver or the road.

**The fix, for run 2.**

- The ramp car starts after the loop, 255.5 m along the connector.
- From there, the curve rule allows at least 21.0 m/s all the way to the end of the added lane.
- The line moved on by the same 128.7 m.
- The driver and the ten lines were not changed.
- A new test checks every start of the scene against the driver's own curve rule: the ramp car's way, and the line's
  from its last car, must both allow at least 20.5 m/s.

| Line | Measured | Passed |
|---|---|---|
| No collision, emergency braking or stop | None, and no cut-in | Yes |
| The ramp car changes lane into the line | 19.0 to 22.0 s | Yes |
| Its place is agreed by radio first: the car behind it acknowledges before the change starts, and the change starts on the place's own test | Agreed by 0.5 s, given up at 3.2 s. The change did not start on the place's test | No |
| It moves over at 18 m/s or more, within 1.5 m/s of the car ahead of its place | 17.53 m/s, 2.04 m/s off | No |
| The hole it moves into is 25 m or less | 7.16 m, measured between the place's two cars, which it did not use | Yes |
| Once it is in, its gaps ahead and behind are 9 m or less | 42.75 m ahead, no car behind | No |
| Within 10 s the line of eight is steady to the end of the run: every gap 5 to 8 m, every car at 19 m/s or more (judged only with 10 s of run left) | Not steady, with 11.1 s of run left | No |
| No car of ours brakes harder than 2 m/s² | 2.8 m/s², the ramp car on the loop | No |
| The change ends 60 m or more before the lane ends | 78.8 m | Yes |
| Braking room in the line: a car braking as hard as it can and the car behind it 0.1 s later stop 2 m apart or more (margin −0.5 m or more) | Tightest margin +1.01 m | Yes |

## Run 2: the ramp car started after the loop

| Time | What happened |
|---|---|
| 0.1 s | The ramp car asked for a place, 7.4 s from the added lane |
| 0.3 s | A place between `agent_4` and `agent_5` was confirmed |
| 0.5 s | `agent_5`, the car behind the place, acknowledged |
| 0.1 to 1.9 s | The ramp car's own place rule held it back at 1.0 m/s², from 19.5 to 18.05 m/s, to line it up with its place. Then it sped up again |
| 0.5 to 4.1 s | `agent_5`, `agent_6` and `agent_7` braked at 1.0 m/s², from 19.5 to 16.5 m/s (37 mph). The smallest gap in the line was 5.87 m |
| 4.1 to 7.5 s | The three sped up again at about 1 m/s². The hole grew from 13.7 m to 20.6 m |
| 7.7 s | The place's own test passed: 7.20 m to the car ahead (6.48 m needed) and 8.78 m to the car behind (6.40 m needed). By the prediction, both were still enough 3.1 s later: 7.30 m and 10.01 m |
| 7.8 to 10.8 s | The lane change from the added lane, at 19.9 m/s. Once in, the gaps were 7.22 m ahead and 9.14 m behind |
| 10.9 s | Both helpers were released |
| 11.0 to 12.5 s | The first car eased off to 18.8 m/s (42 mph), braking at up to 1.79 m/s². The next three cars and the merged car followed |
| 14.3 s | Steady: every gap 5 to 8 m, every car at 19 m/s or more |
| 33.1 s | The end: gaps 6.35 to 6.49 m, every car at 20.0 m/s |

**Why the gap behind was 9.14 m.**

- **The hole the place rule asks for** at 19.9 m/s is 19.3 m: 7.2 m ahead of the merging car, its 4.8 m, and 7.2 m
  behind it.
- **The hole kept opening.** The three cars behind the place braked to 16.5 m/s and then sped up at about 1 m/s². The
  hole reached 19.3 m at about 6.1 s, when `agent_5` was still about 1.6 m/s slower than `agent_4`. So it kept
  opening: 20.6 m at 7.5 s, and 20.7 m when the change started.
- **What that left behind the merged car:** it went in 6.9 m behind `agent_4`, which left 9.05 m behind it. When the
  change ended, the gap was 9.14 m.
- **Not traced:** why the cars behind the place were still slower when the hole was wide enough. Finding that is the
  fix offered in M-2.

**Why the line slowed after the merge.** It is the close line's own rule, as on the I-110.

- The call ended at 10.9 s. The 9.2 m gap behind the merged car then became a gap for the line to close.
- The first car's easing rose to 1.36 m/s (the rule: half of the gap's excess over 2.5 m plus 0.2 s of speed).
- The gap fell below 8 m at about 14.4 s and was 6.5 m by the end.
- The hardest braking of the run, 1.79 m/s², is that easing.

**The environment's comfort limit** trimmed one request in each run. In run 2 it trimmed `agent_7`'s at 12.2 s,
from 0.562 to 0.557 m/s² of braking. Run 1's was not traced.

| Line | Measured | Passed |
|---|---|---|
| No collision, emergency braking or stop | None, and no cut-in | Yes |
| The ramp car changes lane into the line | 7.8 to 10.8 s | Yes |
| Its place is agreed by radio first: the car behind it acknowledges before the change starts, and the change starts on the place's own test | Asked 0.1 s, confirmed 0.3 s, acknowledged 0.5 s; started on the test | Yes |
| It moves over at 18 m/s or more, within 1.5 m/s of the car ahead of its place | 19.89 m/s, 0.03 m/s off | Yes |
| The hole it moves into is 25 m or less | 20.72 m | Yes |
| Once it is in, its gaps ahead and behind are 9 m or less | 7.22 m and 9.14 m | **No** |
| Within 10 s the line of eight is steady to the end of the run: every gap 5 to 8 m, every car at 19 m/s or more (judged only with 10 s of run left) | Steady after 3.5 s, with 22.3 s of run left | Yes |
| No car of ours brakes harder than 2 m/s² | 1.79 m/s² | Yes |
| The change ends 60 m or more before the lane ends | 82.6 m | Yes |
| Braking room in the line: a car braking as hard as it can and the car behind it 0.1 s later stop 2 m apart or more (margin −0.5 m or more) | Tightest margin +1.21 m (`agent_1` and `agent_2` at 11.4 s, 6.48 m apart) | Yes |

**The lines are the I-110 merge's ten,** fixed in `experiments/hivemind_join.py` before run 1. Three limits fit this
road:

- the entry is at 18 m/s or more (16 on the I-110);
- the steady speed is 19 m/s or more (17);
- the change ends 60 m or more before the lane ends (100), since the added lane is about 145 m long.

## The benchmark's gate

- Run 2's saved report, graded by the benchmark's own function, fails four checks: `per_car_route_comfort_or_control`,
  `stable_merge`, `rolling_merge_quality` and `raw_request_jerk`. These are the same four as the I-110 merge's.
- Run 1's fails two: `per_car_route_comfort_or_control` and `rolling_merge_quality`.
- None of these was traced further. Staged runs are judged by their own lines, not by this gate.

## What this does not show

- **A clean merge on the LA model.** Run 2 missed one line, by 0.14 m.
- **A third run.** SUMO repeats a run exactly from the same inputs, so run 2 run again would fail the same way. The
  stop rule has stopped the check in any case.
- **Other traffic.** All eight cars are ours. The collector's left lane is not in the corridor.
- **Freeway speed.** The row's ceiling is 20 m/s (45 mph), just under the connector's limit, on a collector posted
  at 65 mph.
- **Radio faults during a merge.** Every message arrived on time.
- **The whole LA network in SUMO.** The corridor is cut from the model's lane graph, with the model's own lane
  shapes, heights and limits. It is not the whole-model network.
- **Physics.** These are SUMO positions. The still and the film are kinematic replays.

## The still picture

One picture went to the user before any film. It shows run 2 at 9.0 s, halfway through the lane change, seen from
50 m up, beside and behind the cars.

- **What it shows:** the ramp car is amber and the line is cyan. The amber car is crossing from the added lane into
  the gap between the fourth and fifth cars.
- **How it was made:**
  - Isaac Sim, run headless, drew the recorded SUMO positions over the LA road model
    (`highway_usd/la_10_110/la_10_110_flat.usdc`).
  - It used the project's replay renderer, unchanged, through `experiments/hivemind_render.py`.
  - Car heights come from the model's lane centrelines, with no pitch or roll.
  - It is a kinematic replay, with no physics.
- **How it was checked:**
  - I fitted the camera to the recorded car positions (2.0 px rms) and drew the model's lane centrelines over the
    picture.
  - The line sits in the through lane (`25448272_1`), and the amber car is across the line from the added lane.
  - The cars are drawn solid, with no trails.
- **The caption** says it is a kinematic replay, not physics, and that the run failed one of its ten lines.
- **Where it is:** `outputs/hivemind-mappo/line-merge-01/renders/la-merge-run2-9.0s-kinematic-replay.png`. The
  picture files are not in Git.

## The film

The user: "Yes, film it", in answer to M-2 (December 4). One film of run 2 was made and sent. No SUMO was run for it.

- **What it is:** 26.1 s at 10 frames a second, 1280 by 1080 pixels.
  - It shows run 2 from 0.1 to 18 s of run time, twice: from above, beside our car (the still's camera), and below
    that from behind our car. Both cameras follow our car.
  - Three radio moments are held on screen so that they can be read: the ask (0.1 s), the pick of the place (0.3 s)
    and the agreement (0.5 s). The clock says "paused" while they are. The last frame is held, with the result.
  - Every frame says that it is a kinematic replay of a staged SUMO run, not physics and not a benchmark result.
  - From the end of the lane change, a line in bold says that the run missed one line: the gap behind our car was
    9.14 m, over the limit of 9 m by 0.14 m. The last frame lists the ten lines, nine passed and that one missed.
- **Where the words on a frame come from:**
  - The five phases start at the times the judge measured: the ask, the place, the agreement, the change from 7.8 to
    10.8 s, and the line steady at 14.3 s.
  - The gaps and speeds are measured from the recording at each frame's time, with the judge's own measure. The gap
    the place needs is the driver's own rule at the recorded speeds, about 19 m.
  - The radio line is the episode's own log of the call.
  - The labels over cars and the brackets on the road are placed by projecting the recorded positions through the
    camera pose the renderer saved for that frame.
  - The result is the evidence's own ten lines, with their values and limits.
- **How it was drawn:**
  - Isaac Sim, run headless, with the project's replay renderer unchanged, through `experiments/hivemind_render.py`.
  - The road is the LA model (`la_10_110_flat.usdc`), with car heights from the model's lane centrelines.
  - The denoiser is off, as for the still, and each pose is drawn 60 times before its frame is saved.
- **A first render was not sent.**
  - It drew each pose 12 times, as for the still and the close line's films. Every car then carried a streak in
    front of it and behind it, and its wheels blurred. I saw this on watching that film.
  - A test on 13.5 to 14.3 s drew the cars sharp with 60 passes. With 12 passes and FXAA in place of DLSS they stayed
    blurred.
  - Both views were drawn again with 60 passes.
- **How it was checked:**
  - Both renders have 180 frames, every car where SUMO recorded it (a pose error of 0.0 m), and videos that decode.
  - Every frame of the upper view was checked against the recording. The hood and the boot of each car, projected
    through that frame's own camera pose, must be the car's colour. 2,834 of the 2,880 points are; the other 46 lie
    on a car's outline, 1 to 3 pixels from its colour.
  - Before sending, I watched frames at 25 run times and the last frame, and a sheet of each view every 2 s.
- **One label is left out:** at 0.3 and 0.4 s, car 5's "offers to drop back" has no free place above the car. The
  radio line carries the message.
- **Isaac Sim time:** six headless runs, one at a time, about 14 minutes of clock: the first two renders, two
  9-frame tests and the two renders at 60 passes. Each started only after the Isaac live-test session's physics runs
  had ended. No SUMO, and nothing charged to the merge allowance.
- **Where it is:** `outputs/hivemind-mappo/line-merge-01/film-la-merge/la-merge.mp4`, not in Git. Its record is
  `documentation/evidence/hivemind-line-merge/film-la-merge.json`. `python -m experiments.hivemind_merge_film` gives
  the render commands, checks the frames and puts the film together again from the saved run.

## What was built

- **`traffic/hivemind_la_site.py`** (new): it cuts the corridor from the LA model's lane graph.
  - Every lane is a chain of model lanes, with their own points, heights and limits.
  - The added lane has no link past its end.
  - The built corridor is checked, and the network is pinned by checksum.
  - `python -m traffic.hivemind_la_site` builds it into a fresh folder. The built network is under `outputs/`, not
    in Git.
- **`traffic/hivemind_scenarios.py`:** the staged row `M2-la-line-merge` on that corridor, with the ramp car starting
  after the loop. The earlier rows are unchanged.
- **`experiments/hivemind_pool.py`:** the driver name `rule:hivemind-v05-join02-early`.
- **`experiments/hivemind_join.py`:** a second check, `la-merge`. It has its own limits, its own records
  (`M2-la-merge*`) and its own stop rule. The I-110 check is unchanged.
- **Tests:**
  - `tests/test_hivemind_la_site.py` is new, with 8 tests: the corridor's geometry and links, a rebuild to the pinned
    checksum, the scene's fit on the built road, and every start against the driver's curve rule.
  - The row and driver tests now include the new row.
- **The film:** `experiments/hivemind_merge_film.py` (new) and `tests/test_hivemind_merge_film.py` (new, 11 tests,
  none using Isaac Sim or SUMO).

## The SUMO time

| Runs | Clock seconds |
|---|---|
| Before: the close line's leftover checks and the I-110 merge | 102.2 |
| LA run 1 | 10.8 |
| LA run 2 | 11.6 |
| Used of the piece's 600 s | 124.6 |

Not charged to the study's ledger.

## Decisions for you

- **M-2, the LA film: answered "Yes, film it"** (December 4). Run 2 was filmed as it is, with its missed line said
  on screen: see [the film](#the-film). The other way, fixing the hole's overshoot first, was not taken. It would
  need your word, because the stop rule has stopped the check.
- **Still open from before:** SC-1 to SC-6 of the showcase plan, and H-13.

## Where the numbers come from

- **The lines and the measurements:** `documentation/evidence/hivemind-line-merge/M2-la-merge.json` (run 1) and
  `M2-la-merge-2.json` (run 2). Measure again from the saved recording, without SUMO, with
  `python -m experiments.hivemind_join measure M2-la-merge-2 --check la-merge`.
- **The SUMO seconds:** `documentation/evidence/hivemind-line-merge/runs.json`.
- **The timelines, the curve speeds and the first car's easing:** the runs' recordings and their `expert.jsonl`, the
  driver's record of each decision (`terms`, `curve`, `close.ease`). They are not in Git.
- **The start after the loop:** `tests/test_hivemind_la_site.py` recomputes the driver's curve rule along every car's
  way on the built network.
- **The gate:** the runs' saved reports, graded by the benchmark's own function.
- **The film:** `documentation/evidence/hivemind-line-merge/film-la-merge.json`: how each view was drawn and from
  which run, the frame check, what each camera keeps in the picture, and what was seen on watching it.
