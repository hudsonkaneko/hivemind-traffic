# Live scene: the merge without the queue (v01)

December 6, 2026. Branch `2026-12-03-isaac-live-test`. Everything here is the live LA scene as a kinematic SUMO run
(`--scene la` without `--physics`). Nothing was driven in physics. No benchmark row, gate or network changed.

## What the user asked

After the screen recording of the live app (2,000 cars, 24 driven by the policy, Adams merge view):

> ok there is way too muhc slowdown on the merge, the sumo cars should be able to merge closer and faster, they
> sholnd't be slowign down when merging they should be speeding up and adjusting speed to continue going forward. they
> should never slow down that much

## What was wrong

Measured on six 180 s runs of the scene as it was (seeds 1 to 6, every corridor car's speed logged each 0.1 s, the
first 30 s left out):

- The main road's right lane stood in a queue over its last 160 m before the merge: median 2.2 to 5.8 m/s. The two
  other lanes ran at 17 to 22 m/s.
- 42 of 45 ramp passes dropped under 5 m/s; ramp cars crossed the 43 m junction lane at a median 3.3 to 5.0 m/s.
- The flows were far below a lane's capacity: about 4 ramp cars and 15 to 19 right-lane cars a minute.

Three causes, each checked by a run:

1. **A queue that cannot clear.** The benchmark's SUMO drivers keep 1.5 to 2.0 s and pull away at 1.6 to 2.2 m/s².
   Cars left the queue about one every 3 s, the rate they arrived at. So one hard brake at the merge made a queue
   that stayed for the rest of the run, and its cars could not change lane into 20 m/s traffic.
2. **SUMO's main-road cars do not react to a ramp car.** The corridor's merge is a priority junction with no
   acceleration lane. A main-road car ignores a ramp car until it is inside the junction.
3. **The ramp driver follows the queue down.** `rule:hivemind-v09-ramp` plans its arrival at the speed of the traffic
   it sees, so a slow right lane gives slow merges, and our main-road cars brake to let them in.

## What changed (live scene only)

| Change | Where | Before | After |
|---|---|---|---|
| SUMO drivers' time gap | `traffic/live_profiles.py` | 2.0 / 1.75 / 1.5 s | 1.3 / 1.1 / 1.0 s |
| SUMO drivers' acceleration | same | 1.6 / 2.0 / 2.2 m/s² | 2.2 / 2.6 / 3.0 m/s² |
| Corridor merge node | `traffic/la_live.merge_network` | priority (ramp yields) | zipper (both ways take turns) |

- The profiles keep their names, speed factors and 4.5 m/s² braking. They apply to the corridor's SUMO cars and to
  the background's.
- The zipper node is in a copy of the corridor network, compiled from the corridor's own node, edge and connection
  files with the builder's netconvert arguments. Only the node's type differs. The copy is written on first use to
  `outputs/live-loop/la-corridors-zipper-01/<corridor>/`. The background network already used zipper nodes.
- The driver is unchanged (`rule:hivemind-v09-ramp`). Our cars ignore SUMO's junction rules either way.
- The physics scene (`--physics N`) keeps the benchmark's profiles and the priority node. It was checked with those
  and has not been driven with the new ones.
- The benchmark keeps `traffic/highway_v05_demand.PROFILES` and its networks. `tests/test_live_merge.py` pins this.

## Result

Adams corridor, 2,000 cars in the scene, 51 on the corridor, 24 of ours. Speeds are medians in m/s after the first
30 s. "Hard brakes" are 0.1 s steps at -4.5 m/s² or harder.

| Seed | Right lane, last 160 m | Ramp, last 70 m | Junction lane | Ramp passes under 5 m/s | Cars through in 150 s | Hard brakes: ours / SUMO |
|---|---|---|---|---|---|---|
| 1 before | 4.4 | 4.4 | 5.0 | 5 of 5 | 163 | 0 / 39 |
| 1 after | 13.8 | 11.9 | 9.8 | 1 of 11 | 209 | 18 / 123 |
| 2 before | 2.8 | 3.9 | 3.3 | 8 of 9 | 157 | 24 / 37 |
| 2 after | 18.2 | 12.0 | 11.8 | 2 of 16 | 198 | 43 / 98 |
| 3 before | 3.5 | 4.1 | 4.5 | 7 of 7 | 158 | 11 / 50 |
| 3 after | 21.3 | 17.8 | 16.6 | 0 of 9 | 204 | 13 / 76 |
| 4 before | 3.6 | 3.5 | 4.6 | 7 of 7 | 177 | 3 / 134 |
| 4 after | 19.6 | 17.9 | 17.2 | 1 of 14 | 200 | 15 / 42 |
| 5 before | 2.2 | 3.0 | 3.3 | 10 of 10 | 153 | 13 / 32 |
| 5 after | 21.7 | 19.6 | 18.5 | 0 of 4 | 203 | 14 / 45 |
| 6 before | 5.8 | 2.5 | 5.0 | 5 of 7 | 182 | 19 / 88 |
| 6 after | 20.8 | 16.5 | 15.1 | 0 of 11 | 202 | 11 / 65 |
| 7 after | 17.4 | 14.2 | 12.8 | 0 of 10 | 191 | 42 / 166 |

- Ramp passes under 5 m/s: 42 of 45 before, 4 of 75 after. One ramp car still stopped (seed 4).
- No collision in any run, before or after. No safety override of ours in the after runs.
- Background (whole model; before on seeds 1, 2, 6 and 7, after on seeds 1 to 5): mean speed 15.4 to 15.6 m/s
  before, 18.2 to 18.6 after; cars under 5 m/s 5.6 to 6.7% before, 4.2 to 6.4% after; stopped cars 0.6 to 2.7%
  before, 0.6 to 2.4% after (seed 1: 0.65% to 1.2%); no collision or emergency braking either way.
- Other corridors, one run each with the change: Pasadena and centre have no collision and no ramp pass under 5 m/s
  (right lane about 20.6 and 19.1 m/s, measured with Adams' window, so rough on these roads). The NW loop has no
  collision but its ramp cars still crawl (7 of 11 under 5 m/s): its ramp is 55 m long and it queued before this
  change too.

**Not better:** hard braking. Over seeds 1 to 6, SUMO cars made 380 hard-brake steps before and 449 after (more on
four of the six seeds); our cars made 70 before and 114 after. Cars follow closer, so a cut-in costs a harder brake.
Seed 1's right lane is the slowest after the change (13.8 m/s).

## What was tried and dropped

All on the Adams corridor, 180 s runs.

| Idea | Result |
|---|---|
| Driver `rule:hivemind-v05` | Right lane 8.0 m/s on seed 1; with a move-over, ramp cars stood at the line on seeds 2 and 3 |
| Driver `rule:expert-v12` | Right lane 18.4 m/s, but no ramp car entered after 30 s |
| Ramp drivers v11, v12, v13 | Right lane 2.0 to 7.8 m/s |
| SUMO right-lane cars forced to move left | 2 to 4 collisions |
| The same, only into safe gaps | Helped one seed; 57 to 84 hard brakes in the next lane |
| SUMO cars yielding to a projected ramp car (hand-written) | Right lane 4 to 12 m/s |
| Zipper node alone | Right lane 5.0 to 15.6 m/s |
| Ramp plans aimed at 10 m/s or more, on the zipper | No change at all: the plan's settings do not bind there |
| Closer drivers alone (priority node) | Right lane 3.6 to 18.7 m/s; 65 to 135 hard brakes of ours |
| Zipper + closer drivers + keener lane changes | As good as the adopted pair; 61 hard brakes of ours on one seed |

## Evidence

- Traces: `outputs/live-loop/merge-trace-2026-12-06/<run>/trace.json` (not in Git). Before: `base`, `v09-s2` to
  `v09-s5`, `none-s6`. After: `new-adams-s1` to `-s5`, `zipper-brisk-s6`, `-s7`, `new-pasadena-s1`, `new-centre-s1`,
  `new-nwloop-s1`.
- Recording of the app after the change (kinematic SUMO replay, 0.66x real time):
  `outputs/hivemind-mappo/live-recording-2026-12-06/live-app-2000-cars-merge-after-fix.mp4`. Its run had no collision
  in 90 s of simulated time; the panel showed the policy section at a mean 76 km/h.

## Open

- The physics scene has not been driven with the zipper node or the closer drivers.
- The NW-loop ramp still queues.
- The app's window title still says "I-110"; the scene is the LA model.
