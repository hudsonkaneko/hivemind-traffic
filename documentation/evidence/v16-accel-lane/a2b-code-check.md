# Acceleration lane, step A2b: a fair test of the lane

Step A2b of [the acceleration-lane plan](../../highway-merge-accel-lane-plan.md), approved with decision v16-15 ("Yes,
make it fair", November 30, 2026). It's a code check: uncharged, outside the ledger, no held-out row. The full record
is [`a2b-code-check.json`](a2b-code-check.json) beside this file. The run's files are in
`outputs/highway-merge-v16/code-check-accel-a2b/` (not tracked). The code is commit `d0f7862`.

Everything here is SUMO, a kinematic simulation. No physics drive and no 3D model are involved.

**Outcome:** with the test made fair, the lane still doesn't help: 1 of 10 rows passes under the drafted rule and 4
under v15's rules, against 9 on today's roads. Decision v16-12 was answered "Stop the lane track" (December 1, 2026),
so A3, A4 and A5 don't run.

## What was built

### Expert v14

`rule:expert-v14`, in `traffic/v16_rule_expert_v14.py`.
- **Today's roads:** v11's decisions, unchanged. The lane mode switches on only on the acceleration-lane roads,
  recognised by the network file's checksum.
- **On the ramp before the lane:** the speed target is the free road, not the environment's merge plan.
- **On the lane:** the speed target comes from a merge planner.
  - It reads the left lane's cars within 250 m.
  - It tries merge speeds in 0.5 m/s steps and follows each for 15 s. Speed changes at the environment's own rates
    (1.5 m/s² up, 2.0 m/s² down), and v3's lane-end brake applies as in v11.
  - Each gap is checked with the tests a lane change must pass: the environment's projected lane-change mask and
    v3's safety test, within 120 m.
  - It takes the merge speed closest to the gap's speed, and keeps its gap unless another is more than 1.0 m/s
    closer. The target moves at most 0.75 m/s above or 1.0 m/s below the car's speed per decision.
- **The lane change:** v11's.
- **Changed during A2b, before v14 graded anything:**
  - The first draft took each gap's earliest accepted moment. Behind a faster car that is always the slowest
    profile, and on row 10 it slowed a car to 2 m/s. v14 now takes the merge speed closest to the gap's.
  - The first draft kept v10's shorter merge spacing (1.2 s, 3.0 m). On row 24, following a braking SUMO ramp
    car, it asked for a 25.5 m/s³ jerk. v14 now keeps v3's spacing (1.8 s, 4.0 m).

### The same start points

- **Row set `v16-study-accel-b`:** the 420 study rows. On the LA model roads every car starts at its world start
  point on today's road; the pool's worker moves each start onto the new road.
- **Checked offline, no SUMO:** all 180 LA rows of the study seeds, both demands written by the environment's own
  writer. Every vehicle starts within 0.010 m of its start point on today's road, no other attribute changed, and
  there were no errors.

### A drafted grading rule (not approved, grades nothing)

- **`lane_merge_traffic`,** in `experiments/v16_lane_merge_draft.py`. It applies on the acceleration-lane roads only.
- **What it changes:** a merging car's speed match is measured toward the target lane's traffic, not the
  fall-in-behind plan. The traffic speed is the merge gap's front car's, else its rear car's, else the lane's limit,
  capped by the environment's other speed bounds. Everything else is v15's rules.
- **How it runs:** it re-grades recorded episodes offline. Its reading of the episodes matches the recorded grade
  exactly (42 episodes, 53 cars, 22,052 decisions; worst difference 0.0).

## What ran

| Run | Driver | Rows | Episode time |
|---|---|---|---|
| smoke | v14, first draft | 1 | 9.4 s |
| accel-b | v14 first draft; v11 | 10; 10 | 58.2 s; 55.9 s |
| today-v14 | v14, first draft | 18 | 131.4 s |
| accel-b-2 | v14 | 10 | 59.1 s |
| today-v14-2 | v14 | 18 | 130.6 s |
| variant-lane-end-3.5 | v14 with v3's lane-end brake starting at 3.5 m/s² (not adopted) | 10 | 59.0 s |

- **Rows:** "accel-b" is `v16-study-accel-b` rows 8–13 and 22–25, A2's rows with the fair start points. "today" is
  `v16-study` rows 0–13 and 22–25.
- **In all:** 503.6 s of episodes, plus two single-row debug re-runs of the first draft (rows 10 and 22). One
  worker at below-normal priority, in-process, outside the ledger, with start and done lines in the coordination
  master.

## On today's roads, v14 is v11

Both drafts reproduced study-01's v11 runs exactly on all 18 rows: identical traces and identical reports.

## On the acceleration lane

### Rows passed, of 10

| Driver | Start points | Recorded gate | v15's rules | Drafted rule |
|---|---|---|---|---|
| v11 (A2) | A1's | 1 | 5 | 2 |
| v11 | today's | 1 | 4 | 1 |
| v14, first draft | today's | 1 | 2 | 1 |
| **v14** | today's | **1** | **4** | **1** |
| v14, later lane-end brake | today's | 1 | 3 | 1 |
| v11 on today's roads (study-01) | — | 9 | 9 | 9 |

- Under the recorded gate and the drafted rule, the one row passing on the new roads is row 12, which has no merging
  car.
- The drafted rule doesn't apply on today's roads, so it grades them as v15's rules do. On v14's 18 rows of today's
  roads it passes 17, as v15's rules do.

### Cars that qualified as quality merges

| Driver | Start points | Cars | Recorded | v15's rules | Drafted rule |
|---|---|---|---|---|---|
| v11 (A2) | A1's | 8 | 0 | 5 | 1 |
| v11 | today's | 7 | 0 | 5 | 0 |
| v14, first draft | today's | 8 | 0 | 2 | 1 |
| v14 | today's | 8 | 0 | 3 | 0 |
| v14, later lane-end brake | today's | 8 | 0 | 2 | 0 |

### Merge speeds and events, 10 ramp cars each

| Driver | Median | Mean | Range | Cut-ins | Stops before merging | Rows failing jerk or comfort |
|---|---|---|---|---|---|---|
| v11 | 3.5 m/s | 4.38 m/s | 0.64–10.46 m/s | 5 | 0 | 22 |
| v14, first draft | 5.58 m/s | 5.87 m/s | 3.04–8.47 m/s | 7 | 0 | 24 |
| **v14** | **4.62 m/s** | **4.87 m/s** | 0.06–8.81 m/s | 7 | 3 (1 on a free road) | 22 |
| v14, later lane-end brake | 5.66 m/s | 4.70 m/s | 0.06–8.96 m/s | 6 | 4 (2 on a free road), and 2 override episodes | 22, 23 |

For comparison (A2): on today's roads the same cars crossed the yield line at a median 7.9 m/s. SUMO's own ramp cars
on the new lanes merged at a median 6.6 m/s.

## Why the lane doesn't help

- **The binding limit is the environment's lane-change gap acceptance.**
  - 33 gaps of the left lane passed A2's 10 ramp cars while they drove the lane, with 20.9–101.1 m between the cars,
    in traffic at up to 26.8 m/s.
  - Matching the speed of the car behind, the environment's projected mask would accept 9 of them, and the mask and
    v3's safety test together 5. At 15 m/s: 2 and 2.
  - On the lane, v14 ran 3,453 lane-change tests: 3,423 refused and 30 accepted.
- **Not the lane-end rule:** starting v3's lane-end brake at 3.5 m/s² instead of 2.0 changed nothing measurable.
  It passed 1, 3 and 1 rows, with one more jerk row and two override episodes.
- **Not the start points:** making them fair moved v11 from 5 rows to 4 under v15's rules.
- **Not the driver's target:** v14 aims for the left lane's speed and merges faster than v11 (median 4.6 against
  3.5 m/s). It is still far below the traffic, and below today's yield-line speeds.
- **The lane is short:** the model allows 146–166 m of full-width lane (A0).

## The drafted rule

- **It is stricter than v15's rules on the new roads:** fewer cars qualify (above). Both drivers merge far below the
  traffic's speed, and the rule keeps the ending lane's runway bound.
- **Its known limits,** as its docstring records:
  - with no car in range, the traffic speed is the target lane's limit, which can be above the traffic there;
  - a car still running fast near the lane's end misses under the runway bound.
- **Status:** not approved. With the lane track stopped, it grades nothing.

## Corrections made during A2b

- **No blind spot.** During A2b I wrote into v14's first notes and the draft rule's limits that the environment's
  neighbour search couldn't see a through-lane car behind the lane's start. That was wrong: its rear search follows
  the other car's route as well as ours.
  - On every lane decision of the A2b runs, its left-lane gaps equalled v14's own check: front 2,997 equal and 456
    with no car on either side; rear 3,153 and 300.
  - All 3,453 lane-change tests came out the same, so v14's extra check changes nothing. It is kept as run.
  - The notes, the draft rule and the test are corrected in `d0f7862`.
- **Not the lane-end rule.** My working guess during A2b, that v3's lane-end brake was the binding limit, was
  refuted by the variant run.

## Decisions

- **v16-15, "Yes, make it fair"** (November 30): done here.
- **v16-12, "Stop the lane track"** (December 1, 2026): A3, A4 and A5 don't run, and v16-13 and v16-14 fall away.
  - Today's roads stay.
  - The new networks, case ids, row sets, expert v14 and the drafted rule stay in the code, built and unused.
  - v14 isn't registered in the benchmark, and the drafted rule grades nothing.

## The JSON record

[`a2b-code-check.json`](a2b-code-check.json) holds:
- every run's rows, with each ramp car's start, merge time, speed and position;
- the identity check against study-01;
- the drafted rule's grading per row and per car;
- the environment-against-v14 agreement counts;
- the gap totals and the same-start check.
