# Held-out-7: how the gate grades the approach at a yield entry

Decision v16-16 of [plan v16](../../../highway-merge-training-plan-v16.md#decisions-for-you), answered "Keep it as
is" (December 1, 2026). Offline and read-only: expert v12's saved held-out-7 episodes were read again. Nothing was
simulated or charged, and no held-out row was run. Everything here is SUMO, a kinematic simulation.

**Outcome:** the approach stays graded and nothing is regraded. Held-out-7's 189 of 210 stands, and no gate changed.

The numbers come from [`approach-review.py`](approach-review.py), which writes
[`approach-review.json`](approach-review.json) beside this file. It first reproduces every row's recorded verdict
under option 1 (189 of 210). The episodes it reads are in `outputs/highway-merge-v16/benchmark/held-out-7/` (not
tracked).

## The question

- **Asked by the hive-mind track** (its decision H-21, "Yes, ask it", December 1). It found that at a yield entry
  most of its drivers' speed-match failures are misses on the approach, before the car commits. Its write-up is
  `documentation/hivemind-gate-question-v01.md` on branch `2026-11-29-hivemind-mappo`.
- **How the approach is graded today** (`experiments/v15_regrade.py`'s rules R1–R3, with option 1's queued-rear
  rule):
  - A graded car's window runs from 8 s before its merge completes to its stable merge. The car must match on at
    least 90% of the counted samples.
  - At a yield entry the reference starts at the car's speed and rises at most 1.5 m/s² (or the drive ceiling)
    toward the road target of the environment's gap plan. A sample matches within 2 m/s of the band.
  - The gap plan judges only the nearest car ahead and behind. The reference restarts at the stop-line crossing
    (R2), but samples before the crossing are graded against the rising reference.

## What the saved episodes show

- **11 rows fail on the speed band** under option 1. Two are I-110 rows (42 and 70) with no yield entry, so they're
  outside this question. The other 9 are yield entries: Pasadena rows 8, 10, 36, 50, 120 and 162, and Adams merge
  rows 51, 93 and 95.
- **Those 9 rows have 10 failing cars** (row 36 has two).
  - Every one misses before the stop line, always too slow: 310 samples, all below the band.
  - After the line, 9 of the 10 match on every sample. Row 50's car also misses 85 of its 96 samples after it.
- **The 310 misses before the line,** against the gap plan and v12's own record at each decision:

  | What v12 was doing | Samples |
  |---|---|
  | Heading for the plan's own gap (waiting only for the plan's front car, or for nothing) | 249 |
  | Waiting for a car the plan doesn't name | 61 |
  | Yielding to the car the plan would merge in front of | 0 |

  - By v12's phase: 195 after it had committed to its gap, 69 while it held, 46 while it ran up.
  - Per car, the median speed in the missed samples is 3.1–8.3 m/s, where the plan's target is 8.8–20.1 m/s.
- **What-if, not a result:** with no sample before the stop line counted, and every other check kept, v12 would pass
  196 of 210.
  - Rows 8, 36, 51, 93, 95, 120 and 162 would pass, and none would be lost.
  - Rows 10 and 50 still fail the per-car comfort or control check, and row 50 also fails the speed band.

## Why the grading stays

- **For v12, the approach misses mostly measure a slow approach.** v12 heads for the same gap as the plan but gets
  there slower, mostly after it has committed. The yardstick is crude: the plan judges only the nearest two cars, and
  the reference keeps rising while the car holds.
- **Not "from the commit":** grading from the driver's own commit reads the driver's state, not the environment's
  record, so a driver that commits late would escape the grade. Plan v16's added rules read only what the environment
  records.
- **Not "from the stop line":** it can't see a car crawling up to the line.
- **No regrade:** no claim made so far changes.
- **Not built:** a new environment-only measure of what the approach costs, such as delay at the line beyond the
  plan's crossing time, entry speed and the loss to the cars behind. If one is wanted later, it would be fixed before
  any run and tried on fresh rows for both tracks.

## Correction

My first report to the hive-mind session said 9 failing cars, 8 of them matching after the line. It should have
said 10 and 9. The same day I sent a correction and recorded it in the coordination master. The 249 and 61 split
and the 196 what-if were right as first sent.
