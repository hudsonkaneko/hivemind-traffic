# Competency rows on four parts of the LA model (steps ls-01 to ls-03)

December 6, 2026, branch `2026-12-03-isaac-live-test`. **SUMO only; nothing here is physics.**

The user: "remember the tests we used to run to prove competency? use the new model for a bunch of those tests are
various parts of the highway model not just one section".

## What ran

- **The tests:** the hive-mind track's merge rows (4, 8, 12 and 16 of 16 cars ours on a yield ramp; the end goal's
  marks M4 to M6) and the benchmark's dense following case (8 of 16), graded exactly as the hive-mind benchmark grades
  them (`experiments/hivemind_benchmark.py`; the table uses option 1, the grading held-out-7 was reported with).
- **Where:** new row set `la-sections-01` (`traffic/la_sections.py`). It covers every merge of the LA model with the
  environment's corridor shape:
  - Adams (CA-110 SB) and Pasadena (CA-110 NB), the benchmark's own corridors;
  - the centre (I-10 WB, off the SE loop, down through the stacked decks);
  - the NW-loop exit (I-10 EB).
- **Seeds:** 8 seeds no driver had run, 7,407,001 to 7,407,008.
- **Rows that cannot be built:**
  - **NW-loop merges, at any seed.** The traffic generator cannot start a car on its 37 m ramp lane: it needs the first ramp car's front at least 10 m in plus its stopping room, and at most 9.5 m is left.
  - **One NW-loop following row (seed 7,407,007).** The generator cannot fit its 16 cars on the 150 m road before the merge.
  - **What is left:** 127 rows. Adams, Pasadena and the centre have 40 each (32 merge, 8 following); the NW loop has 7 following rows.
- **Drivers:**

  | Driver | What it is |
  |---|---|
  | `rule:hivemind-v09-ramp` | The live scene's driver |
  | `rule:hivemind-v05` | The cooperative driver the old tests were run with |
  | `rule:expert-v12` | The project's best driver without messages |
  | `rule:hivemind-v10-ramp` and `rule:hivemind-v11-ramp` | Two fixes of v09, made after step ls-01 (see below) |

- **Cost:** ledger phase `hivemind-15`, own allowance 750 s, 577.5 s used:

  | Step | What ran | Charged |
  |---|---|---|
  | ls-01 | v09, v05 and v12 | 328.8 s (failed batch, recovered from disk; canary and parity matched) |
  | ls-02 | v10 | 121.7 s |
  | ls-03 | v11 | 127.0 s |

  Uncharged plumbing and code checks took about 80 s of SUMO. Re-runs with positions recorded for stills reproduced the saved traces exactly.
- **Development rows from ls-02 on.** After ls-01 these rows are development rows for the ramp driver, because v10 and v11 were shaped on what ls-01 showed.

## Results (option 1; rows passed)

| Section | Test | v11 | v10 | v09 (live) | v05 | v12 |
|---|---|---|---|---|---|---|
| Adams | merge | 4/32 | 4/32 | 4/32 | 31/32 | 31/32 |
| Pasadena | merge | 5/32 | 5/32 | 3/32 | 26/32 | 26/32 |
| Centre | merge | 3/32 | 3/32 | 3/32 | 29/32 | 31/32 |
| All four | following | 31/31 | 31/31 | 31/31 | 31/31 | 31/31 |
| **All** | **merge** | **12/96** | **12/96** | **10/96** | **86/96** | **88/96** |

| Driver | Collisions | Emergency braking | Cut-ins | Stops | Free-road stops | Override episodes | Mean merge done |
|---|---|---|---|---|---|---|---|
| v11 | 0 | 2 | 11 | 21 | 18 | 104 | 16.2 s |
| v10 | 1 | 5 | 11 | 18 | 15 | 103 | 15.9 s |
| v09 (live) | 1 | 4 | 16 | 36 | 28 | 177 | 17.3 s |
| v05 | 0 | 0 | 1 | 1 | 1 | 0 | 18.4 s |
| v12 | 0 | 0 | 0 | 0 | 0 | 0 | 19.9 s |

- **The old competency drivers hold up on the new parts of the model.**
  - Merge rows: v05 passes 90% (86 of 96) and v12 92% (88 of 96), with no collision.
  - On the centre corridor, which no benchmark had used: v05 29 of 32, v12 31 of 32.
  - Every following row passes for every driver.
- **The live scene's driver does not pass the merge test.**
  - v09 passes 10 of 96 merge rows.
  - It has one collision (Adams, 16 of 16, seed 7,407,005). There a ramp car and a main-road car, both ours, enter the merge junction side by side at about 5 m/s. This was checked on a top-down still of the recorded positions.

## Why the ramp driver fails, and what was fixed

The gate fails a merging car when its speed stays more than 2 m/s from the road's speed reference after the merge, or when a neighbour brakes harder than 3 m/s². Of v09's 159 failing merging cars:
- 147 match the reference less than 80% of the time;
- 33 make a neighbour brake harder than 3 m/s².

Two faults were found in the traces and fixed:

1. **Braking held up by the smoothing rule.** `_smooth` slows a rise in the command to 0.05 m/s² a decision. That rule was meant for PhysX cars cruising. It also slowed a rise out of braking:
   - **The example:** a ramp car came out of a one-step hold at −2.6 m/s² and kept braking for 4.5 s with nothing ahead, from 13.8 down to 5.5 m/s (row 9).
   - **How common:** 769 car runs, 10,815 decisions.
   - **The fix (v10):** only a rise above zero is slowed.
2. **A hold that cannot work.** A ramp car with no gap is held short of the conflict point, even when it is already too close and too fast to stop. In row 9 that was 7 m at 13.5 m/s, about 13 m/s² needed. It brakes and enters anyway, slower, in front of the main-road car.
   - **The fix (v10):** such a car goes through at speed instead.
   - **v10 measured too strictly.** It judged the stop to the hold mark, 2 m short of the point. A 5.2 m/s car that could have stopped then went on and was hit (row 103, centre).
   - **v11 corrects it:** the need is measured to the point itself, and only from 8 m/s.

**With both fixes (v11):**
- no collision;
- half of v09's stops and overrides;
- 11 cut-ins against 16.
- The gate count barely moves: 12 of 96.

**What is left is a difference in design, not a bug.**
- **How the gate grades.** Its speed reference starts when the ramp car enters the yield zone and rises at a steady rate.
- **What v05 and v12 do.** They wait at the line, crawling at about 1 m/s for up to 12 s. The reference restarts there and they follow it up.
- **What the ramp driver does.** It was built for the live scene's "no car stopping" goal. It slows inside the zone to fit its planned gap, then accelerates at no more than 1.5 m/s². That cap is the PhysX car's drive limit, so the car stays about 3 m/s under the reference.

Passing this gate would mean either:
- waiting at the line, as v05 does, which the live scene was built to avoid; or
- doing all the gap-fitting slow-down before the yield zone and arriving at road speed. That is a rework of the ramp plan, not a setting.

## Not done

- **v10 and v11 are not in the live scene.** It still runs v09.
- **Neither fix has been checked in the live SUMO runs or with physics.** The smoothing rule exists because of physics flags, and v10 changes it below zero only.
- **No gate, environment rule or held-out row of another set was changed or run.**

## Files

- **Rows:** `traffic/la_sections.py`.
- **Drivers:** `traffic/ramp_driver.py` (`RAMP_V10`, `RAMP_V11`, `RampMergeV10`, `RampMergeV11`); `experiments/hivemind_pool.py`.
- **Steps:** `experiments/hivemind_benchmark.py` (phase `hivemind-15`, prefix `ls`); `configs/evaluation/slim/hivemind-ls-0{1,2,3}.json`.
- **Evidence:** `documentation/evidence/hivemind-benchmark/ls-0{1,2,3}/`.
