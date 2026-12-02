# Hive-mind cars: what plan v02 showed, and whether the goal was reached (analysis v02)

Written by Claude (the "hivemind mappo solver" session) on December 1, 2026, on branch
`2026-11-29-hivemind-mappo`. It closes [hive-mind plan v02](hivemind-mappo-plan-v02.md) and scores the work
against the [end goal](hivemind-end-goal-v01.md).

**Asked (December 1, 2026):** "Yes, write it", in answer to "Write the closing analysis of plan v02 (a document, no
runs)?", and with it:

> did you achieve the goal performance?

**What everything below is:** SUMO only. Nothing has been driven with physics. "Our cars" are the cars the driver
controls; "human drivers" are SUMO's own background cars. A traffic pattern is one road at one seed. Rows pass
under option-1 grading, the grading the fresh rows have been reported with. In plan v02 every comparison is with
`rule:hivemind-v05` on the same rows and seeds; expert v12 was not run in this plan. No row was simulated for this
document.

## The short version

- **No, the goal performance was not reached.** The end goal asks that 85% of merge rows pass, and 80% of the
  rows where all 16 cars are ours, on rows nobody tuned on.
  - The track's driver, `rule:hivemind-v05`, passes 82.5% and 71% on its first held-out set, and 68% and 50% on
    the newer fresh set.
  - No driver built in plan v02 closes that gap. The best count on fresh rows is 76%, from a variant that adds
    326 s of road time.
  - The exam the end goal describes has not been run.
- **The safety marks are met so far:** no collision and no emergency braking in any row of plan v02's
  comparisons.
- **Plan v02's idea worked as a mechanism and not as a result.** Giving every ramp car a place and a helper's
  commitment made requests complete and moved the later ramp cars 3.4 s sooner on development rows. On fresh
  rows at the two ramps it does not beat v05.
- **The one lead it left did not repeat.** A longer time limit on a request looked worth 6 of 20 fresh I-110
  rows. On 40 new rows it fixed two and broke one.
- **v05 stays the track's driver.** It is plan v01's result, unchanged.
- **Three things learned hold across the row sets.** The merge gate grades an early cooperative merge as too
  slow; a slow entry is paid for by the cars behind; and with half the cars ours v05 fails about 4 in 10 I-110
  rows, where requests cannot help.
- **Fixing the rule before each run did its job.** Twice it kept me from claiming more than the rows showed:
  `-near`'s 76 fresh rows, which came with 326 s more road time, and my own forecast of 74 of 100.

## Against the end goal

The exam has not run, so nothing here is the exam's verdict. These are the nearest numbers there are, with the
rows each comes from. "First held-out" is plan v01's set, run once (80 fault-free rows and 20 fault rows).
"Fresh" is plan v02's Phase 3 set (100 rows, run once).

### Must pass

| Mark | Pass mark | Where it stands | |
|---|---|---|---|
| M1, collisions | 0 | None in v05's 100 first held-out rows, and none in the 1,216 rows this track's drivers ran in Phases 2 and 3 and the two later steps | Met so far |
| M2, emergency braking | No more than v12 | First held-out: 0 against v12's 5. None in those 1,216 rows | Met so far |
| M3, cut-ins | No more than v12 | First held-out: 4 against 3. Fresh: 7, with v12 not run | Missed by one; not known on the newer rows |
| M4, merge gate, all rows | 85% | v05: 82.5% (66 of 80, first held-out) and 68% (fresh). Best v06 variant on fresh rows: 76% | **Missed** |
| M5, merge gate with all 16 ours | 80% | v05: 71% (17 of 24, first held-out) and 50% (15 of 30, fresh). `-near` 67%, `-first` 57% on fresh rows | **Missed** |
| M6, no harm with 4 of 16 ours | At least v12's count | First held-out: 15 against 14. v12 not run since | Met there |
| M7, better than v12 by pattern | p under 0.05 over 60 patterns | First held-out: better on 7 of 24 patterns, worse on 2 (p = 0.18). Not run since | Not shown |
| M8, radio faults | No collision; at least v12's count | First held-out: 14 against 14 | Met there |
| M9, project benchmark | 189 of 210 | v05 has not run on a fresh set of those cases | Not known |

### The cooperation itself

| Mark | Pass mark | Where it stands | |
|---|---|---|---|
| C1, later ramp cars get a gap (all 16 ours, the two ramps) | At least half | v05: 0 of 42 on fresh rows. `-near`: 23 of 42. `-first`: 11 of 42. v06 on development rows: 21 of 36 | Missed by v05. Reached by `-near`, which fails on road time |
| C2, time to merge (all 16 ours, the two ramps) | 2.0 s sooner than v12, per car | v05: 0.6 s (first held-out). On fresh rows the later ramp cars finish 1.3 s sooner than v05's under `-first` and 0.2 s under `-near`. On development rows, 4.2 s sooner under v06 | Missed on fresh rows |
| C3, entries under 10 m/s | A third fewer than v05 | Fresh: v05 108 of 178, `-first` 98, `-near` 117. Development: v05 127 of 168, v06 91 | Missed |
| C4, helping pays | 3 times | v05 against v12: 6 times (first held-out). v06's added cooperation against v05, on development rows: the ramp cars finish 959 s sooner and our other cars 725 s later, which is 1.3 times | Met by v05. The added cooperation does not pay 3 to 1 |
| C5, the gain grows with the share | Not negative; largest at 12 or 16 | v05 against v12: +1, +2, +3 and +4 rows at 4, 8, 12 and 16 of 16 (first held-out) | Met there |

- **C2 and C4 are measured against v05 here,** because v12 was not run in plan v02. The marks are written
  against v12.
- **Stretch goals.** S1 (close following) stands where plan v01 left it. S2 (learning) is not met: MAPPO changed
  nothing in plan v01, and plan v02 did not try again. S3 (physics) has not been started.

## What was built

| Piece | Where | State |
|---|---|---|
| The merge order: a place for every ramp car in its line | `traffic/hivemind_order.py` | Built; off in v05 |
| The early ask and the binding commitment (a helper that has agreed may not withdraw) | `traffic/hivemind_driver.py`, `traffic/hivemind_ghost.py` | Built; off in v05 |
| Driver v06 and its variants (`-order`, `-early`, `-near`, `-near-fast`, `-first`, `-firm`), five fault checks, and v05 with a 30 s limit | `experiments/hivemind_pool.py` | None adopted |
| The count of the room for an early ask | `experiments/hivemind_room.py` | Used in Phase 0 |
| The scoreboard of the end goal's marks for any finished run | `experiments/hivemind_marks.py` | In use |
| Four comparisons with their rule fixed before the run | `experiments/hivemind_phase2.py`, `hivemind_phase3.py`, `hivemind_time_limit.py`, `hivemind_confirm.py` | Run |
| Two new row sets | `traffic/hivemind_scenarios.py` | `hivemind-val2` (100 rows, one use left) and `hivemind-confirm-i110` (40 rows, used up) |

249 tests of this track pass. Nothing of the main session's or Codex's was edited.

## Performance

### Rows passing

| Rows | How many | v05 | v06 | `-near` | `-first` | v05 with a 30 s limit |
|---|---|---|---|---|---|---|
| Development rows (Phase 2) | 120 | 98 | 96 | 106 | 69 of the 80 it ran (v05 66) | 99 |
| Fresh rows (Phase 3) | 100 | 68 | not run | 76 | 70 | not run |
| New I-110 rows (the confirmation) | 40 | 29 | not run | not run | not run | 30 |

| Patterns passing | Of | v05 | v06 | `-near` | `-first` | v05 with a 30 s limit |
|---|---|---|---|---|---|---|
| Development rows | 36 | 23 | 22 | 26 | 15 of 24 (v05 15) | 24 |
| Fresh rows | 30 | 9 | not run | 13 | 10 | not run |
| New I-110 rows | 20 | 11 | not run | not run | not run | 11 |

- Only the last two lines of each table are numbers on rows the drivers were not shaped on.
- No planned comparison by pattern reaches p under 0.05 in either direction. The nearest in a driver's favour
  is `-near` on fresh rows: better in 13 patterns and worse in 6 (p = 0.17).
- One unplanned split did: the fresh I-110 rows, where `-first` was better in 6 of 10 patterns and worse in none
  (p = 0.03). The confirmation did not bear it out.

### The fresh rows, by road

| | v05 | `-first` | `-near` |
|---|---|---|---|
| I-110 lane end, 20 rows: rows passing | 9 | 15 | 16 |
| The two yield ramps, 80 rows: rows passing | 59 | 55 | 60 |
| The two ramps: seconds on the road, all 16 vehicles | | 5 fewer | 406 more |

The split by road was made after the run. The confirmation later showed how much of the I-110 line was that set
(see "The lead that did not repeat").

### Safety

- **No collision and no emergency braking** in the 1,216 rows this track's drivers ran in Phases 2 and 3 and the
  two later steps.
- **Cut-ins never above v05's on the same rows:** 3 for v05 on the development rows and 1 or 2 for the v06
  drivers; 7 on the fresh rows for v05 and `-first`, 4 for `-near`; 3 and 3 on the new I-110 rows.
- **Stops:** `-near-fast` recorded 8 stops on the development rows and 3 stops on an open road, and was dropped.
  No other driver had more stops than v05 on the same rows.

### Movement

| | v06, 120 development rows | `-first`, 100 fresh rows | `-near`, 100 fresh rows |
|---|---|---|---|
| Later ramp cars' merges, each, against v05 | 3.4 s sooner | 0.8 s sooner | Level |
| Later ramp cars under 2 m/s (v05) | 79.6 s (152.9 s) | 116.0 s (119.1 s) | 255.4 s (119.1 s) |
| Later ramp cars through a helper's gap (v05) | 36 of 82 (1) | 16 of 112 (3) | 38 of 112 (3) |
| Our ramp cars' last decisions, in all | 959 s sooner | 89 s sooner | 54 s sooner |
| Our other cars' last decisions, in all | 725 s later | 38 s later | 373 s later |
| Seconds on the road, all 16 vehicles | 222 fewer | 55 fewer | 326 more |

## What worked

1. **Requests complete once every ramp car has a place.** On the development rows v06 completed 118 requests
   where v05 completed 38, and 36 of the 82 later ramp cars merged through a gap a helper opened, where one did
   under v05.
2. **The commitment was safe.** A helper that has agreed may not withdraw, and its ramp car may run up before
   its own gap test passes. That is the step that caused a collision in plan v01's driver v02.
   - In the fault checks on one row, the car that ran up braked as hard as it could, 30% of messages were lost,
     and the helper's radio failed in the middle of a run-up. None gave a collision or emergency braking.
   - Nor did any of the 1,216 rows after them.
3. **The ramp cars moved.** On the development rows the later ramp cars finished 3.4 s sooner each under v06 and
   spent half the time under 2 m/s.
4. **Fixing the rule first, then running once.** Each comparison had its rows, drivers and pass rule committed
   before the run, so a result I did not want could not be read differently afterwards.
5. **Checking that two drivers drive the same.** Comparing saved traces showed exactly where a change acts: the
   time limit changes none of the 96 development ramp rows, and at I-110 `-first` is v05 with the longer limit
   on every row both ran. Neither needed a new run.

## What didn't work

### At the ramps, the cars behind pay

- **A ramp car let in early enters at 7 to 10 m/s ahead of a stream at 21 to 24 m/s.** These ramps have no
  acceleration lane. The helper and the cars behind it slow until the ramp car is up to speed. Under v05 the
  ramp car waits for the stream to pass, and the stream loses nothing.
- **What that costs.** In the rows I read car by car, a ramp car that crossed its line at 11 to 15 m/s cost the
  helper 2 to 5 s, one at 6 to 8 m/s about 6 s, and one at 2 to 5 m/s 9 to 13 s.
- **Over whole sets.** On the development rows the ramp cars gained 959 s and our other cars lost 725 s. On the
  fresh rows under `-near` the ramp cars gained 54 s and our other cars lost 373 s.
- **Limiting the run-ups did not rescue it.** `-first` lets only the first car in a line run up, and only while
  it can still cross at 11 m/s. It passes 55 of the 80 fresh ramp rows to v05's 59.

### The gate grades the early merge as too slow

- **All 11 development rows that v06 loses fail the same way:** one ramp car's speed match, at 0.68 to 0.87
  where 0.9 passes. In ten of them that car finished its merge 4 to 17 s sooner than under v05.
- **Why.** The gate grades the 8 s before a merge ends against a reference that climbs while the environment's
  planner says go. The planner sees only the nearest car ahead and behind, so on the approach it says go. A car
  that slows there to keep its place is under the reference. Under v05 the same car merges later, and its 8 s
  fall at the line, where the planner says wait.
- **Seven of the 11 are rows where every car is ours,** and five of those are among the rows where v06 saves
  the most road time.
- **The driver that avoids it pays elsewhere.** `-near` keeps close to the planner's target and passes 106
  rows, but its cars then start their run-ups from a crawl.

### Development gains did not carry over

- **`-near` at the ramps:** 6 more rows than v05 on the development rows, 1 more on the fresh rows.
- **v05 itself:** it passes 82% of the development rows and 68% of the fresh ones.
- **With every car ours at I-110, v05 fails** 2 of 12 development rows, 7 of 10 fresh rows and 3 of 20 new
  rows. A set of 10 or 12 seeds on one road can sit far from the others.

### The lead that did not repeat

- **What I saw.** On the fresh rows `-first` passed 15 of the 20 I-110 rows to v05's 9, with no run-up on a
  commitment there. Under v05, 24 of 53 agreed requests on those rows had timed out at 15 s, and the v06
  drivers' requests may last 30 s.
- **What the test by itself showed** (step `tl-01`, development rows). The limit changes nothing at the ramps
  and gains one I-110 row of 24. From the traces, `-first` is v05 with the longer limit at I-110. I then worked
  out that v05 with a 30 s limit would pass 74 of the 100 fresh rows.
- **What new rows showed** (step `tc-01`, 40 rows, run once). Better in 2 of 20 patterns and worse in 1. The bar
  I had fixed needed at least 6 better with none worse.
- **Why it went wrong.** I picked the lead from the one set where v05 failed most at I-110, by a split made
  after the run. The limit does end the timeouts (32 to 6 on the new rows), but a timeout rarely decides a row.
- **My mistake was the forecast, not the test.** I wrote down "74 of 100" from an untested lead. The
  confirmation was the right next step, and it is why the number was never claimed as a result.

### Variants dropped

- **`-early`** (slow early for the place, all the way): 90 development rows to v05's 98.
- **`-firm`** (stop firmly at the line and ask again at once): cars ran up from a standstill and their helpers
  finished 10 to 13 s later. Dropped after three rows.
- **`-near-fast`** (refuse a slow run-up at the last moment): the refused car crawled 8 to 10 s more and crossed
  at under 1 m/s.

## What holds across the sets

1. **When every car is ours, the merge gate and the road time pull against each other.** A cooperative merge
   that is sooner for everyone can fail the gate's speed match. It showed on the development rows (the 11 rows
   above) and is how the gate's reference is built, not something a driver can fix.
2. **A slow entry is paid for by the cars behind.** On the development rows our other cars lost three seconds
   for every four the ramp cars gained. Cooperation at these ramps moves waiting from the ramp car to the
   stream, and removes little of it.
3. **With half the cars ours, v05 fails about 4 in 10 I-110 rows in every set:** 4 of 12, 4 of 10 and 8 of 20.
   All but one of the 16 fail on the merging car's speed match or on a neighbour braking hard. Requests between
   our cars cannot fix a merge among human drivers.
4. **Requests collide.** On the development rows 135 of v06's 310 asks were declined, mostly because the car
   asked was already holding a gap for another, and were asked again 3.0 s later. The fix is built
   (`ask_again_s`) and was never measured alone.

## What would have to change

These are my judgments from the findings above. None has been tested.

1. **Settle the gate question first** (decision H-21). The clearest thing standing between cooperative merges
   and the pass marks is how an early merge is graded.
   - It can be sized without any run: grade the saved episodes again with a merging car's 8 s counted from the
     moment it commits, and see what each driver would pass.
   - If all 11 lost rows passed, v06 would pass 107 of the 120 development rows. That is arithmetic on
     development rows, not a result.
   - The gate is the main session's, and whether an early merge at a lower speed is a good merge is your call.
     Changing a gate after missing a mark needs a reason that stands apart from the mark.
   - **Sized later the same day** in [hivemind-gate-question-v01.md](hivemind-gate-question-v01.md), from saved
     episodes. It is bigger than these 11 rows and not particular to cooperation: with a car's speed not graded
     before its commit, v05 would pass 85 of the 100 fresh rows (68 today) and expert v12 65 of 80 first
     held-out rows (56 today). With the approach left out for every car, no cooperative driver beats v05 at the
     ramps.
2. **At these ramps the missing thing is speed, not room.** Phase 0 found the room: 19 of 20 later ramp cars
   had a helper who could open a gap with gentle braking. The ramp car still enters at 7 to 10 m/s. The main
   session tested an acceleration lane in SUMO and stopped that track without a gain (its result, not this
   track's).
3. **At I-110 in mixed traffic the change has to be in how the merging car itself drives.** Those failures
   happen among human drivers.
4. **Use more traffic patterns, and confirm every lead on new seeds.** Ten seeds a road misled me once in each
   direction.
5. **Decide what the exam is for.** With v05 as the final driver, the 85% and 80% marks would probably be
   missed. The claim a paper can make rests on the other marks: no collisions, and better than v12 by traffic
   pattern (M7), which v05 has not yet shown at p under 0.05.

## What this analysis cannot tell you

- **How any of plan v02's drivers compare with expert v12.** v12 was not run on the development, fresh or new
  I-110 rows.
- **Whether a small effect exists where a test found none.** Two better and one worse in 20 patterns fits a
  small gain as well as none.
- **How v06 itself does on fresh rows.** Only `-first` and `-near` were run there.
- **What a different grading would change.** Item 1 above is arithmetic until the saved episodes are graded
  again.
- **Anything with physics.** It is all SUMO.

## Cost

| Part | Charged | Cap | What it bought |
|---|---|---|---|
| Phase 0 | 73.7 s | 400 s | The count of the room, on 30 saved rows run again with a log |
| Phase 1 | Not charged | 12 code checks or 600 s | 11 two-row code checks, 571.2 s of clock, while v06 was built |
| Phase 2 | 1,174.0 s | 1,300 s | Five steps, 720 episodes: v06 and its variants on development rows |
| Phase 3 | 523.5 s | 600 s | One step, 305 episodes: the fresh rows, once |
| The time limit by itself | 281.6 s | 250 s | One step, 125 episodes |
| The confirmation | 252.5 s | 300 s | One step, 82 episodes: the new I-110 rows, once |
| All charged | 2,305.3 s | | 1,264 episodes |

- **One step ran over its cap:** `tl-01`, by 31.6 s. The machine was in use and the workers ran slower than the
  estimate. A step's cap is checked before it starts. The next step was sized from measured task times and
  finished inside its cap.
- **Phase 4 was not run.** Its 1,100 s were never approved, and its row set is not built.
- Plan v16's own study time was not touched: 344.6 s is left there.

## Decisions for you

- **H-25, the next step** (answered on December 1: "Yes, size it"). Done; see
  [hivemind-gate-question-v01.md](hivemind-gate-question-v01.md), which leaves decision H-21 to you with numbers.
  The three ways were:
  - **Size the gate question offline** (recommended): grade the saved episodes again with the early merge's 8 s
    counted from the commit, and report what each driver would pass. No runs, and no change to the gate.
  - **Prepare the exam with v05 as the final driver:** build its rows and the two baselines, with no run until
    you approve its budget.
  - **Stop the track here,** with v05 as its result.
- **H-21, the gate's grading of an early merge.** The main session's gate, so a question for you and not
  something this track changes. Open since Phase 2.
- **E-1, the end goal's pass marks.** They stand as written. If v05 is the final driver, M4 and M5 would
  probably be reported as missed.
- **H-13, the branch.** Everything since `8065fc8` is local and not pushed: 37 commits before this document.
  Pushing or merging needs your word.
- **Still open:** H-17 and H-18 (moot unless the place planner is taken up again), E-2 to E-5, and plan v01's
  H-9 to H-12.

## Where the evidence is

- Each step's rows and report: `documentation/evidence/hivemind-benchmark/p0-01`, `d2-01` to `d2-05`, `d3-01`,
  `tl-01`, `tc-01`.
- The comparisons with v05: `documentation/evidence/hivemind-phase2/`, `hivemind-phase3/`,
  `hivemind-time-limit/` and `hivemind-confirm/`.
- Phase 0's count: `documentation/evidence/hivemind-room/`.
- The first held-out set: `documentation/evidence/hivemind-benchmark/p4-01/report.md` (plan v01).
- The numbers in "Against the end goal" for C1 to C4 are the saved comparisons' figures by share of our cars
  (`d2-02.json`, `d2-02+d2-04.json`, `d3-01.json` and `d3-01.phase3.json`).
