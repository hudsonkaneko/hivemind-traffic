# Hive-mind end goal v01: what "done" means for the cooperative-driving experiment

Written by Claude (the "hivemind mappo solver" session) on November 30, 2026, on branch
`2026-11-29-hivemind-mappo`. It sits beside [plan v01](hivemind-mappo-plan-v01.md) (done) and
[plan v02](hivemind-mappo-plan-v02.md) (Phase 0 done, driver v06 not built).

**Status: adopted as the working end goal on November 30, 2026. Nothing in it has been run.** The pass marks are
my proposals, set against numbers already measured. You can change any of them until the exam's rows are built.
After that they are fixed.

**Added on December 1, 2026:** plan v02 is closed. Driver v06 did not hold up, so `rule:hivemind-v05` is the
final driver as things stand. [Analysis v02](hivemind-mappo-analysis-v02.md) sets the work against the marks
below: the goal performance has not been reached, and the exam has still not been run.

**User requests (November 30, 2026):**

> what would be a good end goal for this whole experiment. include things like final metrics and test caases with
> passing numbers etc.

and "Yes, write it", in answer to "Should I write this end goal into the repo so later work is judged against
it?"

In this document, "our cars" are the cars the driver controls and "human drivers" are SUMO's own background cars.
"The final driver" is whichever cooperative driver is entered in the exam: `rule:hivemind-v06` if it is built and
holds up, otherwise `rule:hivemind-v05`. "Expert v12" is the project's best driver that uses no messages.

## The goal in one paragraph

Show, on rows nobody has tuned on, that cars which tell each other their plans merge more safely and faster than
the same cars driving alone. Show that the gain grows with the share of cars that are ours, and that it survives
lost and late messages. Then show one cooperative merge driven with physics. The first two are the claim a paper
can make. The third is what a presentation needs.

## The rules of the exam

- **It runs once.** No exam row is run twice, for any reason.
- **The pass marks are fixed before it runs.** They are the ones below unless you change them first.
- **The rows are fresh.** New seeds that no driver has been shaped or checked on, and whose records nobody has
  read.
- **Every driver gets the same rows and seeds.**
- **Gates are graded as the fresh rows have been reported so far** (decision v16-7, option 1).
- **Traffic patterns are counted, not rows.** A row set replays the same traffic at several shares of our cars,
  so a pattern is one road at one seed.
- **A missed mark is the result.** It is reported as it is. A later driver needs a new exam set.
- **SUMO only, except the physics item.** Every number below is from SUMO, with no physics.

## The final exam

| Test set | What it holds | Size | Does it exist? |
|---|---|---|---|
| Merge rows | The 3 merge roads at 20 new seeds, with 4, 8, 12 and 16 of 16 cars ours on the two yield ramps and 8 and 16 on I-110. Row set `hivemind-held-out2`, seeds 7,404,001 to 7,404,020 | 200 rows, 60 traffic patterns | Named in plan v02; not built |
| Radio faults | The four message-fault scenarios (10% of messages lost; 30% lost and 0.3 s late) at the first 10 of those seeds | 40 rows | Named in plan v02; not built |
| Close following | A line of our cars at 0.6 s; the lead car of ours brakes as hard as it can, with and without 30% of status messages lost; a human driver brakes hard ahead of the line; a human driver cuts in | 30 rows | The first two ran in plan v01's Phase 2. The two human-driver tests are not built |
| Project benchmark | The project's 14 original cases on new seeds, built as plan v16's held-out sets were | 210 rows | Not built; it is the main session's row family |
| Physics | One yield ramp and the I-110 lane end, 3 seeds each | 6 runs | Nothing exists |

**Drivers on the merge rows:** the final driver, `rule:hivemind-v05`, expert v12, SUMO's own drivers, and a
published first-come-first-served baseline (`rule:hivemind-v06-order` in plan v02 is close to one). The last two
are for the paper and have no pass mark.

## Must pass

"Today" is `rule:hivemind-v05` on this track's first held-out set, run once in step `p4-01` (80 fault-free rows
and 20 fault rows), unless a line says otherwise.

| Mark | What | How it is measured | Today | Pass mark |
|---|---|---|---|---|
| M1 | Collisions | The final driver's rows in every exam set | 0 in 100 rows (v12: 4 in 80) | 0 |
| M2 | Emergency braking | SUMO's emergency-braking events on the merge rows, against v12 on the same rows | 0 against 5 | No more than v12 |
| M3 | Cut-ins | The report's cut-ins on the merge rows, against v12 on the same rows | 4 against 3 | No more than v12 |
| M4 | Merge gate, all merge rows | Rows that pass every gate | 66 of 80 (82.5%); v12 56 (70%) | 170 of 200 (85%) |
| M5 | Merge gate with all 16 cars ours | The same, on the 16-of-16 rows | 17 of 24 (71%); v12 13 | 48 of 60 (80%) |
| M6 | No harm with 4 of 16 ours | The same, on the 4-of-16 rows, against v12 | 15 of 16; v12 14 | At least v12's count |
| M7 | Better than v12 by traffic pattern | A pattern's score is its rows passed over its shares. Exact two-sided sign test over the patterns where the two drivers differ | Better on 7, worse on 2, level on 15 (p = 0.18) | p under 0.05 over the 60 patterns |
| M8 | Radio faults | Rows passed, against v12 on the same road, share and seed without the fault | 14 of 20; v12 14 | No collision, and at least v12's count |
| M9 | Project benchmark | Rows passed on the 14 cases | v12: 189 of 210 on held-out-7. v05 has not run on a fresh set of these cases | 189 of 210 (90%) |

## The cooperation itself

These say whether the cars are really helping each other, which the gates alone can't show.

| Mark | What | How it is measured | Today | Pass mark |
|---|---|---|---|---|
| C1 | Later ramp cars get a gap | At 16 of 16 on the yield ramps: of the ramp cars that are second or later in their line, the share that merge through a gap a helper opened for them (a request that ended "done") | None: 0 of 49 requests completed. Phase 0 found room for 19 of 20 such cars | At least half |
| C2 | Time to merge | At 16 of 16 on the yield ramps: how much sooner a merging car finishes its merge than under v12, per car | 0.6 s (24.4 s over 40 cars) | 2.0 s |
| C3 | Slow entries | At the yield ramps, all shares: ramp cars that cross their stop line under 10 m/s | 155 of 207 on the 140 older fresh rows | A third fewer than v05 on the exam's rows |
| C4 | Helping pays | Seconds gained by merging cars against v12, over seconds lost by helpers and the cars behind them | 403 s over 67 s (6 times) | At least 3 times |
| C5 | The gain grows with the share | Rows gained over v12 at each share of our cars | +1 of 16, +2 of 24, +3 of 16, +4 of 24 at 4, 8, 12 and 16 of 16 | Not negative at any share, and largest at 12 or 16 |

## Stretch goals

They make the result stronger. The experiment is still done without them, and the paper says which were reached.

- **S1, close following at 0.6 s.**
  - No contact in any hard-braking test, with and without 30% of status messages lost. Today: 28 of 28, smallest
    gap 12.6 m.
  - No contact when a human driver brakes hard ahead of the line, or cuts into it. Today: not built.
  - Our talking cars hold a mean headway of 0.8 s or less. Today: 0.75 s.
  - 27 of 30 rows pass with decision H-3's following gate. Today: 21, where v12 passes 27.
- **S2, learning.** One learned choice (the merge order, or when to ask) beats the rule driver by 3 rows in 100
  fresh validation rows at each of 3 training seeds, with no safety count worse. Today: MAPPO on ask and offer
  changed nothing. If this is missed, the rule driver is the result and the paper says so.
- **S3, physics.** 5 of 6 runs complete the merge with no contact while a helper opens the gap, with a video
  labelled physics. Today: nothing has run, and plan v15's physics runs passed no row. It is the riskiest item,
  and it needs its own plan and your go-ahead before any Isaac run.

## Where v05 stands against these marks

On the older held-out set, which is not the exam.

| Mark | v05 today | |
|---|---|---|
| M1 collisions | 0 | Met |
| M2 emergency braking | 0 against 5 | Met |
| M3 cut-ins | 4 against 3 | Missed by one |
| M4 merge gate, all rows | 82.5% against 85% | Missed |
| M5 merge gate at 16 of 16 | 71% against 80% | Missed |
| M6 no harm at 4 of 16 | 15 against 14 | Met |
| M7 better by pattern | p = 0.18 on 24 patterns | Not shown yet |
| M8 radio faults | 14 against 14 | Met |
| M9 project benchmark | Not run | Unknown |
| C1 later ramp cars get a gap | None | Missed |
| C2 time to merge | 0.6 s against 2.0 s | Missed |
| C3 slow entries | It is the reference | |
| C4 helping pays | 6 times | Met |
| C5 gain grows with share | Yes | Met |

- **The misses are at 16 of 16 on the yield ramps** (M5, C1, C2). That is what driver v06 aims at, and Phase 0
  found the room there.
- **M7 may be within reach of v05 as it is.** At the same rate over 60 patterns it would be better on about 17
  and worse on about 5. That is arithmetic, not a result.
- **M3 is a real weakness.** v05's four cut-ins are all on the Adams ramp.

## What has to exist before the exam can run

- **The final driver.** Driver v06 is decision H-15 in plan v02.
- **The exam's rows.** `hivemind-held-out2` and its fault rows are named and not built. The project benchmark's
  fresh set is the main session's to build.
- **Two baselines.** SUMO's own drivers on the same rows need a driver id that hands the car back to SUMO. That
  doesn't exist. The first-come-first-served baseline comes with driver v06.
- **Committed measures.** C1 needs each ramp car's place in its line (`experiments/hivemind_room.py` has it). C3's
  figure came from a scratch script and has to be in a committed one.
- **Two close-following tests.** A human driver braking hard ahead of a line, and a human driver cutting in.
- **A physics plan,** if S3 is in scope.
- **SUMO time: about 2,200 s** (my estimate, at step `p4-01`'s 1.39 s an episode).
  - Merge rows, five drivers: about 1,390 s.
  - Radio faults, the final driver: about 60 s.
  - Close following, four drivers: about 200 s.
  - Project benchmark, two drivers: about 370 s.
  - Plan v02's Phase 4 (decision H-16, 1,100 s) covers three of the five drivers on the merge rows and the fault
    rows. The rest is new.

## How this fits the plans

- **Plan v02's Phase 4 is the middle of this exam:** the same merge rows and fault rows, for the final driver,
  v05 and v12. Its main comparison (the final driver against v05 by pattern) stays. Mark M7 adds the comparison
  with v12.
- **This document adds** the two baselines, the close-following set, the project benchmark and the physics item.
- **Plan v02's Phases 1 to 3 are how the final driver gets ready.** Nothing here changes them.

## Left out

- **Throughput and road capacity.** These rows hold 16 cars for about 40 s, which is too little traffic to
  measure either.
- **Slower, less exact human drivers** (plan v01's decision H-5). SUMO's drivers react in 0.1 s and never err, so
  results near them look better than they would on a road. It stays a stated limit unless you add it.
- **Shares below 4 of 16.** One car of ours has nobody to talk to.
- **A real radio.** Messages are modelled with reach, delay and loss, not sent.

## Decisions for you

- **E-1, the pass marks.** 85% overall, 80% at 16 of 16, half of the later ramp cars, 2 s, a third, 3 times.
  They stand as written unless you change them before the exam's rows are built.
- **E-2, which stretch goals are in scope.** Recommended: S1 yes, since most of it is built. S2 only if driver
  v06 leaves a choice worth learning. S3 one attempt, after everything else.
- **E-3, the two baselines.** Recommended: build both. A paper needs them, and the first-come-first-served one
  is nearly free.
- **E-4, the project benchmark (M9).** It needs a fresh set from the main session's row family. Recommended: ask
  for it once the final driver exists.
- **E-5, the budget.** About 2,200 s for the whole exam, against the 1,100 s in plan v02's H-16. It can wait
  until the final driver exists.

## Where the numbers come from

- **Held-out rows, v05 and v12:** `documentation/evidence/hivemind-benchmark/p4-01/report.md` (step `p4-01`,
  361.8 s, run once).
- **Traffic patterns (7, 2, 15), slow entries (155 of 207):** the decision-gap analysis of November 30, from
  saved records with scratch scripts. They are not in a committed script yet.
- **Phase 0 (19 of 20 with room):** `documentation/evidence/hivemind-room/room.json`.
- **Close following (0.75 s, 28 tests, 21 of 30):** "Phase 2 results" in plan v01.
- **Project benchmark (189 of 210):** plan v16's held-out-7, the main session's result.
