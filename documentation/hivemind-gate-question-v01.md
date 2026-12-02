# What the merge gate's grading of the approach is worth (hive-mind plan v02, decision H-25)

Written by Claude (the "hivemind mappo solver" session) on December 1, 2026, on branch
`2026-11-29-hivemind-mappo`. It follows [analysis v02](hivemind-mappo-analysis-v02.md), which asked this as its
first open question.

**Asked:** "Yes, size it", in answer to "Size the gate question offline from saved runs (no new runs)?"

**What everything below is.** Saved episodes graded again. Nothing was simulated and no gate was changed. The gate
belongs to the main session, and whether to change it is your decision. Every count under an alternative grading
is a what-if on rows that have all been seen, so none of them is a result. SUMO only, no physics. "Today" is
option-1 grading, the grading the fresh rows are reported with.

## The short version

- **The question is worth a lot of rows, for every driver.** If a car's speed were not graded before it commits
  to its merge, v05 would pass 85 of the 100 fresh rows where it passes 68 today. `rule:hivemind-v06-first`
  would pass 91 (70 today) and `rule:hivemind-v06-near` 91 (76 today).
- **It is not a cooperation effect.** Expert v12 and v05 gain as much as the cooperative drivers. Most ramp
  failures of every driver are speed-match misses on the approach, before the car commits. In the rows I read,
  the car was waiting where the environment's planner said go.
- **With the approach left out for every car, no cooperative driver beats v05 at the ramps.** On the 80 fresh
  ramp rows it is 76 to 76 for `-first` and 75 to 76 for `-near`.
- **Only one alternative puts the cooperative drivers ahead,** and it does so by excusing their waits and not
  v05's: 73 to 62 for `-near` on those rows.
- **It does not change the answer on the goal.** Under the "from the commit" alternative the two main marks
  would be met on the fresh rows by `-first` and `-near` (91% of rows, 90% with all 16 cars ours). That is a
  grading nobody has adopted, applied after the fact to rows already seen.
- **A row that newly passes is not always a better merge.** For `-near`, the fresh rows that newly pass under
  "agreed request" cost 104 s more road time than v05 on the same rows.
- **I-110 is untouched.** None of the four alternatives changes any I-110 row.

## How the approach is graded today

- **The speed match.** A merging car's speed must be within 2 m/s of the span between a reference and the
  planner's road target in 90% of the samples from 8 s before its merge completes until its merge is judged
  stable.
- **The reference at a yield entry.** It starts at the car's speed, rises toward the road target at no more than
  1.5 m/s², and restarts from the car's speed at the stop line.
- **The road target.** It comes from the environment's own gap plan, which looks at the nearest car ahead and
  behind at their present speeds.

I read two development rows under `rule:hivemind-v06` decision by decision before fixing anything (rows 4 and
31). Both showed the mechanism from Phase 2's finding 4:

- **The reference climbs while the car is still waiting for its place.** When the car's own run-up starts it is
  far below it. In row 31 the car is 7 to 13 m/s under the reference for the 5 s before its stop line.
- **A timed run-up is slower than the reference.** In row 4 the car runs up to arrive behind the car ahead of
  its place, at well under the reference's 1.5 m/s².

## The four alternatives

Each is today's grading with one change, fixed in `experiments/hivemind_regrade.py` (commit `0a4dba2`) before any
was run over the rows. Each keeps every other check of the gate: stops, jerk, overrides, a neighbour's braking and
the approach stops. Each keeps the guard that at least half of a window's samples are counted.

| Name | The change | Reads |
|---|---|---|
| Restart at the commit | The reference also restarts from the car's speed at the car's final commit | The driver's own decision records |
| From the commit | That, and the samples at the yield entry before the final commit are not counted | The driver's own decision records |
| Agreed request | The samples at the yield entry while the car's own request for room stands agreed are not counted | The benchmark's record of the requests |
| From the stop line | No sample at a yield entry is counted, for any car | The environment's record only |

- **The first two read the driver's own state.** The main session's rule for the gate does not allow that
  ("never the driver's own state"). They are here because the first is the simplest form of the idea, and the
  second is the one I named to you.
- **The last is a bound.** It is the most that moving the window could give, and it would excuse a slow approach
  by a car that had agreed nothing.

**The check.** With no change, the regrade gave the saved verdict on all 1,440 rows.

## What each driver would pass

Rows passing, with the rows gained and lost against today in brackets where any are lost.

**Fresh rows (Phase 3), 100 rows**

| Driver | Today | Restart at the commit | From the commit | Agreed request | From the stop line |
|---|---|---|---|---|---|
| v05 | 68 | 76 | 85 | 71 | 86 |
| `-first` | 70 | 84 | 91 | 82 | 91 |
| `-near` | 76 | 84 | 91 | 89 | 93 |
| With all 16 cars ours, of 30: v05 | 15 | 16 | 22 | 15 | 23 |
| `-first` | 17 | 25 | 27 | 25 | 27 |
| `-near` | 20 | 22 | 27 | 28 | 29 |

**Development rows (Phase 2), 120 rows**

| Driver | Today | Restart at the commit | From the commit | Agreed request | From the stop line |
|---|---|---|---|---|---|
| v05 | 98 | 104 | 113 | 101 | 112 |
| v06 | 96 | 103 | 112 | 113 | 115 |
| `-near` | 106 | 107 | 116 | 115 | 116 |
| `-first`, on the 80 rows it ran | 69 | 73 | 77 | 73 | 76 |
| v05 with a 30 s limit | 99 | 105 | 114 | 102 | 113 |
| With all 16 cars ours, of 36: v05 | 29 | 30 | 34 | 29 | 33 |
| v06 | 23 | 27 | 31 | 34 | 34 |
| `-near` | 27 | 28 | 34 | 33 | 34 |

**First held-out set (plan v01), 80 fault-free rows**

| Driver | Today | Restart at the commit | From the commit | Agreed request | From the stop line |
|---|---|---|---|---|---|
| Expert v12 | 56 | 57 | 65 | 56 | 64 |
| v05 | 66 | 67 | 73 | 66 (1 gained, 1 lost) | 71 (7 gained, 2 lost) |
| With all 16 cars ours, of 24: expert v12 | 13 | 13 | 17 | 13 | 17 |
| v05 | 17 | 17 | 21 | 17 | 21 |

**New I-110 rows (the confirmation), 40 rows:** no change under any alternative. v05 29, v05 with a 30 s limit 30.

## At the two ramps, against v05 under the same grading

I added this cut after reading the tables above, so it was not fixed beforehand. It matters because no
alternative touches an I-110 row, and the fresh I-110 rows are where `-first` and `-near` led v05 before.

| | Today | Restart at the commit | From the commit | Agreed request | From the stop line |
|---|---|---|---|---|---|
| **Fresh rows, 80 ramp rows:** v05 | 59 | 67 | 76 | 62 | 77 |
| `-first` | 55 | 69 | 76 | 67 | 76 |
| `-near` | 60 | 68 | 75 | 73 | 77 |
| `-near`: patterns better and worse than v05 | 7 and 6 | 6 and 4 | 2 and 3 | 9 and 1 (p = 0.02) | 1 and 1 |
| **Development rows, 96 ramp rows:** v05 | 80 | 86 | 95 | 83 | 94 |
| v06 | 76 | 83 | 92 | 93 | 95 |
| `-near` | 86 | 87 | 96 | 95 | 96 |
| v06: patterns better and worse than v05 | 4 and 7 | 2 and 6 | 1 and 4 | 6 and 0 (p = 0.03) | 2 and 1 |

## What it shows

1. **The approach decides more rows than any driver change in plan v02.** Under "from the commit" every driver
   gains 15 to 21 rows in 100 on the fresh rows. The largest gain any v06 driver made over v05 under today's
   grading was 8.
2. **Every driver is hit, expert v12 included.** On this track's first held-out rows v12 would pass 65 of 80 where
   it passes 56, and v05 73 where it passes 66. The gap between them stays about the same.
3. **For the cars whose verdict changes, the approach was their only miss.** Their speed match is about 0.8 today
   (the middle value) and 1.0 under each alternative, with 58% to 100% of the window still counted.
4. **With the approach left out for everyone, the gate no longer separates the drivers at the ramps.** All of
   them pass 94% to 96% of the fresh ramp rows. The cooperative drivers then differ from v05 only in how the cars
   move.
5. **"Agreed request" favours the cooperative drivers by construction.** It leaves out a wait that a helper has
   agreed to, and still grades the same wait by a v05 car that has asked nobody. That is why it shows `-near`
   ahead by 11 fresh ramp rows where the even-handed alternatives show none.
6. **Plan v02's 11 lost rows are this.** Ten of the 11 development rows that v06 loses to v05 pass under "agreed
   request" and "from the stop line", eight under "from the commit" and three under the restart alone. The
   eleventh is an I-110 row.
7. **Newly passing does not mean better for traffic.**
   - v06 on development rows: the 17 rows that newly pass under "agreed request" take 124 s less road time than
     v05 in all, and their merging cars finish 6.4 s sooner each.
   - `-first` on fresh rows: 12 rows, 19 s less.
   - `-near` on fresh rows: 13 rows, 104 s more. Eight of the 13 take longer for all 16 vehicles.

## The end goal's two main marks under each grading

On the fresh rows. Only the first column is a grading anyone has adopted.

| | Pass mark | Today | Restart at the commit | From the commit | Agreed request | From the stop line |
|---|---|---|---|---|---|---|
| v05: rows passing | 85% | 68% | 76% | 85% | 71% | 86% |
| v05: with all 16 cars ours | 80% | 50% | 53% | 73% | 50% | 77% |
| `-first`: rows passing | 85% | 70% | 84% | 91% | 82% | 91% |
| `-first`: with all 16 cars ours | 80% | 57% | 83% | 90% | 83% | 90% |
| `-near`: rows passing | 85% | 76% | 84% | 91% | 89% | 93% |
| `-near`: with all 16 cars ours | 80% | 67% | 73% | 90% | 93% | 97% |

- **The goal performance has still not been reached.** The end goal fixes the grading (option 1), and under it no
  driver meets either mark.
- **What the table does say** is that the distance to the marks is mostly this one check, and not the cars'
  safety or their merges past the line.

## What it does not show

- **That any alternative is right.** A gate that stops grading the approach also stops catching a car that
  crawls up to its line. `-near` does that, and its newly passing rows cost road time.
- **How any driver would do on new rows under a new gate.** These rows have been looked at closely, and the
  alternatives were written after reading two of them.
- **Anything about I-110,** where v05 fails about 4 rows in 10 with half the cars ours.
- **How plan v16's own benchmark would move.** Expert v12's 189 of 210 was not regraded here; those are the main
  session's rows.

## What I recommend

- **Do not regrade the goal.** Changing the yardstick after missing the mark needs a reason that stands apart
  from the mark, and the decision is not this track's.
- **Put the finding to the main session.** The gate is theirs and their own experts are hit the same way (v12:
  56 to 65 of 80 here). The finding is narrow: at a yield entry the speed match is lost on the approach, before
  the car commits. In the rows I read, the planner said go from the nearest car ahead and behind at their present
  speeds while the car's own gap test said wait.
- **If the gate is ever changed, ask for a check on what the cars behind lose.** Without one, the driver that
  gains most is the one that slows traffic most.
- **Any claim after a change needs new rows,** with the gate fixed first.

## The main session's review (December 1)

It came back the same day, in a message to this session, and went to you directly. The numbers in it are the
main session's, from its own saved episodes. I have not checked them.

- **Its view: keep grading the approach, and regrade nothing claimed so far.**
  - Not "from the commit": it reads the driver's own commit, so a driver could commit late to avoid the grading.
  - Not "from the stop line": it cannot see a car crawling up to its line.
  - If the gate changes, it should be a measure of what the approach costs, read from the environment only. Its
    examples are the delay at the line beyond the plan's crossing time, the entry speed, and what the cars behind
    lose. It would be designed on its own merits, fixed before any run, and measured on fresh rows for both
    tracks. It has put that to you as your decision.
- **The finding holds on its own benchmark.** Expert v12 on its held-out-7 set fails 9 LA rows on the speed match,
  with 10 failing cars. All 10 miss before the stop line, always too slow, and after it 9 of the 10 match on
  every sample. Graded from the stop line, v12 would pass 196 of 210 where it passes 189. It reports that as a
  regrade of rows already seen, not a result.
- **For v12 the cause is mostly a slow approach, not a wait where the planner says go.**
  - Of v12's 310 missed samples before the line, in 249 the car was heading for the same gap as the plan, only
    slower. In the other 61 it waited for a car the plan does not name. In none did it yield to the car the plan
    would put behind it.
  - 195 of the 310 come after v12 has committed to its gap and is still running up well below the plan's target:
    the cars' middle speeds are 3.1 to 8.3 m/s against targets of 8.8 to 20.1 m/s. 69 come while it holds and 46
    while it runs up.
  - So for v12 the check mostly catches a real fault, with a crude yardstick.
- **The main session corrected its numbers later that day,** in the coordination file and in a second message,
  and the lines above carry the corrections:
  - the 9 rows hold 10 failing cars, not 9, and one of the 10 also misses after the line;
  - its first description of v12 (holding about 3 m/s near the line and crossing at 4 to 8 m/s) came from one
    row and should not have been given as general. I had repeated it here and have taken it out.
- **What this changes here.** No count above changes. It does correct how I described the cause: the wait I saw
  in two rows of v06 is one cause, and for v12 a different one is the main one.

## Decisions for you

- **Decided on December 1, in the main session: "Keep it as is"** (its decision v16-16, your answer to "Keep the
  gate's approach grading as it is?"). The approach stays graded, every recorded verdict and claim stands, and no
  new measure is being built. This closes H-21. The what-if counts in this document stay what-ifs.
- **H-21, the gate's grading of the approach** (answered on December 1: "Yes, ask it", to "Ask the main session
  to review how the gate grades the approach?"). I sent the main session one message that day with the request,
  the numbers and where this document is. Its review is above; the decision it left was yours, and you gave it in
  that session (the line above). The two ways were:
  - **Ask the main session to review it** (recommended), with this document. Nothing changes unless you and
    that session decide it should.
  - **Leave the gate as it is.** v05 stays the track's result under today's grading, and the end goal's marks
    stay missed.
- **H-25, the next step** (answered: "Yes, size it"). Done. The two other ways were to prepare the exam with v05
  as the final driver, or to stop the track.

## Where the evidence is

- The regrade and its tables: `documentation/evidence/hivemind-regrade/regrade.md` and `regrade.json`; every
  row's verdict under each grading in `regrade.rows.json.gz`.
- The two cuts added afterwards (by road, and road time): `regrade.extras.md` and `regrade.extras.json`.
- The code: `experiments/hivemind_regrade.py`, with `tests/test_hivemind_regrade.py`. It reads
  `experiments/v15_regrade.py` and `experiments/v16_regrade.py` and edits neither.
