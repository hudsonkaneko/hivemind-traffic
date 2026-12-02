# Decision v17-8: the stronger car

**SUMO only:** traffic simulation, not physics. The stronger car exists only in this SUMO test. The physics car keeps
its 700 N·m per driven wheel.

- **Run by:** the main session on December 2, 2026, on branch `2026-11-17-policy-candidate`.
- **Authorized by:** decision v17-8, "Yes, quick test", with no raise.
  - Charged to ledger phase `v17-8`: 61.9 s of its 80 s cap, over 70 episodes.
  - Study time left: 19.0 s.
- **Not changed:**
  - no gate or recorded verdict (decision v16-16), and no held-out row was run;
  - the expert and the physics car are unchanged.
  - The stronger car is scored apart, and nothing from it is adopted.

**The question** (the user's, December 2, 2026): "are we able to just have it speed up faster? then calculate
projected merge paths and find one that is between the cars so that i tcan maintain speed while merging safely?"

The quick test: Phase B's search again on its 13 rows, with the failing car able to accelerate at up to 3 m/s²
(today's limit is 2.0). Plan v17's Decision v17-8 section says what the car is and how it was checked.

## Result

- **0 of the 13 rows were found.** No run passes, either with the stronger car or with today's car (0 of 68 each).
  No run changes verdict.
- **By the rule fixed before the run:** with fewer than 5 found, the stronger car doesn't clear plan v17's bar, and
  nothing is built.
- **The car did use the extra acceleration.** On 36 of the 68 runs it asked for and got more than 2.0 m/s², up to
  2.95, on 11 of the 13 rows. On rows 266 and 406 it never needed more than 2.0.

**What it changed:**
- **SUMO's emergency braking fell from 15 runs to 8.** On rows 276 and 304, the main-road car just behind the gap no
  longer brakes at 9 m/s² as our car crosses (7 runs).
  - Those are yield entries with 1 of 16 cars ours.
  - In Phase B those cars were `main_11` (row 276) and `main_10` (row 304). With the stronger car, SUMO logged no
    warning on these runs.
- **Those 7 runs now fail the speed check instead.** On row 304's "go now" drive:
  - **The crossing:** the stronger car crosses the line at 19.15 m/s at 3.1 s. Today's car crosses at 17.47 m/s at
    3.2 s.
  - **The band:** after the line, the graded band restarts at the crossing speed and climbs at 1.5 m/s². This is
    option 1's restart-at-the-line rule.
  - **What the drive follows:** the environment's merge-speed target. That target started from the car's speed at the
    branch time and climbs at 1.5 m/s² without restarting, so it was 16.3 m/s at the crossing.
  - **So the car falls under the band.** It slows to 18.1 m/s, then climbs at 1.5 m/s². It stays more than 2 m/s
    under the band for 5.1 s, for a speed match of 0.58.
  - **With today's car,** the same driving stays within 2 m/s of the band. But the main-road car emergency-brakes.
  - **Row 276 differs.** Both cars cross at about 18.9 m/s, far above the 11–13 m/s target. Both then brake after the
    line, mostly on the expert's IDM term, which reacts to the car ahead. The speed match is 0.37, against 0.35.
- **The speed match rose on 18 runs and fell on none,** where both runs have one. But no run moved from under 0.9
  to over it.
  - The largest rise is on row 112, from 0.41 to 0.66 for "go now". There the following bound, set by the car ahead,
    is the lowest limit at every decision.
- **5 runs fail more checks than with today's car.**
  - **Row 220, "go now":** the car reaches 17.3 m/s at the line, against 15.9 m/s, and closes on the car ahead in
    the junction. It brakes at −4.5 m/s², with a jerk of 51 m/s³ and a headway of 0.82 s. Row 220's runs 1, 3, 4
    and 5 all fail more checks.
  - **Row 266, run 3:** the car never went above 2.0 m/s². But its driver, with the raised caps, drove differently
    enough to fail the jerk checks (peak 5.5 m/s³). The nearby-braking failure was there before.

**What it didn't change:**
- **I-110:** on 5 of the 7 rows (70, 84, 294, 392, 406), some run fails only because a nearby SUMO car brakes below
  −3 m/s², as in Phase B.
  - On those runs every car braking that hard is a SUMO car, at −3.0 to −4.5 m/s².
  - Row 266 now also fails the jerk checks, and row 112 is the car-ahead row.
- **Rows 112 and 176:** the car ahead sets the speed.
  - Row 176 stays at a speed match of 0.87 to 0.88, too slow before the line.
- **Row 106** (8 of 16 cars ours):
  - SUMO's emergency braking happens on every run, as before.
  - Candidate 7 ("send a gap") still ends in a collision between two of our cars. The helper, `agent_6`, hits the
    subject in the junction at 9.4 s. In Phase B, `agent_1` hit the subject at 13.3 s.

**What it means for the idea:**
- **A stronger car alone fixes none of the 13 rows.** Where it changes anything, the limits are:
  - other cars: the car ahead, and nearby SUMO braking;
  - what the drive does after the line.
- **A planner that crosses faster would also need its own speed after the line.** Today's drives follow the
  environment's merge-speed target, and that target doesn't restart at the line the way the graded band does.
- **Fixing that alone wouldn't reach the bar.** Only rows 302 and 304 fail on nothing but the subject's speed after
  the line, with no car ahead limiting it. They share their traffic, and 2 rows is under the bar of 5.

## What ran

| Part | Runs | Episodes |
|---|---|---|
| The search | Phase B's 68 candidate drives on its 13 rows, with the subject as the stronger car from its branch time | 68 |
| Parity | expert v3 on development row 52, with no car made stronger | 1 |
| Canary | row 70, candidate 1, run again on another worker | 1 |
| **Total** | | **70, 61.9 s charged** |

- **Setup:** 16 workers at below-normal priority, on libsumo.
- **Grading:** every run is graded by option 1, as recorded runs are. The follow gate's rise rate still uses today's
  car, so the grading is unchanged.
- **The estimate before the run:** 61.4 s at b-search's pace, or 70.6 s with a 15% margin. It took 61.9 s.
- **The candidates are Phase B's:**
  1. go now;
  2. track the environment's merge speed;
  3. the gap plan's gap;
  4. the next gap;
  5. the gap before;
  7. send a gap (8-of-16 rows only).

## Checks

- **Code check, before the search:** `code-check.json` (uncharged, 6 episodes). All 8 checks hold.
- **Canary:** row 70's first run was run again on another worker, and it matched.
- **Parity:** expert v3's parity row matched its recorded trace and report.
- **Before the branch time, every run equals Phase B's run of the same candidate (68 of 68).**
  - 35 runs have trace lines and expert records to compare. These are the I-110 rows, branching at 8.5 to 14.1 s.
  - The other 33 branch at the car's first decision.
- **The stronger car is real in SUMO.** Every command above 2.0 m/s² was carried out exactly (worst tracking error
  0.0). The other cars of ours stayed at a ceiling of at most 2.0.
- **The numbers here match the report.** `collect.py` raises an error if any count quoted here differs. It also
  writes the motion quoted above (`motion.json`) from the runs' traces and the option-1 band.

## Files

- `report.json`: the search's report (from `outputs/highway-merge-v17/strong/s-search/`), with Phase B's run beside
  each one.
- `motion.json`: the counts quoted here, and the speed against the graded band, every 0.5 s, on rows 304, 220, 276
  and 112 ("go now"), for both cars.
- `collect.py`: writes `motion.json` and copies `report.json`.
- `code-check.json`: the code check before the search.
