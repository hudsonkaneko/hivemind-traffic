# Highway merge plan v17: merges only

Written by the main session on December 2, 2026, on branch `2026-11-17-policy-candidate` after commit `33b67a9`.

**Status (December 2, 2026): Phases A and B done; Phase C not built; the traffic variant (v17-3) tested and all
merges scored under it (v17-7); the stronger car (v17-8) tested and found no row; the I-110 braking explained
offline (v17-9); passing on the right run on the I-110 rows (v17-11: 26 of 30 against 23) and on all 240 merge rows (v17-12: 235 of
240 against 225), adopted as this track's background for later merge runs.**
- Decision v17-1 ("Yes, start A–C") started Phases A to C.
- Phase B found no passing drive on any of its 13 rows. Under the rule fixed below, Phase C isn't built.
- Decision v17-3 was answered "Test traffic variant".
  - Under its rule, fixed before the run, 7 of the 9 rows of causes 1 and 2 pass with the variant.
  - On 4 of them, the merge happens at the same moment as under IDM.
  - See [Decision v17-3](#decision-v17-3-the-traffic-variant-december-2-2026).
- Decision v17-7 was answered "Score all merges": expert v11 on all 240 study merge rows under the variant.
  - It passes 219 of them, against 225 under IDM, but 24 rows change verdict.
  - Under the rule fixed before the run: "the total holds, the rows don't".
  - See [Decision v17-7](#decision-v17-7-all-merges-under-the-variant-december-2-2026).
- Decision v17-8 was answered "Yes, quick test": Phase B's search again with a car that can accelerate at up to
  3 m/s², scored separately.
  - It found 0 of the 13 rows, so under its rule nothing is built.
  - Study time left: 19.0 s.
  - See [Decision v17-8](#decision-v17-8-the-stronger-car-december-2-2026).
- Decision v17-9 was answered "Yes, analyze": why the nearby cars brake at I-110, offline and uncharged.
  - On 5 of the 6 rows, it's SUMO cars reacting to SUMO cars: on 4, SUMO's rule against overtaking on the right
    above 60 km/h; on 1, most likely SUMO's merge cooperation with its own ramp car.
  - On row 266, a SUMO ramp car slows to merge behind one of our other cars.
  - See [Decision v17-9](#decision-v17-9-why-the-i-110-cars-brake-december-2-2026).
- Decision v17-10 was answered "allow passing on the right".
  - Built: a variant that starts SUMO with passing on the right allowed. Its second code check passed (uncharged).
  - My earlier cost of about 7 s was wrong. Decision v17-11 was answered "ok run the 110 test", and the I-110 rows
    were run once with no raise (the physics plan's unused time covered it): 26 of 30 pass against 23.
  - Four of the five named rows pass, one row (14) breaks, and there was no collision or SUMO emergency braking.
  - See [The run](#the-run-step-i110-decision-v17-11-december-2-2026).
- Decision v17-12 was answered "Yes, run all 240": all 240 study merge rows under passing on the right.
  - 235 of 240 pass against 225 under SUMO's default; 11 rows gain and 1 loses (exactly the 12 changes the reading
    allows). No collision or SUMO emergency braking, so it's adopted as the background for later merge runs.
  - See [The run: all-merges](#the-run-step-all-merges-decision-v17-12-december-2-2026).
- Decision v17-13 was answered "Yes, raise 15 s": the 6 other study rows that fail under option 1, with passing on the
  right allowed. None passes, and there was no collision or emergency braking. Study time left: 28.3 s.
  - See [The other failing rows](#the-run-the-other-failing-study-rows-decision-v17-13-december-2-2026).
  - See [Decision v17-10](#decision-v17-10-passing-on-the-right-december-2-2026).

**User request (December 2, 2026):** "using both viewpoints, find compromise and compaare what the best way could
be. then write a plan that includes implementation and verification methods." The two viewpoints are those of the
merge analysis given in chat the same day:
- someone with deep knowledge of machine learning and self-driving cars;
- an outsider with ideas for workarounds.

Every number here is SUMO, from saved runs, unless it says physics. The grading stays as it is (decision v16-16,
"Keep it as is"): no gate, verdict or recorded result changes.

## Results (December 2, 2026)

All SUMO.
- **Charged:** ledger phase `v17-1`, 119.4 of its 235 s cap, over 119 episodes.
- **Study time left:** 225.2 s.
- **Not done:** no gate or verdict changed, and no held-out row was run.

**Phase A:**
- **A1, the braking log:** in `traffic/v17_braking_log.py`, called from `environments/highway_flow_rl_v04_env.py`.
  - With it running, expert v11 reproduces study-01 on all 6 rows.
  - It names the braking car on rows 70 and 84.
  - It first went into a file the pool doesn't build. The evidence's "Corrections" has the details.
- **A2, the baseline (offline):**
  - It reproduced study-01's recorded 385 of 420 first.
  - Under option 1, expert v11 passes 225 of the 240 study merge rows: LA 137 of 150, test-road ramps 88 of 90.
  - 13 LA merge rows still fail; these are Phase B's rows.
  - Evidence: `documentation/evidence/v17-merge/baseline/`.

**Phase B: 0 of 13 rows found.**
- **I-110, 6 of its 7 rows:** fail only the nearby-braking check. The braking cars are SUMO cars 20 to 119 m from
  ours, or alongside on one row.
  - Why those cars brake was found later, offline: see
    [Decision v17-9](#decision-v17-9-why-the-i-110-cars-brake-december-2-2026). On expert v11's own study runs, row
    266's car also fails checks of its own.
- **3 yield rows:** going early makes a SUMO main-road car brake at emergency level.
- **2 rows:** the car ahead sets the speed.
- **2 rows:** headway after the merge is under 1.5 s.
- **1 row:** fixing the subject makes our next car on the ramp fail.
- **Coverage:** the search tried fewer distinct drives than listed.
  - On most I-110 rows there was no 2nd or 3rd gap to aim for.
  - Candidate 7's helper never needed to ease.
  - Candidate 6 wasn't built.
- **Evidence:** `documentation/evidence/v17-merge/ceiling/README.md`.

**Phase C:** not built. Under the rule fixed in Phase B, fewer than 5 rows were found. Phases D and E (decision
v17-2) don't apply.

**Decision v17-3:** answered "Test traffic variant" and run; the result is in the next section. It charged 72.3 s
to ledger phase v17-3, so 152.9 s of study time are left.

## Decision v17-3: the traffic variant (December 2, 2026)

**Your answer:** "Test traffic variant". The option was a SUMO background driver that doesn't brake hard when a car
cuts in, scored separately so it never mixes with today's numbers. This plan named it as Treiber and Kesting's ACC
model.

**The variant, `eidm-cah`** (`EIDM_CAH` in `experiments/v15_pool.py`):
- **What it is:** SUMO's EIDM, with each background driver type keeping its own settings.
  - What's left is Treiber and Kesting's ACC model: the Improved IDM plus the constant-acceleration heuristic, with
    coolness 0.99.
  - Our own cars are unchanged.
- **Switched off:** driver errors, reaction time, the jerk limit and drive-off shaping.
- **Can't be switched off:** the preview time.
  - It ramps the desired speed over 4 s where the speed limit changes, as from a ramp to the main road.
  - Its speed caps for turns don't apply here: every link on the study routes is straight.
- **Sources read:** SUMO 1.27.1's EIDM source and schema. The coolness attribute is `ccoolness`.

**Checked first on a straight test road.** Uncharged, with no study row; done in `experiments/v17_cut_in_check.py`,
evidence in `documentation/evidence/v17-merge/variant/cut-in-check.json`. In each case a background car at 25 m/s
meets one of our cars, all in SUMO.
- **A car cutting in at the same speed:**

  | Gap ahead | IDM (today) | Variant |
  |---|---|---|
  | 5–20 m | −9 m/s², SUMO emergency braking | −6.4 to −4.5 m/s², no emergency braking |
  | 30 m | −4.5 m/s² | −2.6 m/s² |
  | 40 m | −2.4 m/s² | −0.7 m/s² |

  - With coolness 0 the same model brakes at the emergency level up to 20 m, like IDM. So the coolness is what makes
    the difference.
- **A car cutting in more slowly:** the variant still brakes at the emergency level where the cut-in needs it.
  - That's at 5 m with the car 5 m/s slower, and at 5–10 m with it 10 m/s slower.
  - Both models collide at 5 m with the car 10 m/s slower.
- **A car ahead that really brakes,** at 3 or 7 m/s²: the variant brakes in time, with no collision and no emergency
  braking.
- **What else changes:**
  - It follows closer: 29.1 m against 30.5 m at 15 m/s, and 37.8 m against 46.5 m at 20 m/s.
  - Leaving the 13.41 m/s ramp, it is up to 1.9 m/s slower for the first 4 s.
- **The settings take effect:** each part switched off changes the trace when it's switched back on. So SUMO reads
  every setting. The variant gives the same trace under two SUMO seeds.
- **So the gate's checks can still fail:** for a cut-in within 20 m at the same speed, the variant still brakes
  harder than the nearby-braking line of −3 m/s².

**The run.** One step, `experiments/v17_variant.py`, with 86 episodes including the canary:
- expert v12 on the 13 Phase B rows;
- Phase B's candidates 1–5 on the 9 rows of causes 1 and 2, and candidate 7 on row 106;
- expert v11 on 25 LA merge rows that pass today, 5 per case, drawn with seed 20261202;
- expert v3's parity row, on the recorded background.

Every run is graded by option 1, as recorded runs are. All of it is SUMO.

**Rule, fixed now.** It counts the 9 rows of causes 1 and 2: 70, 84, 266, 294, 392, 406, 106, 276 and 304. A row is
found when v12 or one of its candidates passes under the variant.
- **At least 5 of the 9 found:** the IDM background's over-braking on cut-ins explains most of causes 1 and 2.
- **1 to 4 found:** it explains some of them. The other rows' causes are written up.
- **None found:** it explains none of them.
- **The 25 sampled rows:** every one that fails under the variant is reported with the checks it fails. A variant that
  breaks rows is different traffic, not a fix.
- **Nothing is adopted either way.** Recorded results, the gate and the expert stay as they are. Any next step is
  your decision (v17-7).

**What to keep in mind:**
- The variant changes more than cut-ins: it follows closer and leaves ramps more slowly. A row can pass or fail for
  those reasons, so the report shows which checks moved.
- The expert still predicts the background cars with IDM's formula. Under the variant it over-predicts their
  braking.

**Cost:**
- Charged to a new ledger phase, v17-3, capped at 120 s of the 225.2 s of study time left. That's my choice under
  your "just do what you think"; no raise.
- The estimate is 110 s at Phase B's slowest rate, or about 75 s at the rate of its most similar run.

**Result (December 2, 2026).** All SUMO. Evidence in `documentation/evidence/v17-merge/variant/`.
- **Charged:** 72.3 s of the 120 s cap, over 86 episodes. Study time left: 152.9 s.
  - The canary and the parity row matched.
  - Every variant run carried the variant's settings in all three background profiles.
- **By the rule: 7 of the 9 rows found** (70, 84, 106, 294, 304, 392, 406). The rule reads that as "explains most of
  causes 1 and 2". Rows 266 and 276 still fail.
- **Like for like: 4 of the 9.**
  - On rows 70, 84, 106 and 304, a passing run merges 0.0 to 2.0 s from the same driver's IDM run.
  - The only check that changed is the one that failed: the nearby car's braking (70, 84), or SUMO's emergency
    braking at the yield entry (106, 304).
  - On rows 294, 392 and 406, the merge moves 3.4 to 21.6 s, so the traffic itself differs.
- **Side effects:**
  - Rows 176 and 302, which fail for other reasons, pass too; their merges move 8.6 and 10.6 s.
  - 1 of the 25 sampled rows fails (347: too slow before the line, 0.838).
- **The yield passes are marginal:** −2.92 and −2.94 m/s², against the −3 m/s² line.
- **Nothing adopted.** What follows is decision v17-7.

## Decision v17-7: all merges under the variant (December 2, 2026)

**Your answer:** "Score all merges". The option was expert v11 on all 240 study merge rows under the variant, scored
apart as a second background, with a raise of at least about 50 s.

**The cost, corrected:**
- **My 204 s quote was wrong.** It counted episodes at the variant step's cost per episode, but these rows average
  fewer decisions (1,341 against 2,084).
- **From study-01's worker time for the same rows:**
  - 156.6 s at study-01's pace;
  - about 121 s at the variant step's pace, measured today on the 25 rows both runs share.
- **The 50 s raise is taken,** since 156.6 s doesn't fit in the 152.9 s left.
  - The study's raise (`STUDY_RAISE_S`) goes from 1,100 s to 1,150 s, so 202.9 s are left.
  - The new ledger phase, v17-7, is capped at 200 s, under the 204 s quoted. Whatever isn't used stays in the study.

**The run.** One step, `experiments/v17_variant_all.py`, with 242 episodes including the canary:
- expert v11 on the 240 study merge rows, 8 cases of 30;
- expert v3's parity row, on the recorded background.

The 25 rows the variant step already ran with v11 run again, as a repeat check. Every run is graded by option 1, as
recorded runs are. All of it is SUMO.

**Rule, fixed now.** It compares v11's verdict on each row under the variant with its recorded IDM verdict: 225 of 240
pass (`documentation/evidence/v17-merge/baseline/baseline.json`).
- **Holds:** at most 12 rows (5%) change verdict. The IDM score stands, with the variant's beside it as a robustness
  check.
- **The total holds, the rows don't:** more than 12 rows change, but the totals differ by at most 12. Both totals
  are quoted, and which rows fail depends on the background.
- **Depends on the background:** the totals differ by more than 12 rows. Both scores are quoted as equals, never one
  alone.
- **Each row that changes** is reported with the checks that changed. Offline, it is classed by whether its cars
  merge within 2 s of their IDM time:
  - at the same moment, a row that passes only under the variant failed on IDM's braking;
  - at the same moment, a row that fails only under the variant fails on the variant's own driving;
  - otherwise the traffic itself differs, and the row isn't credited to either.
- **Repeat check:** the 25 repeated rows must give the same traces as the variant step. If any differs, nothing is
  read until the cause is found.
- **Safety:** every collision and SUMO emergency braking under the variant is listed by row.
- **Nothing is adopted either way.** Recorded results, the gate, the expert and the recorded background stay as they
  are. The 5% line is my choice, under your "just do what you think".

**Result (December 2, 2026).** All SUMO. Evidence in `documentation/evidence/v17-merge/variant-all/`.
- **Charged:** 122.0 s of the 200 s cap, over 242 episodes. Study time left: 80.9 s.
  - The canary and the parity row matched.
  - The 25 repeated rows reproduced the variant step's traces.
- **Expert v11 passes 219 of the 240 merge rows under the variant, against 225 under IDM.**
  - 24 rows change verdict: 15 fail only under the variant, and 9 pass only under it.
  - **By the rule: "the total holds, the rows don't."** Both totals are quoted, 93.8% and 91.3%, and which rows fail
    depends on the background.
- **Like for like:**
  - IDM's braking fails 2 rows at the same moment (70, 84).
  - The variant's traffic fails 7 rows at the same moment (14, 62, 162, 174, 248, 332, 386). On 4 of them a
    background car brakes below −3 m/s²; on 3 our car is too slow.
  - The other 15 changes come with merges that move by more than 2 s.
- **The variant moves the nearby-braking failures; it doesn't remove them.** 7 rows fail on them under IDM, 9 under
  the variant, and only row 266 under both.
  - The hardest braking is −4.5 m/s², a car's normal full braking (`decel` 4.5 in every vehicle type), on 4 of the 7
    rows under IDM and 5 of the 9 under the variant.
- **No collision and no SUMO emergency braking** on any of the 240 rows, under either background.
- **Nothing adopted.**

## Decision v17-8: the stronger car (December 2, 2026)

**Your question:** "are we able to just have it speed up faster? then calculate projected merge paths and find one
that is between the cars so that i tcan maintain speed while merging safely?"

**Your answer:** "Yes, quick test". The option was to rerun Phase B's search on its 13 rows with the car at 3 m/s²,
scored separately, nothing adopted, inside the 80.9 s of study time left.

**Where 2.0 m/s² is the limit today:**
- The action maps to at most 2.0 m/s² (`environments/sumo_mappo_env.action_to_acceleration`).
- The environment's ceiling stops at 2.0, both in `acceleration_constraints` and in the v14 drive patch.
- The comfort conditioning clips at 2.0.
- The drive limit is the physics car's force balance at 700 N·m per driven wheel. That gives 1.86 m/s² on the flat
  at 13 m/s, less 0.1 m/s² of headroom.
- The expert's compose clips at 2.0. Its free-road term (2.0 in Phase B) and IDM's maximum (1.8) are lower still.

**The stronger car** (`traffic/v17_strong_car.py`):
- **Which car:** only the search's subject, from its branch time on.
- **Its top:** 3.0 m/s², for its request, its comfort conditioning and its ceiling.
- **Its drive:** the same car with 1,160 N·m per driven wheel, on the same grade, less the same 0.1 m/s² headroom.
  - On the flat that's 3.0 m/s² up to about 16 m/s, and 2.97 at 25 m/s.
  - On the steepest ramp grade, about 4.7%, it's about 2.55 m/s².
- **Unchanged:** the speed limit, the following and lane-end bounds, the 4 m/s³ comfort rate, and every check and
  gate. The physics car keeps 700 N·m.
- **Its driver** (branch ids ending `:strong`, `experiments/v17_branch.py`) raises the subject's own caps to 3.0:
  - the candidates' run-up, the free-road term, IDM's maximum acceleration and compose's clip;
  - in IDM, the maximum acceleration also scales the braking when the car is closer than its desired gap.
- **How it asks:** the action still can't say more than 2.0, so the driver hands the larger request to the
  environment beside it.

**Checked first:** a code check, uncharged and outside the ledger like v13's. It ran 6 episodes: expert v3's parity
row, and rows 10 and 0, which are outside Phase B's 13. The evidence is
`documentation/evidence/v17-merge/strong/code-check.json`. All 8 checks hold:
- with no car made stronger, the parity row reproduces its recorded report and trace;
- before the branch time, the stronger run's trace lines and expert records equal today's car's (83 lines and 664
  records on I-110 row 0, branching at 8.4 s);
- after it, the car asks for and gets more than 2.0 m/s² (27 of 186 decisions on row 10, up to 2.95), and SUMO
  carries every such command out exactly;
- the ceiling the driver uses equals the one the environment applies, at every decision;
- the other cars stay at or under 2.0 (at most 1.76 on row 0);
- a second run gives the same trace.

**The run.** One step, `experiments/v17_strong.py`, with 70 episodes including the canary:
- Phase B's 68 search runs, with the subject as the stronger car;
- expert v3's parity row.

Every run is graded by option 1, as recorded runs are. All of it is SUMO.

**Rule, fixed now.** It uses Phase B's bar, over the same 13 rows. A row is found when one of its stronger-car
candidates passes.
- **At least 7 found (half):** the planner (Phase C) is built with the stronger car, as planned.
- **5 or 6 found:** the planner is built with the stronger car, keeping only the moves that found drives.
- **Fewer than 5:** the stronger car doesn't clear plan v17's bar, and nothing is built.
- **Nothing is adopted either way.** The stronger car stays a SUMO what-if. Recorded results, the gate, the expert
  and the physics car stay as they are.
- **Each row is reported** beside Phase B's run of the same candidate. Any run past the study time left needs your
  raise.

**Cost:** ledger phase v17-8, capped at 80 s of the 80.9 s left, with no raise.
- The estimate is 61.4 s at b-search's measured pace, or 70.6 s with a 15% margin.
- The run stops before dispatch if that doesn't fit.

**What to keep in mind:**
- Phase B's write-up found no failing row held back by our car's own acceleration.
  - On rows 112 and 176 the car ahead sets the speed.
  - The I-110 failures are SUMO cars braking.
  - So a stronger car may change little. This tests that directly.
- A row found this way is found with a car stronger than the physics car.

**Result (December 2, 2026): 0 of 13 rows found, so nothing is built.** All SUMO. Evidence:
`documentation/evidence/v17-merge/strong/`.
- **Charged:** 61.9 s of the 80 s cap, over 70 episodes. Study time left: 19.0 s.
- **Checks:** the canary and the parity row matched. Before the branch time, all 68 runs equal Phase B's run of the
  same candidate.
- **No run passes,** with the stronger car or with today's (0 of 68 each), and no verdict changes.
- **The car used the extra acceleration** on 36 of the 68 runs, up to 2.95 m/s², on 11 of the 13 rows. SUMO carried
  every such command out exactly.
- **SUMO's emergency braking fell from 15 runs to 8.** On rows 276 and 304, the main-road car behind the gap no longer
  brakes at 9 m/s² as our car crosses.
- **Those merges fail the speed check instead.** On row 304 the car crosses at 19.15 m/s, against 17.47 with today's
  car.
  - The graded band restarts at that speed and climbs at 1.5 m/s².
  - The drive follows the environment's merge-speed target, which doesn't restart at the line and was 16.3 m/s there.
  - So the car slows and stays more than 2 m/s under the band for 5.1 s (speed match 0.58).
- **5 runs fail more checks than before.** On row 220 the car reaches the line 1.4 m/s faster, closes on the car ahead
  and brakes at −4.5 m/s² (a jerk of 51 m/s³).
- **What blocks the other rows is unchanged:** nearby SUMO cars braking at I-110, the car ahead on rows 112 and 176,
  and SUMO's emergency braking on row 106.
- **Under the rule:** fewer than 5 found, so the stronger car doesn't clear plan v17's bar. Nothing is built and
  nothing is adopted.
  - Only rows 302 and 304, which share their traffic, fail on nothing but the speed after the line. Fixing that would
    still leave the count under the bar.

## Decision v17-9: why the I-110 cars brake (December 2, 2026)

**Your answer:** "Yes, analyze". The option was to find out, offline and within none of the 19.0 s left, which lane
each braking car is in, how close it is to a lane end, and whether a car changes lanes in front of it.

**Result. All SUMO 1.27.1, from expert v11's saved study-01 runs; 0 s charged.** Evidence:
`documentation/evidence/v17-merge/braking-cause/`.
- **Every braking car is a SUMO car,** on all 18 failing samples of the 6 rows. On rows 70 and 84, A1's log names the
  same cars.
- **Rows 70, 84, 392, 406: SUMO's rule against overtaking on the right.**
  - SUMO lets a car pass a car in the lane to its left on the right side only when it is "congested", meaning under
    60 km/h (16.67 m/s).
  - Each braking car reaches 16.67 m/s behind a SUMO car in the lane to its left with a lower top speed. It brakes one
    0.1 s step, by up to 4.5 m/s², then speeds up again, every 1 to 1.5 s.
  - 33 of the six braking cars' 37 hard drops start at 16.67–16.97 m/s.
  - None of our cars is in that lane ahead, and the braking car is 5 to 125 m from ours.
- **Row 294: most likely SUMO's merge cooperation.** The main-road car behind our gap brakes at 4.5 m/s² for 1.1 s
  below 60 km/h, then holds about 12.5 m/s.
  - SUMO's ramp car ramp_2 merges in front of it at 22.8 s, with a follower at 12.34 m/s.
  - ramp_2 is out of our cars' view from 6.2 to 21.3 s, so this is likely, not proven.
  - Our cars run with lane-change mode 0, which SUMO applies before it asks a follower to slow, so they can't be the
    ones asking.
- **Row 266: a SUMO ramp car slows to merge behind our agent_2.** agent_2 is one of our main-road cars, passing at
  18 m/s. The ramp car is 133 m from its lane's end.
  - This is the one row where our fleet is involved.
  - Its graded car also fails jerk (29.3 m/s³), speed match (0.80) and two per-car gates of its own.
- **What-if on the same traces, sizing only:** without the braking samples, the graded car on rows 70, 84, 294, 392 and
  406 passes every other check. That's 230 of 240 study merge rows, not 225: an upper bound, not a forecast, since
  without SUMO's rule the traffic would move differently.
- **Why the rule bites here:**
  - The episodes cap the road at 18 m/s (64.8 km/h), just above 60 km/h, and the background cars' preferred speeds
    straddle it.
  - The road is in Los Angeles, and California allows passing on the right on multilane highways. SUMO's default
    rule is the European one, and our runs keep that default.

**What it means:** five of the six rows aren't ours to fix by driving. The nearby-braking check takes the nearest car in
each of the three lanes at any distance, so it counts braking our car didn't cause.

## Decision v17-10: passing on the right (December 2, 2026)

**Your answer:** "allow passing on the right". Evidence: `documentation/evidence/v17-merge/overtake-right/`.

**What was built** (all SUMO 1.27.1):
- **A background variant, `idm-overtake-right`** (`experiments/v15_pool.SUMO_OPTIONS`).
  - It keeps the recorded routes and background drivers, and starts SUMO with `--lanechange.overtake-right true`.
    That's SUMO's own option; its default is off.
  - It applies to every car, ours included. It's scored apart, like the v17-3 variant.
  - 4 new pool tests.
- **The code check** `experiments/v17_overtake_right_check.py`. It's uncharged and outside the ledger, as v17-8's was,
  and no study merge row runs in it.
- **The runner** `experiments/v17_overtake_right.py`, with two steps, each run once at most:
  - `all-merges`: expert v11 on the 240 study merge rows, plus expert v3's parity row;
  - `i110`: the same on the 30 I-110 merge rows only.
- **The pool's pin moves.** Its bytes are now pinned to this decision's configuration in two expert tests. The `idm` and
  `krauss` paths are unchanged, and both checks below re-ran recorded runs exactly.

**The code checks:**
- **Check a failed one of its 6 checks.** It ran study row 3 (the I-110 following case, not a merge row).
  - Five held:
    - parity;
    - the off run equals study-01's;
    - SUMO reads the option `false` off and `true` on;
    - the trace changes;
    - the on run repeats exactly.
  - The braking-pattern check failed. That row has 7 background cars and none brakes below −3 m/s², off or on, so it
    can't show SUMO's rule.
- **Check b passed all 6.** Its rows, fixed after check a and before it ran, were development rows 0 and 14 (I-110
  merge, not study rows).
  - Both off runs equal dev-06's, and the on run repeats exactly.
  - On row 14, with SUMO's rule on, main_13 brakes at −4.5 m/s² from 16.68 and 16.69 m/s: the rule's signature.
    With passing on the right allowed, neither happens.
  - The other hard braking is unchanged with the rule off:
    - row 14's ramp car merging, twice;
    - row 0's main_11 three times, from 16.20 and 14.15 m/s.
  - So the option reaches SUMO and removes the rule's braking. Nothing else changed on these two rows. Two rows are a
    small sample.

**The cost: my earlier quote was wrong.** I had said about 7 s, from v17-8's average of 0.88 s an episode. That average
holds only for a large batch.
- A run of a few I-110 episodes can't be shorter than its slowest episode plus the canary's re-run. Each takes 13 to 20
  s on this pool.
- So no run of these rows fits the 19.0 s left.
- The estimate now schedules the episodes in the pool's order, using each row's time in v17-7's run of the same rows.
  It adds the largest start-and-stop time measured on four runs from today (5.0 to 22.0 s).
- The largest, 22.0 s, is v17-7's own run of these 240 rows. So the `all-merges` estimate is close to that run's
  122.0 s by construction, not as a test of the model.

| Step | Episodes | Likely | Cap | Raise needed |
|---|---|---|---|---|
| `all-merges` (240 rows) | 242 | 122.1 s | 150 s | 131 s |
| `i110` (30 rows) | 32 | 56.7 s | 70 s | 51 s |

**The reading, fixed before any run** (`reading` in the runner):
- **The five rows v17-9 named** (70, 84, 294, 392, 406): how many pass with passing on the right allowed. Row 266 is
  reported apart.
- **Safety:** any row with a collision or SUMO emergency braking that had none under the recorded setting.
  - If there is any, nothing is adopted and those rows are written up.
- **All 240 rows with no new safety event:** passing on the right becomes the background for this track's later merge
  runs.
  - Both totals are quoted: 225 of 240 under SUMO's default, and the new one.
  - Changed rows are read as in v17-7. At most 12 changes, the score holds. More, but totals within 12: "the total
    holds, the rows don't". Otherwise both totals are quoted as equals.
- **I-110 rows only, with no new safety event:** not adopted yet. Adopting needs all 240 rows scored with it.
- **Unchanged either way:** no gate, verdict or recorded result changes, and no held-out row runs.

### The run: step `i110` (decision v17-11, December 2, 2026)

**Your answer to v17-11:** "ok run the 110 test". The 51 s raise wasn't needed: the physics plan left 186.1 s of study
time, more than the step's 70 s cap, so nothing was raised.
- **Charged:** 41.6 s of ledger phase `v17-10` (likely 56.7 s, cap 70 s), 93,972 decisions, 32 episodes. Study time
  left: 144.5 s. SUMO only, expert v11, run once.
- **Evidence:** `documentation/evidence/v17-merge/overtake-right/i110-report.json`.

**Result, the 30 I-110 merge rows (option 1 grading):**

| | SUMO's default | Passing on the right allowed |
|---|---|---|
| Rows passed | 23 | **26** |
| Collisions | 0 | 0 |
| SUMO emergency braking | none | none |

- **Four of the five rows v17-9 named now pass:** 70, 84, 294 and 392. Under the default they failed only the
  nearby-braking check.
- **Row 406 still fails,** now on `per_car_route_comfort_or_control`. **Row 266 fails the same three checks as before.**
- **One row breaks: row 14.** Its car agent_6 passed before; with the option, a neighbour brakes at −4.5 m/s² for 9
  samples (`rolling_merge_quality`). Row 112 fails as it did before.
- **Still failing, 4 rows:** 14, 112, 266 and 406.
- **28 of the 30 traces differ from the default's,** but only 5 verdicts change: 4 gained, 1 lost, net +3.

**The reading, fixed before the run:** "4 of the 5 rows decision v17-9 named pass with passing on the right allowed."
There was no new collision or SUMO emergency braking at I-110, so the option isn't ruled out. **Not adopted yet:**
adopting needs all 240 merge rows scored with it. This confirms v17-9's finding that SUMO's rule against passing on
the right is behind the I-110 braking on 4 of those rows. It doesn't show that SUMO's setting is the more realistic
one: the option changes every car's behaviour, ours included.

### The run: step `all-merges` (decision v17-12, December 2, 2026)

**Your answer to v17-12:** "Yes, run all 240". Expert v11 on the 240 study merge rows with SUMO started with passing on
the right allowed, run once, SUMO only.
- **The raise:** 5.5 s of the study total, as quoted. My quote was incomplete: the step shared ledger phase `v17-10`
  with the I-110 step, which left it 108.4 s against a likely 122.1 s, so it has its own phase, `v17-12` (cap 150 s).
- **Charged:** 124.0 s to phase `v17-12` (likely 122.1 s), 326,770 decisions, 242 episodes. Study time left: 26.0 s.
- **Evidence:** `documentation/evidence/v17-merge/overtake-right/all-merges-report.json`.

**Result (option 1 grading):**

| Case (30 rows each) | SUMO's default | Passing on the right allowed |
|---|---|---|
| I-110 merge | 23 | 26 |
| LA Pasadena, 8 of 16 | 27 | 30 |
| LA Pasadena, 1 of 16 | 27 | 29 |
| LA Adams, 8 of 16 | 30 | 30 |
| LA Adams, 1 of 16 | 30 | 30 |
| Ramp-started, 2 lanes, ramp 120 | 29 | 30 |
| Ramp-started, 2 lanes, ramp 180 | 30 | 30 |
| Ramp-started, 4 lanes, ramp 180 | 29 | 30 |
| **Total** | **225 of 240** | **235 of 240** |

- **12 rows change verdict:** 11 gain (70, 84, 106, 119, 176, 220, 228, 294, 302, 304, 392) and 1 loses (row 14).
  Still failing, 5 rows: 14, 112, 266, 276 and 406.
- **Safety:** no collision and no SUMO emergency braking, with or without the option.
- **183 of the 240 traces differ** from the default's, but only 12 verdicts change.
- **The five rows v17-9 named:** 4 pass (70, 84, 294, 392), as in the I-110 step. Row 406 fails on
  `per_car_route_comfort_or_control`, and row 266 fails the same three checks as before.

**The reading, fixed before the run:**
- **Safety:** no new collision or emergency braking, so the option is adopted as the background for this track's later
  merge runs. Both totals are quoted: 225 of 240 under SUMO's default, 235 under passing on the right.
- **Rows:** exactly 12 change verdict, the limit for "the score holds". The default's score stands, with the option's
  beside it as a robustness check.
- **What this does not show:** that the option is more realistic than SUMO's default. It changes every car's behaviour,
  ours included. It's SUMO only, on study rows; no held-out row ran, and no gate, verdict or recorded result changed.

### The run: the other failing study rows (decision v17-13, December 2, 2026)

**Your requests:** "try running other simulations that were failing now", then "Yes, raise 15 s". Expert v11 on the
study rows outside the merge cases that still fail under option 1, with passing on the right allowed. Run once, SUMO
only (`experiments/v17_failing_rows.py`, ledger phase `v17-13`).
- **The rows:** 6. Three comfort and jerk failures on the 2-lane road (142 and 324, passing; 211, cruise) and three
  Adams passing rows (167, 335, 419). The four other Adams passing failures of the older v15 grading pass under
  option 1's waiver, so they aren't run.
- **Charged:** 12.7 s (I had estimated 32.8 s, from an overhead measured on bigger runs), 9,444 decisions, 8 episodes.
  Study time left: 28.3 s. **The 15 s raise wasn't needed:** the 26.0 s that were left would have covered it. The raise
  stays in `STUDY_RAISE_S` unless you want it taken out.
- **Evidence:** `documentation/evidence/v17-merge/overtake-right/failing-report.json`.

**Result: 0 of 6 pass, with or without the option.**

| Rows | Fails | With passing on the right |
|---|---|---|
| 142, 324 (2-lane road, passing) and 211 (cruise) | comfort or control, raw request jerk | same failures, and the traces don't change |
| 167, 335, 419 (Adams passing) | the passing gate | same failure; the traces change slightly (decisions 958 to 958, 999 to 993, 1,046 to 1,041) |

- **No collision and no SUMO emergency braking,** with or without the option.
- **What it means:** the option can't help these rows. The 2-lane rows are our own car's jerk, which SUMO's passing rule
  doesn't touch (their traces are identical). The Adams passing rows still fail the passing gate.
- **Nothing is adopted or changed.** It's a report-only check, on study rows.

## In short

- **The best way is a compromise: first measure how much driving alone can fix, then teach the driver to
  predict.**
  1. **Phase B, the ceiling search.** SUMO here has no randomness. So for each failing study merge row we can replay
     the run up to the moment the merge starts and try other drives for the failing car. A drive that passes proves
     the row can be fixed by driving.
     - This is the outsider's "find the ceiling first", run with the expert's controls.
  2. **Phase C, expert v15.** If the search fixes at least half the rows, build a planner. It simulates the cars
     around ours a few seconds ahead and chooses the gap, the crossing time and the speed together.
     - The outsider's moves (runway launch, group release) are what it chooses between. Its predictions decide
       which move pays.
     - This is the expert's planner with the outsider's moves.
  3. **Phases D and E.** Check it on the study rows, then once on fresh merge rows, paired against expert v12. The
     pass rules are fixed in this plan before anything runs.
- **Learning, cooperation and changes to roads or traffic come later**, and only where the search shows they're
  needed. Each is your decision.
- **Cost:**
  - Phases A to C: at most 235 s of the 344.6 s of study time left, so no raise.
  - Phases D and E: about 361 s more, so a raise of about 250 s, asked after Phase C.

## What the failing merges look like

**Where they fail.** Held-out-6 and -7 share the same merge driving and grading, so they pool to 150 LA merge rows.
- 122 of 150 pass (81%; with 150 rows that means roughly 74–87%).
- Pasadena in dense traffic with 8 of 16 cars ours passes 19 of 30. The I-110 lane drop passes 20 of 30. Those two
  hold 21 of the 28 failures.
- 22 of the 28 failing rows have a car below the speed band, and every one traced was too slow. The other 6 fail only
  because a nearby car braked harder than 3 m/s².

**The study rows this plan works on** (step study-01, expert v11; v12 drives merge rows as v11 does, per v13's
notes in `traffic/v16_rule_expert_v13.py`). Under the grading recorded then, before option 1, 23 of the 150 LA merge
rows fail:

| Case | Failing rows | Failing cars |
|---|---|---|
| Pasadena, dense, 8 of 16 ours | 8 | 9 |
| Pasadena, moderate, 1 of 16 ours | 8 | 8 |
| I-110 lane drop | 7 | 7 |
| Adams, both cases | 0 | 0 |

The three test-road ramp cases pass 88 of 90 study rows.

**Why the cars are slow:**
- **Short ramps.**
  - A ramp car starts 42–50 m before the yield line at about 13 m/s. It can accelerate at about 2 m/s² at most, so
    it reaches roughly 17–19 m/s at the line. The gaps need 18–31 m/s.
  - Unless a gap arrives when the car does, the car waits, and a waiting car has no runway left.
- **No prediction, and hesitation.**
  - The environment's gap plan looks only at the nearest car ahead and behind, and assumes both hold their speed.
  - The driver passes up gaps, waits, then commits late: 21 commit-then-abort flips per driver in study-03's 60 rows.
  - It speeds up slowly even after committing: 195 of the 310 too-slow samples on held-out-7 came after the commit.
  - v13's timed approach engaged on only 6 of 68 ramp cars in study-03, and each ended while braking. In the longest
    case the gap it aimed for failed the gap test 2.3 s in. It couldn't predict whether the gap would still be there.
- **I-110.**
  - The through lane carries a platoon of 3–5 cars. The environment's lane-change check stayed shut on 51–96% of
    decisions, because the car ahead in the target lane was too close.
  - The car must also stay behind the slow car in the lane it is leaving, often one of ours at about 5.6 m/s. So it
    enters at 5.7–7.5 m/s where the band wants 10–12.
- **Nearby braking.**
  - The check takes the hardest braking of any car around ours: ahead or behind, in our lane or either side lane
    (`environments/highway_flow_rl_v04_env.py:94`).
  - In the failure study only 3 of 10 such brakes happened near our lane change.
  - The background cars are SUMO IDM drivers with a 4.5 m/s² braking limit and no randomness. The −4.5 readings are
    cars braking at that limit.
- **Learning never had the levers.** Imitation copied the rules. MAPPO chose only when to ask for room and when to
  help, and every trained policy ended up making the rules' choice.

**Two more facts that shape the plan:**
- **The experts read the background cars' own settings.** Expert v3's code, which every later expert inherits,
  looks up each car's SUMO acceleration, braking, time gap and minimum gap (`traffic/v15_rule_expert.py:390`). A
  real car can't do that, so the planner is built two ways and the value of that knowledge is measured.
- **Physics is a separate problem.** All 5 merges driven in PhysX failed the settled-merge check, mostly at sharp
  slope changes in the road model.

## The options compared

| Strategy | Gain on the failing merges | Can the result be trusted? | Fair to a real car? | Cost | Needs you |
|---|---|---|---|---|---|
| Keep patching the rules | Small: v13 gained 1 row of 60 | Yes | As today | Low | No |
| Predictive planner on its own | Unknown until the ceiling is known; it is exactly what v13 lacked | Yes: a white box with tests | Yes, with the nominal model | Medium | Budget |
| Cooperation with our other cars | Some, where several cars are ours: the hive-mind's v05 passes 66 of 80 of its rows against v12's 56. Its later ideas didn't beat v05 at the yield ramps, and the I-110 lead didn't confirm (H-23) | Yes, on its own rows | Needs car-to-car radio | Medium | Yes; the hive-mind track's |
| Learning (RL or imitation) | Small until there is a better teacher: MAPPO converged to the rules | Hard to check; it can learn to game the checks | Yes, if its inputs are realistic | High | Yes (training) |
| Change roads or traffic | Large in places, but the extra lane didn't help | Scores stop being comparable | Depends on the change | Medium | Yes, each change |
| **Compromise: ceiling first, then the planner with the outsider's moves** | **The search shows the headroom before we pay for more; the planner targets the measured cause** | **Yes: every step has a check fixed in advance** | **Yes, with the nominal model** | **≤ 235 s, then about 361 s** | **Budget only, for now** |

**Where each idea lands:**

| Idea | From | Evidence so far | In v17 |
|---|---|---|---|
| Find the ceiling first: search with perfect knowledge for any merge that passes | Outsider | It worked for Adams passing: 6 of 11 rows there turned out to be impossible, and the waiver followed | Phase B |
| Predict, then choose gap, crossing time and speed together | Expert | v13 failed for lack of it; the background has no randomness | Phase C, the core |
| Commit discipline: full-rate run-up, abort only for safety | Expert | 195 of 310 slow samples after the commit; 21 flips | Phase C |
| The ramp as a runway: wait back and launch on a timer | Outsider | Failed without prediction (v13) | A move in B and C |
| Release a ramp queue into one gap together | Outsider | Queues at Pasadena with 8 of 16 ours, and the I-110 platoon | A move in C |
| Send a gap downstream: our upstream car eases off | Outsider | Phase 0 row 22: 8.5 s sooner at 16.7 m/s; 3 cars each lost 1.5–2.9 s | One candidate in B; a move only after v17-5 |
| Book slots, virtual car, clear the right lane | Outsider | The hive-mind's early merge order (v06-first) passed 55 of 80 yield-ramp rows against v05's 59 | Hive-mind track; v17 offers it the planner's crossing times |
| Teacher and student ("learning by cheating") | Expert | Learning has had nothing better than the rules to copy | After E (v17-4) |
| RL with the real levers | Expert | MAPPO converged with only 2 yes/no levers | Only if the student stalls below its teacher |
| Log which nearby car braked and why | Expert | 6 of 28 failures are braking-only | Phase A, logging only |
| Background that doesn't over-brake, or SUMO's zipper merging | Both | Changes the environment and raises a realism question | Only if B shows braking blocks every drive (v17-3) |
| Faster ramp acceleration with the lane-change check | Expert | About 2 m/s more at the line; the extra lane failed on gap acceptance (5 of 33 gaps) | Only if B shows the ramps block every drive (v17-3) |
| SUMO's own drivers as a baseline | Expert | Needed for the paper; SUMO's ramp cars merged at about 6.6 m/s on the extra-lane roads | A candidate in B; optional in E |
| Change how merges are graded | Neither | You decided to keep it (v16-16) | Not in v17 |

## Where the two views meet, and the compromise

- **They agree on the cause.** The car arrives too slowly and too late because the driver can't see ahead. Both
  lists start from "find the ceiling first", and both want the car to cross the line already moving.
- **They disagree in four places:**
  - **How to see ahead.**
    - The expert wants a model of the other cars; the outsider wants to try moves in the simulator.
    - **Compromise:** the simulator search is the measuring tool and the teacher, never a driver, because it sees
      the future. The model is the driver, and the search checks the model.
  - **Who moves.**
    - The outsider wants freeway cars to help (slots, sending gaps). The expert counts what that costs them.
    - Both have a point. Where most cars are ours, the hive-mind's v05 beats v12 (66 against 56 of 80 of its rows).
      But at the ramps cooperation mostly moved the waiting: our other cars lost three seconds for every four the
      ramp cars gained. And with half the cars ours, v05 still fails about 4 in 10 I-110 rows, because requests
      between our cars can't fix a merge among SUMO's drivers (hive-mind analysis v02).
    - **Compromise:** a cooperative move is only a candidate whose cost to every car is predicted and counted, and
      only once the one-car ceiling is known. Cooperation stays the hive-mind track's.
  - **Learning.**
    - The expert wants a learned policy in the end; the outsider wants a workaround now.
    - **Compromise:** build the white-box planner first, since it is cheap and testable. Learning then copies it, so
      for the first time it has something better than the rules to copy.
  - **Changing the world.**
    - The outsider's polite SUMO cars and the expert's ACC-style background both change the environment.
    - **Compromise:** only where Phase B shows no drive passes. Each change is then scored as a separate variant,
      and each is your call.
- **Why this is the best of the options:**
  1. It goes after the measured cause, slow and unpredicted merges, not a new place.
  2. Every step has a check that can fail, written before it runs.
  3. The first phases cost at most 235 s and tell us whether the later ones are worth paying for.
  4. The measuring stick stays fixed: no gate, road or traffic change.
  5. The search's examples become the teacher if we train later.

## Phase A: measurement

### A1. Log which nearby car braked

**Built:**
- In `environments/highway_flow_rl_v04_env.py`, where the hardest nearby braking is taken (line 94), any reading
  below −3 m/s² also writes one line to a new `neighbour-braking.jsonl` in the episode folder. The line records:
  - the time, our car and the braking car;
  - where the braking car is relative to ours (our lane or a side lane; ahead or behind);
  - the braking car's leader and the gap to it (SUMO's `getLeader`), and whether that leader is one of ours;
  - whether our car is mid lane change, and whether the braking car is the rear car of the gap ours is merging
    into.
- The step's sample, the decisions and the grades don't change. Nothing reads the new file except the analysis.

**Checked:**
- **Parity:** expert v11 drives 6 study rows (2 failing rows from each failing case) with the log on. Each trace
  hash must equal study-01's recorded one.
- **The log fires:** the 2 I-110 rows are 70 and 84, where a nearby car braked below −3 m/s². Their logs must have
  those brakes.
- **Unit test:** a made-up set of neighbours gives the expected record.
- **Cost:** 6 episodes, about 5 s.

### A2. The development baseline, offline

**Built:** a script that regrades study-01's 240 merge rows under option 1, the grading used since held-out-6.
They are the 150 LA merge rows and the 90 test-road ramp rows. It reads saved episodes only, as
`documentation/evidence/v16-benchmark/held-out-7/approach-review.py` does. It writes to
`documentation/evidence/v17-merge/baseline/`:
- rows and merging cars passing per case, with Wilson 95% intervals;
- for each failing car, its time below the band before and after the stop line, its commit flips and its holding
  time.

**Checked:** before it reports option 1, it must reproduce study-01's recorded counts exactly: 385 of 420, and the 23
failing LA merge rows.

**Phase B's rows** are the LA merge rows that still fail under option 1: at most 23.

## Phase B: the ceiling search

**The question:** for each failing car, is there a drive that passes today's checks, with every other car unchanged
until the moment the search takes over?

**Built:**
- **`experiments/v17_branch.py`**, a driver wrapper (driver id `branch:v12`).
  - Up to the branch time it is expert v12, exactly.
  - From then on one car, the subject, follows a candidate drive. Every other car of ours stays with v12, reacting
    as usual.
  - The environment's safety bounds, lane-change check and overrides apply as always, so a candidate can't do
    anything v12 couldn't request.
  - The subject, branch time and candidate travel in the pool task.
  - On each row's first run it also saves a snapshot of every car within 300 m at the branch time: id, lane,
    position, speed, acceleration and SUMO settings. Phase C's offline tests use these.
- **The branch time** is the decision at which v12 first plans the subject's merge. That is its first decision with
  an active yield entry, or, at I-110, its first with the lane end within 300 m.
- **`traffic/v17_profiles.py`**: speed profiles made of braking, holding and run-up pieces. They keep jerk within 3
  m/s³ (the rate band of the expert's `compose`) and acceleration within the drive ceiling. Each is solved to cross a
  point at a chosen time and speed, or as fast as the limits allow.
- **`experiments/v17_ceiling.py`** runs the search on the pool and writes the evidence to
  `documentation/evidence/v17-merge/ceiling/`.

**Candidates for each failing car**, tried in this order. The first one that passes ends that car's search.
1. **Go now:** run up at the ceiling from the branch time into whichever gap the environment's gap plan names,
   with no gap-test veto.
2. **Follow the environment's merge speed:** track the target the environment's own speed-match sample uses, as
   closely as the limits allow. This asks whether that target can be driven at all.
3. **Runway launch into the plan's gap:** hold back, then launch so the car crosses the line as the gap arrives, at
   the fastest line speed the car ahead of the gap allows. It is v13's timed approach without v3's gap test.
4. **Runway launch into the next gap.**
5. **Runway launch into the gap before,** if the car can reach it at the ceiling.
6. **SUMO drives the car** from the branch time, with its own car-following and junction rules and our car's
   settings. This is also the first look at a SUMO-driver baseline.
   - Not verified yet: the environment may need a way to hand a car back to SUMO.
   - If that would change anything for other drivers, this candidate is dropped.
7. **Send a gap,** on the 8-of-16 rows only: the nearest car of ours upstream in the target lane eases off at 1 m/s²
   from 5 s before the branch time, until the gap in front of it fits the subject. The subject runway-launches into
   that gap, and the time the helper and the cars behind it lose is reported.

**At I-110**, candidates 3 to 5 become:
- pace below the platoon, so a gap comes alongside;
- line up with the 1st, 2nd or 3rd gap behind the car alongside, and ask for the lane change as soon as the
  environment's lane check opens;
- never crawl in the old lane.

**More rules:**
- **Found drives:** each is run again from scratch in a fresh worker. It must give the same verdict and trace hash.
- **The row with two failing cars:** each car is searched with the other on v12. The row counts as found only if a
  joint run with both found drives passes, which costs one more episode.

**Checked:**
- **Code check on 2 rows, before the search:**
  - a wrapper that never branches reproduces v12's trace hash;
  - each row's v12 run matches study-01's v11 trace hash. A mismatch is reported, and that row then uses v12's own
    run as its base.
- **Unit tests:** profiles reach their crossing time within 0.1 s and speed within 0.2 m/s, inside the limits.
- **Same grading:** every branch run is graded by the same option-1 pipeline as the benchmark.
- **The report:**
  - for each car: found or not found, and by which candidate;
  - for cars not found, why the best candidate failed: the rear car braked below −3, too slow before or after the
    line, a stop, the car ahead, or the environment's bounds or lane check.
- **Honesty:** a found drive proves the row can be fixed by driving. "Not found" only means none of the tried drives
  passed, not that none exists. So v12's passes plus the found rows give a lower bound on the ceiling.

**Rule for what follows, fixed now.** Counted over Phase B's rows:
- **At least half found:** Phase C goes ahead as planned.
- **At least 5 found, but fewer than half:** Phase C keeps only the moves that found drives. The causes on the other
  rows are written up for you (v17-3).
- **Fewer than 5 found:** Phase C isn't built. The causes go to you with the evidence (v17-3).

**Cost:**
- At most 200 episodes: 23 first runs, 6 candidates for each of 24 cars, the gap candidate for 9 cars, up to 23
  repeat runs and one joint run. The code check adds 4.
- About 175 s at most; capped at 200 s.

## Phase C: expert v15, the predictive planner

The next number in the expert line, unrelated to plan v15. Driver id `rule:expert-v15`, registered in
`experiments/v16_pool.py`.

**Built:**
- **`traffic/v17_forward.py`, the forward model.** It rolls the cars around ours about 10 s ahead with IDM, each car
  keeping its lane, vectorised over all candidates with numpy. It has two settings:
  - **privileged:** each car's own SUMO settings, which the experts read today;
  - **nominal:** one setting for every car, that of the middle of the three background driver types (time gap 1.75
    s, acceleration 2.0 m/s², braking 4.5 m/s²). It uses the lane's speed limit, not each car's own speed factor.
    This is the setting a real car could use.
- **`traffic/v17_rule_expert_v15.py`,** built on v12. It changes only what happens at an active yield entry and at the
  I-110 lane drop; everything else is v12's.
  - **Candidates:** every half second it plans again. It builds candidates from three gaps (the plan's, the one
    before, the one after), crossing times from the earliest possible to 4 s later in 0.5 s steps, and three run-up
    shapes (launch at the ceiling, hold then launch, steady). Each becomes a profile from `v17_profiles`.
  - **Kept only if, in the forward model:**
    - the rear car of the gap brakes no harder than 2.5 m/s², a margin of 0.5 on the check's 3;
    - our car never comes closer to the car ahead than the environment's following bound;
    - there is no stop longer than 1 s;
    - the profile stays within the ceiling and 3 m/s³.
  - **Chosen by cost:** our delay plus the predicted delay of the cars behind in both lanes, with comfort as a
    tie-breaker.
    - The grade is not part of the cost.
    - The environment's gap plan is the default choice; another gap is chosen only if it costs less.
  - **Commitment:** once the run-up toward a chosen gap and time has begun, they are kept. The car picks again only if
    the rear car's predicted braking passes 3 m/s² or the car ahead blocks. Each new pick is logged as a flip.
  - **After the line:** it runs up at the ceiling (about 2 m/s², not the 1.5 m/s² run-up the experts use today)
    toward the road target, within the environment's bounds.
  - **Queues (group release):** a car whose leader on the ramp is ours plans against that leader's committed
    profile, so both can take one gap when it fits.
  - **I-110:**
    - It chooses a through-lane gap and a pace that brings our car alongside it with the environment's lane check
      open, using the check's own thresholds (`_projected_mask` in `environments/highway_merge_v15_env.py`). It asks
      for the change then.
    - In the old lane it keeps at least the slower of the band's lower edge and the car ahead's speed, so the cars
      behind aren't held up.
  - **Moves Phase B didn't find useful are left out,** per its rule.
  - **Every plan is logged:** gap, crossing time, line speed, the rear car's predicted braking and predicted delays.
    So prediction errors can be measured.

**Checked:**
- **Unit tests** (`tests/test_v17_forward.py`, `tests/test_v17_profiles.py`, `tests/test_v17_expert_v15.py`):
  - **Forward model against SUMO,** on a small straight test road built in the test with netconvert. Cars of the
    three driver types follow a braking leader and take a cut-in at 10 m. With privileged settings, predicted speeds
    must be within 0.2 m/s and gaps within 0.5 m over 8 s. With nominal settings the error is measured and reported.
  - **Profiles:** crossing time within 0.1 s, speed within 0.2 m/s, jerk within 3 m/s³, never above the ceiling or
    the curve speed cap.
- **Against the search, offline:** from Phase B's snapshot of each found row, the planner must rank a passing move
  among its top 3. Otherwise the model is fixed before anything runs.
- **No change elsewhere:** on 8 study rows, one per case without a merge (passing, cruise, following and the rest),
  v15's trace hashes must equal v12's.
- **Code check** on the found rows (at most 12), in both settings:
  - The nominal setting must pass at least half of them.
  - No safety event: no collision, time to collision never under 3 s, headway never under 1.5 s, no car braking
    harder than 4.5 m/s².
  - Prediction errors, privileged setting: median crossing-time error within 0.5 s and median rear-car braking error
    within 0.5 m/s². For the nominal setting they're reported.
  - If the nominal setting is more than 1 row behind the privileged one, Phase D runs both on the LA rows.
  - It also measures v15's extra worker time per episode. If v15 costs more than 1.3× v12, the D and E budget is
    re-sized before it's asked for.
- **Trip records:** 2 rows run with SUMO's trip records on must give the same trace hashes as without, before Phase
  E relies on them.
- **Cost:** at most 34 episodes (12 rows in two settings, 8 rows for the no-change check and 2 for the trip records),
  about 29 s.

## Phase D: the study check

**Run:** v15 on the 240 study merge rows (150 LA and 90 test-road ramps), in the nominal setting, plus the privileged
setting on the LA rows if Phase C calls for it. They are compared row by row with v11's study-01 runs under option
1.
- That comparison stands in for v12, which drives merges as v11 does: v12 changed only the passing lane change on
  passing tasks (per v13's notes and the driver list in `experiments/v16_pool.py`). Phase B checks it on the traces of
  its rows.
- If any of those traces differ, Phase D also runs v12 on the 150 LA rows (about 129 s more) and compares with that
  instead.

**Rule, fixed now.** These rows are the ones B and C were developed on, so the result is optimistic. Phase E runs
only if all of these hold:
- v15 passes at least half of the rows Phase B found;
- it breaks at most 2 merge rows that v11 passed;
- there is no safety event.

If they don't all hold, Phase E isn't run and I report.

**Cost:** 240 episodes, about 206 s (plus about 129 s if both settings run).

## Phase E: the fresh check

**Run:**
- **A new row set, `v17-fresh-merge`.** The five LA merge cases at 15 new seeds each (75 rows) and the three
  test-road ramp cases at 5 each (15 rows), so 90 rows.
- **Fresh seeds:** each row gets its own seed, checked against every seed used so far, so each row is its own
  traffic pattern.
- **Drivers:** v12 and v15 each drive all 90 once. SUMO's trip records are switched on for both; they record the
  run and don't change it, as Phase C checks.
- **Never rerun.**
- **Optional:** SUMO's own drivers on the same rows, as the paper's baseline.

**Rule for adopting v15 at merges, fixed now:**
- **Gain:** let b be the rows v15 passes and v12 fails, and c the reverse. v15 needs b − c ≥ 5, and a one-sided
  exact sign test on the b + c rows that differ of p ≤ 0.05. For example, 7 against 1 gives p = 0.035; 6 against 1
  gives 0.06 and doesn't pass.
- **Safety:** no safety event on a row whose v12 run doesn't have it.
- **The other cars:** the total road time of every car that isn't merging rises by at most 10%. That's the
  hive-mind track's lesson: a quick merge can be paid for by the cars behind.
- **If the gain fails** but the rest holds, v15 isn't adopted and the result is reported as it is. No second fresh
  set without your decision.

**Reported:**
- rows passing per case, with Wilson intervals;
- b and c with the test;
- per-car pass rates;
- prediction errors;
- how many of Phase B's found rows v15 fixed;
- privileged against nominal, if both ran.

All of it is SUMO and labelled so.

**Cost:** 180 episodes, about 155 s (plus about 77 s for the baseline).

## Later, each your decision

- **v17-3, the roads or the traffic,** only if Phase B shows driving alone can't reach the rows. In order of evidence:
  - (a) faster ramp acceleration (3 m/s²) together with a wider lane-change check;
  - (b) a background driver that doesn't over-brake on cut-ins (Treiber and Kesting's ACC model), or SUMO's zipper
    merging.
  - Each is scored as a separate variant and never mixed with today's scores.
- **v17-4, a learned student:** a policy with realistic inputs (positions and speeds within sensor range, no SUMO
  settings) learns from v15 by DAgger (the student drives and v15 labels). It is trained in SUMO only, and measured
  against v15 on new rows. The budget is sized then.
- **v17-5, cooperation:** the hive-mind track's drivers (slots, sending gaps, the virtual car) use v15's predicted
  crossing times. That session owns it.
- **v17-6, physics:** drive 2–3 of the fixed merges in PhysX, labelled physics. This needs the road model's slope
  breaks fixed first, which is a 3D-model change.

## How each step is verified

| Step | Check | Pass rule | Phase |
|---|---|---|---|
| Braking log | Trace hashes on 6 study rows; the log on rows 70 and 84 | Equal to study-01's; both brakes logged | A |
| Option-1 baseline | Reproduce the recorded counts first | Exact | A |
| Branch wrapper | A never-branching run | Equal to v12's trace | B |
| v12 = v11 on merges | v12's run of each failing row | Equal to study-01's trace; else v12's own run is the base | B |
| Found drives | Run again from scratch | Same verdict and trace | B |
| Profiles | Unit tests | Within 0.1 s and 0.2 m/s; jerk ≤ 3 m/s³ | B, C |
| Forward model | Against SUMO test scenes | Within 0.2 m/s and 0.5 m over 8 s (privileged) | C |
| Planner against the search | Phase B's snapshots, offline | A passing move in its top 3 on every found row | C |
| No change elsewhere | 8 study rows without a merge | Equal to v12's traces | C |
| Predictions | Logged plans against what happened | Median errors ≤ 0.5 s and ≤ 0.5 m/s² (privileged) | C, D |
| Study check | Row by row against v11 | Half of the found rows fixed, ≤ 2 broken, no safety event | D |
| Fresh check | Row by row against v12 | b − c ≥ 5, p ≤ 0.05, no new safety event, others' time ≤ +10% | E |

## Budget

**What it's based on:**
- Merge episodes took 11.1 (study-01) and 11.6 (held-out-7) worker-seconds on average, for 80 simulated seconds.
- Held-out-7 charged 177.1 s for 2,381.9 worker-seconds.
- So a merge episode costs about 0.86 s of charge at 16 workers.

| Phase | SUMO episodes | Charge |
|---|---|---|
| A | 6 | about 5 s |
| B | at most 200, plus 4 in its code check | at most 175 s; capped at 200 s |
| C | at most 34 | about 29 s |
| **A to C** | | **at most 235 s of the 344.6 s left** |
| D | 240 (plus 150 if both settings) | about 206 s (plus 129 s) |
| E | 180 (plus 90 for the baseline) | about 155 s (plus 77 s) |
| **D and E** | | **about 361 s, so a raise of about 250 s; about 330 s with the baseline** |

**How it runs:**
- Every SUMO run in this plan is charged, code checks included, to a new ledger phase, v17-1, capped at 235 s.
- Runs go only when the hive-mind session has no SUMO run going, checked in the coordination file and with the
  machine's load. They use at most 16 workers, below normal priority.
- The coordination file gets a start and a done line for each run.

## Decisions for you

- **v17-1 (answered "Yes, start A–C", December 2, 2026):** start Phases A to C, charged to ledger phase v17-1, capped at 235 s from the 344.6 s left. Phase
  B's rule decides whether C is built.
- **v17-2 (after C):** a raise of about 250 s for D and E (about 330 s with the SUMO-driver baseline). It doesn't
  apply now, since C isn't built.
- **v17-3 (answered "Test traffic variant", December 2, 2026; run the same day):** changes to the roads or the
  traffic. Phase B's causes and the options are in `documentation/evidence/v17-merge/ceiling/README.md`. The variant
  and its result are in [Decision v17-3](#decision-v17-3-the-traffic-variant-december-2-2026).
- **v17-4 (after E):** the learned student.
- **v17-5 (any time):** cooperation, through the hive-mind track.
- **v17-6 (later):** physics.
- **v17-7 (answered "Score all merges", December 2, 2026; run the same day):** what follows from the variant, if
  anything. The run, its rule and its result are in
  [Decision v17-7](#decision-v17-7-all-merges-under-the-variant-december-2-2026).
  - **Stop here (my recommendation):** keep the recorded background and grades.
    - The result goes into the paper as a sensitivity finding: on 4 of the 13 failing merge rows, how SUMO's IDM
      cars brake is what fails the row.
    - Nothing more is spent, so the 152.9 s stays.
  - **Score all merges under the variant:** expert v11 on all 240 study merge rows, scored apart as a second
    background.
    - That's about 204 s at this run's rate, so it needs a raise of at least about 50 s.
  - **Not offered:** making the variant the recorded background. It changes the traffic, not just the braking (1 of
    25 sampled rows breaks, and merges move by up to 21.6 s), and every recorded number would have to be rerun.
- **v17-8 (answered "Yes, quick test", December 2, 2026; run the same day):** the stronger car. See
  [Decision v17-8](#decision-v17-8-the-stronger-car-december-2-2026).
- **v17-9 (answered "Yes, analyze", December 2, 2026; done offline the same day):** why the I-110 cars brake. See
  [Decision v17-9](#decision-v17-9-why-the-i-110-cars-brake-december-2-2026).
- **v17-10 (answered "allow passing on the right", December 2, 2026):** what follows from v17-9.
  - The options were to test with SUMO's rule off (my recommendation), or to record it and stop.
  - My cost for the test, about 7 s with no raise, was wrong. See
    [Decision v17-10](#decision-v17-10-passing-on-the-right-december-2-2026).
  - The variant, its code checks and its runner are built. No run yet.
- **v17-12 (answered "Yes, run all 240", December 2, 2026):** all 240 merge rows were scored with passing on the
  right: 235 of 240 against 225, adopted for later merge runs. See
  [The run: all-merges](#the-run-step-all-merges-decision-v17-12-december-2-2026). Study time left: 26.0 s.
- **v17-11 (answered "ok run the 110 test", December 2, 2026):** the I-110 rows were run once with no raise. See
  [The run](#the-run-step-i110-decision-v17-11-december-2-2026).
  - The options were:
  - **All 240 merge rows (my recommendation):** a raise of 131 s. The phase cap is 150 s, and it's likely about 122 s.
    It's the only run that can make passing on the right the setting, under the reading above.
  - **I-110 rows only:** a raise of 51 s. The cap is 70 s, and it's likely about 57 s. It shows whether the five rows
    pass and whether any I-110 row breaks. Adopting would still need all 240 rows later.
  - **No raise:** nothing runs. The variant stays built, and the finding goes into the paper as a limit of the benchmark.

## What this plan doesn't do

- **Not touched:** no change to the gate or any recorded verdict (v16-16), and no held-out row run.
- **Not changed:** the roads, the 3D model and the recorded background traffic. The v17-3 variant runs beside it and
  is scored apart.
- **Not done:** no Isaac Lab training, no merge to main, and no run before your yes.
- **No cooperative driver** in this track; that's the hive-mind session's.
- **No driving from the search:** its drives see the future, so they measure and teach but never drive.

## Risks and how they're handled

- **The nominal model may be too wrong:** one setting stands in for three driver types. It is measured in Phase C
  before any study run, and Phase D runs both settings if needed.
- **The planner may not carry over to new traffic:** it is shaped on the study's failing rows. Phase E is a fresh
  set, run once, paired, with its rule fixed now.
- **Quicker merges may cost the cars behind:** the hive-mind track saw 3 s lost for every 4 gained. Phase E's third
  rule caps it.
- **Found drives may pass only just:** for example a speed match of 0.90 against the 0.90 needed. The report gives
  each found drive's margin.
- **The planner's best gap may differ from the environment's gap plan, which the grade uses:** the plan's gap is the
  default, and how often v15 picks another is reported.

## Files (when approved)

- **New:**
  - `experiments/v17_branch.py`, `experiments/v17_ceiling.py`;
  - `traffic/v17_profiles.py`, `traffic/v17_forward.py`, `traffic/v17_rule_expert_v15.py`;
  - `tests/test_v17_*.py`;
  - evidence under `documentation/evidence/v17-merge/`, and runs under `outputs/highway-merge-v17/`, which stays out
    of Git.
- **Changed:**
  - `environments/highway_flow_rl_v04_env.py`: the braking log only;
  - `experiments/v16_pool.py`: driver ids `branch:v12` and `rule:expert-v15`, and the row set `v17-fresh-merge`.
