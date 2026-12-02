# Highway merge training plan v16: merges that look like driving, on the 3D road

Written by the main Claude session on November 28, 2026, on branch
`2026-11-17-claude-policy-candidate` after commit `a2aaed4`.

**Status: Phase 0 done** (November 28, 2026; offline, uncharged): see
[Phase 0 results](#phase-0-results). Phases 1–5 are proposed. Nothing in them has been built, run or
charged, and each needs your go-ahead.

**Benchmark goal: met** (November 28, 2026), at the bar: expert v12 passes 189 of 210 (90.0%) of the seventh fresh
held-out set, the 189 needed. See [Benchmark results](#benchmark-results-the-90-goal-november-28).

**Next for merges: [plan v17](highway-merge-training-plan-v17.md)** (proposed December 2, 2026; nothing run). It
first measures how many failing merges driving alone can fix, then builds a driver that predicts the cars around it.
Nothing in v16 changes.

**User request (November 28, 2026):** "Yes, plan v16", in answer to "Move the remaining work into a
v16 plan?". In the same message: "lookat how we previosuly fixed the merge speed. would that method
help what we are currently doing?" That question is answered in
[The earlier merge-speed fix](#the-earlier-merge-speed-fix-would-it-help-now) below.

v16 keeps v15's rules-first design and its tools. It changes what counts as success, and it takes
on the three things v15 left open: the slow merges into traffic, physics on the 3D road, and our
own cars making room for each other.

## Where v15 left off

All from [plan v15](highway-merge-training-plan-v15.md) and the shared ledger.

| Area | Result | Kind |
|---|---|---|
| SUMO, development rows (70) | The policy and rule expert v3 pass 62. Round 16 passes 36 | Re-baselined gates |
| SUMO, held-out rows (42, run once) | The policy passes 34 (81%, 67–90%). Round 16 passes 25 (60%). +21.4 points, p = 0.012 | Re-baselined gates |
| Learning | The policy is an exact copy of expert v3. No RL was trained: the Phase 4 probe found room on only 2 of the 8 development rows the policy fails | — |
| Merging into traffic (12 ramp cars) | A median 24.4 s to merge, at 24 mph, crawling for about 16 s. Round 16: 6.2 s at 43 mph, but 2 cars never merged and 4 of the 9 rows had SUMO emergencies | Development rows, matched traffic |
| Why the merges are slow | On 6 of the 12 cars, no gap passes the gap rule until the traffic has passed, for any driver. On the five short ramps, 7–10 s below 11 mph is forced | Offline, from saved SUMO records |
| The I-110 merge case | No driver passes it at any held-out seed | Re-baselined gates |
| Physics (PhysX on the LA model) | No row passes. Controller C2 halves the failed gates on row 11 and on the southbound corridor | Physics, not a replay |
| Coordination | "Open a gap for a merging car we control" was in the plan but never built | — |
| Study time | 1,414.8 s left of 64,700 | Ledger |

**The v15 code that v16 starts from:**
- Expert v3 (`traffic/v15_rule_expert.py`) and the policy `l2:bc7c050f6d3da3ce`.
- Expert v4 is kept in the code but not used.
- The movement checks M1–M4 (`traffic/v15_movement.py`) are reported, not used as pass/fail gates.
- C2 is the default physics controller.
- The spawn-speed fix is in place but not yet confirmed by a drive.

## The earlier merge-speed fix: would it help now?

### What fixed the merge speed before (v11, November 17)

There were two parts. Both are in [plan v11](highway-merge-training-plan-v11.md).

1. **The merge-speed rule (rounds 13–14).**
   - **What it does:** a car that must change lanes to merge may start the lane change only after
     it has matched the speed target, within 2 m/s, for 40 decisions in a row (4 s). Near the lane
     end the rule lets go, so it can delay a merge but never prevent one.
   - **Why it was needed:** the round-9 policy merged on the first decision it was allowed. That
     was at 29 mph into 50–55 mph traffic, 0.1 s after entering an auxiliary lane about 800 m long.
   - **What it did, with no training:**
     - the 120 m ramp case's speed match went from 0.461 to 0.938, with the lane change at 12.4 s
       and 49 mph instead of 3.2 s and 29 mph;
     - the 4-lane 180 m ramp case went from 0.369 to 0.944;
     - gates went from 3 of 8 to 5 of 8.
   - **Where it failed:** the I-110 merge, whose ending lane was about 360 m long. The rule blocked
     the only gap, and the car stopped at the lane end.
2. **The scripted merge approach (probes 01–07).**
   - **What it does:** while a merge is pending, the car tracks 0.7–0.9 m/s under the speed target,
     then hands back after the lateral merge.
   - **Why under the target:** a faster car was ahead in the target lane. Waiting a little slower
     lets the gap behind it open in time.
   - **What it did:** probe 07 qualified all four merging cars, including I-110 (0.994), on 1 seed
     per case.

**Both work the same way.** The car drives alongside the traffic in a lane of its own, builds up
speed, and slides into a gap at traffic speed.

### Is it in v15 already? Yes, for lane-change merges

- **The rule:** v15's environment keeps it in the lane mask, with 40 decisions, a 15 s release and a
  150 m minimum. This is in `environments/highway_merge_v15_env.py` (`_merge_speed_gate`) and in the
  round-24 settings v15 runs with. Expert v3 requests a merging lane change only where that mask
  allows it.
- **Where it helps:** on the three ramp cases with an auxiliary lane, expert v3 passes 10 of 15
  development rows on round 24's gates (4, 2 and 4 of 5). Round 16 passes 8.
- **Not carried over:** the scripted approach is not in v15. Expert v3 follows its own target
  instead.

### Would it help the slow merges? Not on today's roads

- **The slow merges aren't lane changes.** All 12 cars are on the LA ramps, where SUMO joins the
  ramp to the right mainline lane at a yield line. There's no added lane: the car crosses a
  junction, and the lane mask never acts.
- **The model has no acceleration lane.** Plan v12 (round 19) built these roads exactly as the 3D
  model has them: "The model has no acceleration lane, so neither do these roads." So the yield
  line comes from the model itself.
- **There's no room to match speed.** On the five short ramps the car starts 42–50 m from the line
  at about 29 mph.
  - The gaps in the traffic need 40–69 mph at the line.
  - The car can reach at most 36–40 mph by the first gap.
  - Holding it back until its speed matches would only make it wait longer.
- **The scripted approach needs the same thing:** a lane alongside the traffic, where gaps slide
  past while the car waits at nearly traffic speed. At a yield line the car can only wait at the
  line.

### Where it would help

- **With an acceleration lane on the LA ramps.**
  - **The same test once had one.** Round 18 ran on an invented 250 m auxiliary lane. Round 19 ran
    on the model's roads with none.
  - **Same policy and cases, different road:** both validated the same round-16 policy on the same
    14 cases. The pooled merge-speed match was 0.567 with the invented lane and 0.381 without.
    - On the model's roads, the single-car merges had 35–41% interventions and peak jerk above
      50 m/s³: the car braked to the line, waited, and pulled away from a stop.
    - Plan v12's verdict: "The policy has only ever merged from an acceleration lane."
  - **Not a clean comparison:** the speed limits also changed between those rounds, from 60 and
    30 mph to 65 and 45 mph.
  - **An expectation, not tested:** with an acceleration lane, v15's existing merge-speed rule would
    apply as it does on the ramp cases.
  - **The cost:** an acceleration lane means changing the 3D model as well as SUMO's network, so
    physics drives stay on the same road. You have ruled out changing the model so far (decision 18
    in v15). It's your call: see decision v16-2.
- **On the I-110 merge case.**
  - **Why it's a candidate:** it has a lane where the car waits beside the traffic before the lane
    ends. That's where the scripted approach qualified the car in v11, at 1 seed.
  - **Today:** no v15 driver passes the case at any held-out seed.
  - **The plan:** Phase 0a tests the approach offline first. (Result: it doesn't help, but a steady
    approach well below the platoon does. See [Phase 0 results](#phase-0-results).)

## Goals

1. **Merges that look like sensible driving.** Movement counts alongside the safety, comfort and
   merge-quality gates: no hard braking on an open road, no long crawl, no speed-up-then-brake, and
   merge speed close to the traffic's.
2. **Driving on the 3D road in physics.** Rows that pass in SUMO should pass in PhysX.
3. **Our cars make room for each other.** A mainline car we control eases off to open a gap for a
   merging car we control.
4. **Learning only where the rules leave room.** v15 showed that the rules alone set the score.

## Kept from v15

- **The controller:** rules first. A rule executor drives every decision, and a learned layer
  chooses the maneuver. Each new behaviour is written as a rule, tested, then imitated.
- **Gates:** each gate is checked against the rule expert before anything trains against it.
- **Evaluation:**
  - development rows for tuning;
  - new held-out rows, run once at the end (v15's 42 have been used);
  - Wilson intervals and paired comparisons on matched rows;
  - results reported by ramp situation (clear, traffic, blocked, I-110).
- **Judging the driving:** by the actual movement (speed traces and frames), not only the numbers.
  Every video is labelled physics or kinematic replay.
- **Tools:**
  - libsumo, with at most 16 workers at below-normal priority;
  - the shared runner module `experiments/v15_runner.py`;
  - slim committed configs.
- **Unchanged unless you decide otherwise:** the road model, the 3D model and the car's provisional
  physics settings.

## Phases

### Phase 0: offline checks (uncharged, no simulation)

From saved records and code only.
- **0a, the I-110 merge case:**
  - Why does expert v3 fail it at every held-out seed?
  - Would the v11 scripted approach (0.7–0.9 m/s under the target while waiting) change that?
  - The test: an open-loop replay on the saved records, with its caveat stated.
- **0b, gap-opening:** on rows 8, 9, 22 and 37, the four development rows where our own cars are in
  the traffic stream:
  - how much our mainline car would have to slow to open a gap that passes the gap rule;
  - what that does to its own movement (M1, M4) and to the cars behind it.
- **0c, movement checks as gates:**
  - Score M1–M4 on the 70 development rows for expert v3, from the saved records.
  - Propose limits and any exemption where the road forces the movement. For example, M2 can't be
    met on the short yield ramps.
- **0d, what an acceleration lane would take:**
  - Where it would go and how long: drawn from v15's ramp cases and from round 18's 250 m lane, not
    invented.
  - What changes in SUMO's network and in the 3D model.
  - Which recorded results it would invalidate.
  - Nothing is changed.

**Output:** a section in this plan with the results and the sizes of the phases below.

### Phase 0 results

**Asked:** "Yes, run Phase 0" (November 28, 2026).

**What this is:** offline readings of expert v3's saved SUMO records (v15 Phase 2 run 3), the
networks and the 3D model. Nothing was simulated or charged, and every result is post hoc. The
full report, with its caveats, is
[documentation/evidence/v16-phase0/report.md](evidence/v16-phase0/report.md).

- **0a, I-110: v3 drives alongside the platoon, and the v11 approach would too.**
  - **Why v3 fails:** lane 1 carries a platoon of 3–5 cars. v3 runs beside it 3–7 m/s slower,
    finds no gap that passes its test, and stops or crawls at the lane end. It merges at 2–4 m/s
    (row 14: 10.3 m/s).
  - **The v11 scripted approach (0.8 m/s under the lane-1 car):** stops at the lane end on every
    row.
  - **What works in an open-loop replay: wait well below the platoon.** At a steady 10 m/s the
    lead car merges on all 5 rows at 12.9–14.6 m/s by 27.7–31.1 s, with no M1, M2 or M4 flag.
    v3 merges at 26.5–43.2 s.
  - **The pessimistic case** (SUMO's ramp car behind ours keeps its recorded change) is 30.6–40.2 s.
  - **Row 28's follower:** it would brake 2.99 m/s², just under the gate's 3.0.
- **0b, gap-opening: it helps on row 22 only.**
  - **Row 22:** our car agent_5 eases off by 3.1 m/s at 1.0 m/s². The ramp car then crosses 8.5 s
    sooner, at 16.7 m/s, without stopping. agent_5 and the two cars behind it lose 1.5–2.9 s each,
    and none brakes harder than 1.0 m/s².
  - **Row 37:** the 49.8 m ramp forces a stop whatever the stream does.
  - **Rows 8 and 9:** their streams already have passing gaps by 7.5–11.7 s. The time is lost in
    the ramp queue: v3's own wait on row 8, a blocked leader on row 9.
- **0c, movement checks as gates: v3 doesn't meet them where the road allows it.**
  - **Who fails:** 27 of its 46 merging cars fail M1, M2 or M4. That is all the blocked and I-110
    cars, 11 of the 12 stream cars, 4 of the 15 lane-change merges, and none of the 7 clear ones.
  - **As gates:** v3 would pass 48 of 70, against 62 now. With exemptions where the road forces the
    movement, it would pass 49 of 70. The exemptions:
    - M2 is forced only on the five short-ramp rows, by 7.0–9.9 s;
    - M4 is not counted behind a close leader.
- **0d, an acceleration lane: it fits, but the 3D model needs real edits.**
  - **Where:** one ramp per LA network.
  - **The length:** round 18's 250 m lane (244 m compiled) fits both ramps in SUMO and on the 3D
    road, and so would plan v12's 266 m.
  - **The 3D model:** the right barrier is 4.23 m from the right lane's centre and the deck ends at
    4.83 m. A 3.66 m lane needs 5.49 m. So the deck, barrier, paint, bridge edges and lane graph
    change, and the model's generator is not in the repository.
  - **It would invalidate:**
    - 30 of the 70 development rows;
    - 18 of the 42 held-out rows for each of 3 drivers;
    - 12 physics drives;
    - three v15 evidence sets.

**The sizes of the later phases, after Phase 0:**

| Phase | Work | Cost |
|---|---|---|
| 1, option A | Nothing | 0 s |
| 1, option B | Re-run the baselines on the new roads, plus the 3D-model edits above | About 238 s (the earlier estimate, not re-sized); the model work is unsized |
| 2, expert v5 | Three rule changes, each replayed offline first with the Phase 0 tools: the I-110 steady approach, gap-opening where it opens a gap (row 22's kind), and the ramp queue on rows 8 and 9 (v3 waiting past gaps that pass its own test). Then a SUMO check on the 70 rows | About 105 s per driver, about 210 s for two |
| 3, imitation | Only if v5's maneuver choices differ from v3's | Up to 1,690 s, sized after Phase 2 |
| 4, physics | The torque-limit rule, then matched rows | 400 s, then about 46 s per drive |
| 5, held-out | New rows, run once | About 110 s |

**What it means for the decisions:**
- **v16-2:** option A, the current roads, is enough for Phase 2's three changes. Option B is the
  only fix for the five short ramps, where the stop is forced. It is a separate call: it needs the
  3D-model edits and re-runs 30 development rows.
- **v16-3:** gap-opening as a rule first. Phase 0 found one row where it clearly pays off. It might
  also help on the I-110 rows where our own cars are in the platoon; that is untested.
- **v16-4:** keep M1–M4 as reported checks and make them expert v5's targets. As gates today, v3
  would drop to 48 or 49 of 70.
- **v16-5:** no raise is needed before Phase 3. Phases 1, 2, 4 and 5 come to about 720 s with
  option A and about 958 s with B, against 1,414.8 s left.

### Phase 1: the road (depends on decision v16-2)

- **Option A, keep the model's roads:** nothing changes. On the short yield ramps, the wait is set by
  the road and the gap rule.
- **Option B, add an acceleration lane to the LA ramps,** in SUMO's network and the 3D model alike.
  - Every SUMO baseline (expert v3, the policy, round 16) is re-run on the new roads.
  - Recorded results on the old roads stay as they were, labelled.
  - **Cost:** about 238 s of SUMO time, the side session's estimate from v15's 405,397 recorded
    decisions. The model work isn't sized yet.
  - **Planned (November 30):** [the acceleration-lane plan](highway-merge-accel-lane-plan.md) replaces this with
    steps: the lane in SUMO first, checked on 60 study rows (about 47 s), and the 3D model only if that shows a gain.
    A full re-run is needed only if the new roads replace today's.

### Phase 2: rules (expert v5)

- **Gap-opening:** our mainline car eases off within the comfort limits to open a gap for our
  merging car. It's a rule first, used only where Phase 0b shows it helps.
- **The I-110 approach:** only if Phase 0a supports it.
- **Testing:** an offline replay first, then a SUMO check on the 70 development rows.
- **Cost:** about 105 s per driver, from v15's Phase 2 runs (90–112 s each).

### Phase 3: imitation (only if the learned layer's choices change)

- **Why it would be needed:** gap-opening is a maneuver the learned layer would choose, so the
  policy would need to imitate it.
- **The method:** v15's, behaviour cloning then DAgger.
- **Cost:** v15's Phase 3 took 1,690.0 s. Starting from v15's policy should take less; it will be
  sized after Phase 2.

### Phase 4: physics

- **The torque-limit rule** (decision 16 in v15): a physics-only rule for decisions where the car is
  at its torque limit, tested on the 5 northbound rows.
  - At most 400 s.
  - It also confirms the spawn-speed fix.
- **More rows:** the drivers that pass in SUMO, on matched rows. Each drive costs about 46 s (the
  physics gap's 10 drives took 462.7 s).
- **The car's physics settings** stay provisional unless you decide otherwise (decision v16-6).

### Phase 5: held-out check

- **What:** new held-out rows, built for v16 and run once, for the final drivers and round 16.
- **Cost:** v15's held-out check took 110.8 s for three drivers on 42 rows, plus building the rows.

## Benchmark results: the 90% goal (November 28)

- **Asked:** `/goal` "using test benchmarks, keep going until the vehicle can pass atleast 90%".
- **Recorded meaning:** a rule driver tuned on development rows in SUMO (re-baselined gates, no new safety event kind)
  passes at least 90% of a fresh held-out set, run once: 38 of 42, and after held-out-3, on the user's choice of a
  larger set, 189 of 210.
- **Result: met on the seventh fresh check, at the bar.**
  - On the third held-out check, expert v11 passed **38 of 42 (90.5%)** of `v16-held-out-3`, at the bar by one row
    (95% interval 78–96%, Wilson).
  - The user then chose a larger fresh check ("Run 210 fresh rows (Recommended)"). On the 210 rows of
    `v16-held-out-4`, v11 passes **186 (88.6%)**, 3 short of the 189 needed (95% interval 83.6–92.2%).
  - After the study the user approved one gate fix, the queued-rear rule, and a fifth fresh check ("Yes, fix the
    gate"). On the 210 rows of `v16-held-out-5`, graded with the rule, v11 passes **184 (87.6%)**, 5 short (95%
    interval 82.5–91.4%). Under the earlier gates alone it passes 181. See
    [The fifth check](#the-fifth-check-held-out-5-with-the-queued-rear-rule-210-rows).
  - The user then chose decision v16-7's option 1 ("Option 1: widen, run"): two more grading fixes and a sixth fresh
    check. On the 210 rows of `v16-held-out-6`, v11 passes **188 (89.5%)**, 1 short (95% interval 84.6–93.0%). With
    the approved rule alone it passes 187, and under the earlier gates alone 181. See
    [The sixth check](#the-sixth-check-held-out-6-with-decision-v16-7-option-1-210-rows).
  - The user answered decision v16-8 with "just do what you think", and Claude chose its option 1: expert v12, a
    passing fix, and a seventh fresh check graded as held-out-6. On the 210 rows of `v16-held-out-7`, v12 passes
    **189 (90.0%)**, the 189 needed (95% interval 85.2–93.4%). With the approved rule alone it passes 185, and under
    the earlier gates alone 180. See
    [The seventh check](#the-seventh-check-held-out-7-with-expert-v12-210-rows).
- **Best estimate:** over all 1,134 rows v11 was never tuned on (development-d, held-out-3, held-out-4, the study set,
  held-out-5 and held-out-6) it passes:
  - **1,008 (88.9%, 86.9–90.6%)** under the earlier gates;
  - **1,032 (91.0%, 89.2–92.5%)** with the queued-rear rule. The rule was found on the first 714 of these rows, so
    its gain there (646 → 661) is in-sample. On held-out-5 and held-out-6, which it had not seen, it gained 3 and 6
    rows.
  - **1,049 (92.5%, 90.8–93.9%)** under option 1. Its two fixes were sized on the first 924 rows, so 861 of these
    are post hoc; of v11's sets, only held-out-6 was graded with them before it ran (188, 89.5%).
  - These are v11's totals. Expert v12 has one fresh check, held-out-7 (189 of 210 under option 1). It drives the 12
    cases without a passing task exactly as v11, so only held-out-7's 30 passing rows test its changes.
- **Caveats:**
  - Seven held-out checks have run (v5 32 of 42, v9 37 of 42, v11 38 of 42, 186 of 210, 184 of 210 and 188 of 210,
    and v12 189 of 210), each on fresh rows, run once. The bar was met on the seventh, with no row to spare, and
    held-out-7's 95% interval (85.2–93.4%) includes rates below 90%. On the two fresh sets graded with option 1,
    v11 and v12 pass 377 of 420 (89.8%).
  - held-out-4 has one event of a kind v11 had not had before: an override episode, on row 130, which fails.
    held-out-5 has no new kind: 2 cut-ins (row 14 fails, row 114 passes), which v11 had on development rows.
    held-out-6 has no new kind: 6 cut-ins, and an override episode and a stop on row 42, which fails.
    held-out-7 (v12) has no new kind: 5 cut-ins, on rows 22, 37, 93 and 112; only row 93 fails, on the speed band.
  - On passing yield-ramp rows the car still crawls below 1 m/s for up to about 10 s (see Movement).

| Step | Driver | Rows | Passed | Note |
|---|---|---|---|---|
| dev-01, dev-b-01 | v5 | dev 70, dev-b 42 | 64, 39 | v5: v3 with merge following and free-road changes |
| held-out | v5 | 42 | 32 | first held-out check, failed; its rows became development-c |
| dev-02, dev-03 | v6, v7 | dev 70 | 64, 63 | rejected |
| dev-04, dev-b-02, dev-c-01 | v9 | 154 | 64 + 41 + 36 = **141** | kept: v7's gap selection, v8's run-up toward the planned arrival |
| dev-05, dev-b-03, dev-c-02 | v10 | 154 | 65 + 40 + 36 = 141 | rejected: the smaller bound margin cost a 13.8 m/s^3 jerk on dev-b row 0 |
| held-out-2 | v9 | 42 | 37 | second held-out check, failed; its rows became development-d |
| dev-06, dev-b-04, dev-c-03, dev-d-01 | v11 | 196 | 65 + 41 + 36 + 37 = **179** | kept (v9: 178): v10 without the smaller bound margin |
| held-out-3 | v11 | 42 | **38** | third held-out check, disclosed; at the bar by one row |
| held-out-4 | v11 | 210 | **186** | fourth check, 210 fresh rows (the user's choice); 189 needed, not met |
| held-out-5 | v11 | 210 | **184** | fifth check, graded with the queued-rear rule (181 without it); 189 needed, not met |
| held-out-6 | v11 | 210 | **188** | sixth check, graded with option 1 (187 with the approved rule alone, 181 under v15's rules); 189 needed, not met |
| study-02 | v12 | study 60 passing | 52 | regression check (v11 51 of the same rows) |
| held-out-7 | v12 | 210 | **189** | seventh check, graded as held-out-6 (185 with the approved rule alone, 180 under v15's rules); 189 needed, met |
| study-03 | v13 | study 60 LA merge | 53 | driver-fix check (v11 52 of the same rows; 59 against 58 under the approved rule and option 1) |

- **The raise:** after held-out-2 the user approved raising phase `v16-2`'s decision cap from 1,200,000 to 2,000,000
  ("Yes, raise it"). Its time cap and the study total were not raised. held-out-3 ran in phase `v16-5`, on what
  phase `v16-4` had left.
- **Tried and dropped (uncharged):** a v12 draft that judged "go now" from the car's measured acceleration. It made
  held-out-2 row 10 worse (0.217 against 0.584).
- **held-out-3's four failures:**
  - **Row 8:** the planner mismatch (the car waits for a car the gate's planner doesn't see).
  - **Row 10:** the commit flip. The car commits, goes back to waiting and commits again, down to 0.48 m/s.
  - **Row 28 (I-110):** in band throughout, but it stops for 1.6 s on the approach (1 s allowed).
  - **Row 39 (Adams focused):** 0.839 of samples in band.
- **Movement** (speed traces): of 24 merging cars, 6 drop below 1 m/s before merging. Four of them pass the
  gate: rows 24 and 25 crawl below 1 m/s for 10.5 s and 8.2 s at the short LA yield ramps, and row 11 for 4.5 s.
  The gate counts only speeds below 0.1 m/s as stopped. These waits are the road's (no acceleration lane, plan v16
  option A).
- **Video of row 37** (a kinematic SUMO replay, not physics; outside Git): the ramp car speeds up from 27 to 60 mph and
  merges at 6.0 s without slowing. It is one of the clean merges; the crawls above are not shown.

### The larger check: held-out-4 (210 rows)

- **Asked:** "Run 210 fresh rows (Recommended)": settle the 90% question with a larger fresh set instead of counting
  38 of 42.
- **Set:** `v16-held-out-4`, the same 14 cases at 15 seeds never used before (6958001–6958015), 210 rows, run once in
  its own phase `v16-6`. Its allowance (460,000 decisions, 400 s) came from the study's remaining time; the study
  total was not raised.
- **Result:** expert v11 (unchanged) passes **186 of 210 (88.6%)**; 189 were needed. Charged 182.3 s and 407,694
  decisions; the study has 231.5 s left.
- **By case** (passed of 15):
  - Pasadena northbound merge, 8 of 16 cars: **8**
  - I-110 merge: **9**
  - Pasadena northbound focused merge: **11**
  - Adams southbound passing, 4 of 16 cars: **12** (the passing gate)
  - cruise (`v05-val-0-cruise`): **13**
  - 2-lane ramps, 120 m and 180 m: **14** each
  - the other seven cases: 15
- **The 24 failures:**
  - 19 on merge quality (the speed band). 11 of them are on the Pasadena rows, and 6 are on the I-110 merge.
  - On rows 98, 112 and 118, a neighbouring car brakes at about −4.5 m/s² (the gate allows −3).
  - 3 on the passing gate (Adams passing rows 27, 111 and 167).
  - 2 on cruise comfort or control (rows 57 and 169).
- **Events:**
  - 3 cut-ins (rows 92 and 168 pass, row 98 fails) and 1 stop (row 130, which fails). v11 already had both kinds on
    development rows.
  - 1 override episode, also on row 130 (2-lane ramp, 120 m): a kind v11 had not had before.
- **Movement:** of 141 graded merging cars, 27 drop below 1 m/s before merging, 22 of them on passing rows.
  - On six passing LA rows (39, 107, 109, 148, 150 and 151), the car crawls below 1 m/s for about 10 s at the yield
    line.
- **What it means:** the 42-row checks were too small to tell 88% from 90%. On the larger set, v11 is at about 89%,
  short of the goal. The weak spots are the Pasadena merges and the I-110 merge.
- Evidence: `documentation/evidence/v16-benchmark/`; the full log is in `TRAINING_COORDINATION.md`.

### Study data and the failure analysis (420 study rows)

- **Asked:** "raise budget to get more data to study. then parse through all the data, organize it as if you are
  prepping for machine learning analysis. then analyze the data for anything or any metrics that can be used to infer
  places we can specifically improve at."
- **Budget:** the study cap rose by 800 s (`STUDY_RAISE_S`). The study set charged 348.6 s; **682.9 s are left**.
- **Study set:** `v16-study`, 14 cases at 30 new seeds, 420 rows, phase `v16-7`. It was declared study data before
  it ran, so it is not a held-out check.
  - Expert v11 (unchanged) passes **385 (91.7%)**.
  - One free-road stop (row 228, ramp 120 m), a kind no earlier v16 run had; the row fails.
- **Over all 714 rows v11 was never tuned on:** **646 (90.5%, 95% interval 88.1–92.4%)**. The goal as recorded is
  still not met: held-out-4 was the check (186 of 210).
- **Dataset:** four tables, outside Git (`outputs/highway-merge-v16/dataset/`), built by
  `experiments/v16_dataset.py` from all 19 benchmark steps.
  - The tables: 1,512 episodes, 6,372 controlled cars, 965 merging cars, 520,630 decisions.
  - Every verdict was rebuilt and matches its step's report.
  - The dictionary, provenance and analysis output are in `documentation/evidence/v16-dataset/`.
- **Findings:** see [v16-study-failure-analysis.md](v16-study-failure-analysis.md). In short:
  - Four cases hold 58 of the 68 failures: Pasadena merge 8/16, I-110 merge, Pasadena merge focused and Adams
    passing.
  - **Pasadena:** the car waits at the yield line inside the graded window while the band's lower edge sits more than
    2 m/s above it: 30 of 33 such cars fail, against 0 of 30 otherwise. Removing those misses would flip up to 26
    rows (94.1%).
  - **Cause:** the environment's `merge_context` takes the nearest car behind us as the gap's rear, so it often
    picks the car queued behind us on our own ramp. The gap plan then sees an open gap and asks for 15.1 m/s while
    v11 waits for a real mainline car.
    - A gate that ignores those samples would flip 18–20 rows (93.0–93.3%; held-out-4 193–195 of 210). No passing
      car would change.
    - This is a gate change, for the user to decide, and the goal would then need a fresh held-out check.
    - **Proposed rule, re-graded exactly offline** (`experiments/v16_whatif_queued_rear.py`, all 19 steps): at a
      yield entry, while the car is at most 3 m/s, don't grade a decision whose gap-plan rear is queued behind us on
      our own approach.
      - 26 cars go from fail to pass and none the other way, for every driver v5–v11.
      - v11's never-tuned rows: 646 → 661 of 714 (92.6%). Held-out-4: 186 → 193 of 210.
      - **Approved** ("Yes, fix the gate") as `experiments/v16_regrade.py`, used only for held-out-5 (below).
  - **I-110:** 10 of the 17 failing cars fail on neighbour braking. Only 3 of those brakes come near the car's own
    lane change.
  - **Adams passing:** 11 rows complete no pass.
    - A pass counts when a car's map y is 10 m beyond the slow leader's. The leader starts near the end of the route
      and leaves about 20 s in.
    - In 6 of the 11 rows, no car could reach it even at the speed cap from t=0.
    - In 2 more rows, the car following it was refused every left change by the environment's gap check.

### The fifth check: held-out-5, with the queued-rear rule (210 rows)

- **Asked:** whether to adopt the queued-rear gate rule and run one fresh held-out set. Answer: "Yes, fix the gate"
  (it arrived in the same message as the goal's automatic reminder).
- **Rule:** `experiments/v16_regrade.py` (`queued_rear_ineligible`). At a yield entry, while the car is at most 3 m/s,
  a decision is not graded when the gap plan's rear is a car queued behind us on our own approach.
  - Only held-out-5 is graded with it. Every earlier step keeps its gates (`experiments/v15_regrade.py` is unchanged).
- **Set:** `v16-held-out-5`, the same 14 cases at 15 seeds never used before (6960001–6960015), 210 rows, run once in
  phase `v16-8`. Its allowance (460,000 decisions, 400 s) came from the study's remaining time; nothing was raised.
- **Result:** expert v11 (unchanged) passes **184 of 210 (87.6%)**; 189 were needed.
  - Under the earlier gates alone it passes 181. The rule gains rows 36, 134 and 204 and loses none.
  - Charged 191.8 s and 406,221 decisions. **491.1 s of study time are left.**
- **By case** (passed of 15; held-out-4 in brackets):
  - Adams southbound passing, 4 of 16 cars: **7** (12)
  - I-110 merge: **9** (9)
  - Pasadena northbound merge, 8 of 16 cars: **10** (8)
  - Pasadena northbound focused merge: **11** (11)
  - 2-lane ramp, 120 m: **13** (14)
  - 4-lane ramp, 180 m: **14** (15)
  - the other eight cases: 15
- **Adams passing, 8 rows** (the passing gate). Checked exactly (`experiments/v16_adams_reach.py`): the leader follows
  its own path at its held 10 m/s, and each car's map y falls at most at the 26.8 m/s cap from its first record
  (optimistic for the car):
  - **Rows 13, 69 and 153:** no car can get 10 m past the slow leader before it leaves the road.
  - **Rows 27, 125 and 195:** possible under the bound only 0.1–1.2 s before the leader leaves. No car ever gets
    behind the leader.
  - **Rows 181 and 97:** a car follows the leader for 16 s and 11.5 s while the environment's lane-change check
    refuses the left change.
    - In row 181 it never allows one.
    - In row 97 it allows one at 14.0 s. The car is in the left lane by 15.6 s but isn't 10 m past when the leader
      leaves, about 19.4 s.
  - So none of the 8 is clearly within the driver's reach.
  - **A correction:** the study's quick bound (`experiments/v16_trace_checks.py`) took each car's first record, at
    0.2 s, as its start at 0 s, which flattered the cars by about 0.3 s. Its count on the earlier fresh rows is
    unchanged (6 of 11 out of reach), but here it had put row 69 within reach.
  - **Where the leader starts** varies by seed:
    - Here 9 of 15 rows put it within 20 m of the start of the last edge (sb4), and 7 of those fail.
    - On the 51 earlier fresh rows, 19 did and 8 of those failed; 3 of the other 32 failed.
- **Pasadena, 9 rows** (the speed band, with the rule applied):
  - **5 cars** (rows 8, 22, 24, 64 and 122) never slow to 3 m/s at the yield entry; their slowest in the graded window
    is 4.1–5.4 m/s. Yet they are more than 2 m/s below the band for 41–46 of their 160–161 samples. The rule doesn't
    cover them, and they haven't been looked at yet.
  - **3 cars** (rows 92, 164 and 178) wait while the gap plan's slot is behind the rear car, not between two cars. The
    rule covers only "between".
  - **Row 120:** the rule exempts 20 samples, and the car still misses on 20 others (0.857).
- **I-110 merge, 6 rows:**
  - Rows 14, 42, 98 and 182: a neighbouring car brakes harder than −3 m/s² (−4.17 to −4.5). Rows 14 and 42 also miss
    the band (0.88 and 0.886).
  - Row 140: 0.87 in band. Row 196: no stable merge.
- **Ramps, 3 rows** (rows 4, 7 and 130): in band throughout, but a neighbouring car brakes at −4.03 to −4.5 m/s².
- **Events:** 2 cut-ins (row 14 fails, row 114 passes). v11 had cut-ins on development rows: no new kind, and no stops
  or overrides.
- **What it means:**
  - The goal is still not met. The rule fixed fewer rows here (3) than on held-out-4's rows, where it was found (7).
  - Half of the 26 failures (13) are the Adams passing rows (8) or rows where a neighbouring car brakes harder than the
    gate allows while ours stays in band (5; whether ours caused the braking isn't checked here).
  - The other half are speed-band misses (Pasadena 9, I-110 3) and one I-110 car with no stable merge.
- **The 5 Pasadena cars that miss without waiting** show the same plan mismatch the rule targets:
  - 33–36 of each car's 41–46 misses come while the gap plan's rear is a car queued behind it (a ramp-flow car, or in
    row 64 our own car on the same approach) and the road target is 18.8–20.1 m/s.
  - The car is rolling at 4.1–5.5 m/s then, above the rule's 3 m/s limit.
- **A wider rule, sized offline** (uncharged; `experiments/v16_whatif_queued_rear.py`, evidence
  `documentation/evidence/v16-dataset/whatif_queued_rear_speed.json`). Every limit below was chosen after held-out-5
  ran, so none of these numbers counts as a goal check:

  | Speed limit | held-out-5 | held-out-4 | 924 never-tuned rows | Passing rows that would fail |
  |---|---|---|---|---|
  | 3 m/s (approved) | 184 | 193 | 845 | 0 |
  | 4 m/s | 185 | 193 | 846 | 0 |
  | 5 m/s | 187 | 195 | 852 | 0 |
  | 6 m/s, 8 m/s or none | 189 | 194 | 854 | 1 (held-out-4 row 24: 0.907 → 0.899) |

  - 5 m/s is the highest limit at which no passing row on any of the 20 recorded steps would fail.
- Evidence: `documentation/evidence/v16-benchmark/held-out-5/`.

### The sixth check: held-out-6, with decision v16-7 option 1 (210 rows)

- **Asked:** "Should I go with option 1 (widen both fixes, then run held-out-6 once) or option 2 (keep the gates and
  stop)?" Answer: "Option 1: widen, run". It was the reply button's label, and like "Yes, fix the gate" it arrived at
  the end of the goal's automatic reminder.
- **Rules** (`experiments/v16_regrade.py`, used only for held-out-6):
  - the queued-rear rule applies while the car is at most 5 m/s, not 3 m/s;
  - `unreachable_pass_waived`: on an Adams passing row, the passing gate's failure is dropped when no car could have
    got 10 m past the slow leader before it leaves the road, even at the speed cap from its first record
    (`experiments/v16_adams_reach.episode_reach`). Every other gate still applies.
  - Every earlier step keeps its gates. Held-out-5 still grades 184 at 3 m/s with no waiver.
- **Set:** `v16-held-out-6`, the same 14 cases at 15 seeds never used before (6961001–6961015), 210 rows, run once in
  phase `v16-9`. Its allowance (460,000 decisions, 400 s) came from the study's remaining time; nothing was raised.
- **Result:** expert v11 (unchanged) passes **188 of 210 (89.5%, 95% interval 84.6–93.0%)**; 189 were needed, so the
  goal is not met, by one row.
  - With the approved rule alone (3 m/s, no waiver) it passes 187, and under the earlier gates alone 181.
  - Option 1 gains rows 8, 10, 22, 24, 38, 66 and 209 over the earlier gates and loses none. Over the approved rule
    it gains only row 209, through the waiver: the wider speed limit gained no row here.
  - Charged 182.9 s and 412,001 decisions; the canary matched. **308.3 s of study time are left.**
- **By case** (passed of 15; held-out-5 in brackets, as graded then):
  - Pasadena northbound merge, 8 of 16 cars: **9** (10)
  - Adams southbound passing, 4 of 16 cars: **9** (7)
  - I-110 merge: **11** (9)
  - Pasadena northbound focused merge: **13** (11)
  - 2-lane ramp, 120 m: **14** (13)
  - 4-lane ramp, 180 m: **14** (14)
  - 2-lane ramp, 180 m: **14** (15)
  - Adams southbound merge, 8 of 16 cars: **14** (15)
  - the other six cases: 15 (15)
- **Adams passing, 6 rows** (the passing gate). None is out of reach under the exact check; row 209 was, and its
  waiver is the one row option 1 added.
  - **Rows 13 and 55:** under the optimistic bound, a pass was possible only 0.5 s and 0.15 s before the leader leaves.
  - **Row 111:** a car follows the leader for 17 s, and the environment's lane-change check never permits the left
    change.
  - **Rows 139 and 153:** the left change is permitted for only 1.6 s of 9 s and 2.1 s of 20 s behind the leader. The
    car doesn't take it.
  - **Row 195:** no car gets behind the leader (a pass was possible under the bound up to 5.8 s before it leaves).
- **A neighbouring car brakes harder than −3 m/s² while ours stays in band, 4 rows:** 50 (Pasadena), 51 (Adams
  merge), and 91 and 118 (ramps). Whether ours caused the braking isn't checked here.
- **The speed band, 9 rows:** Pasadena 7 (rows 92, 106, 134, 136, 162, 176 and 178), I-110 row 154 and ramp row 4.
  - In 6 of the 7 Pasadena rows most misses come while the gap plan's slot is behind the rear car. The queued-rear
    rule covers only a slot between two cars.
  - In row 136 (0.54 in band) most misses come while the plan's rear is a queued ramp car but our car moves above
    5 m/s (8.0 m/s at its slowest).
- **Both the band and a neighbour's braking, 3 rows:** I-110 rows 42, 98 and 112.
- **Events:** 6 cut-ins (rows 14, 38, 64, 65, 126 and 135), and an override episode and a stop on row 42, which fails.
  v11 had all three kinds before (overrides on held-out-4 and the study set), so there is no new kind.
- **What it means:**
  - The goal is still not met, by one row. On this fresh set the two fixes gained 1 row (the waiver), and the
    approved rule gained 6.
  - The misses left are spread out: 6 Adams passing rows (at most 3 within the driver's reach), 7 with a
    neighbour braking hard, and 9 in the band.
- Evidence: `documentation/evidence/v16-benchmark/held-out-6/`.

### The seventh check: held-out-7, with expert v12 (210 rows)

- **Asked (decision v16-8):** option 1 (a passing fix, then one fresh set; about 300 s more), option 2 (stop) or
  option 3 (another fresh set with v11 unchanged). Answer: "just do what you think". It arrived at the end of the goal's
  automatic reminder, together with a request to stop the notifications. Claude chose option 1, its recommendation,
  with the 300 s raise quoted with it (`STUDY_RAISE_S` from 800 s to 1,100 s).
- **Why (v11's recorded traces, uncharged):** on an Adams passing row a controlled car must get 10 m past the slow
  leader (10 m/s in lane 0) before the leader leaves the road. The failing rows fall into four groups:
  - **early windows not taken** (held-out-6 row 153, held-out-5 row 97): the lane-change check allows the left lane in
    the first 0.1–6 s, but v11 asks only within 100 m of the leader. Its rear-car test (braking at most 1.5 m/s²)
    leaves out that car's free-road acceleration, so it is cautious, and it refuses;
  - **late changes** (held-out-6 row 139, held-out-4 row 27): the car changes 44–47 m behind the leader at 15–16 m/s,
    follows it during the change with v3's spacing (1.8 s, 4 m), slows to about 13 m/s and misses by about a second;
  - **a dense left lane** (study rows 167 and 335, held-out-5 181, held-out-6 111 and 195, held-out-4 167,
    development-c 27 and 41): the left-lane car of the car's own starting row runs alongside or 2–33 m behind, so
    the lane-change check never allows the change;
  - **out of reach or nearly so** (held-out-6 13 and 55, held-out-5 27, 125 and 195, study 419).
  - The study set's failing Adams rows are all in the last two groups, so the study set could show regressions but
    not gains.
- **Expert v12** (`traffic/v16_rule_expert_v12.py`): v11 plus two changes, on passing tasks only (the Adams passing
  rows and the v05 road's passing rows):
  1. **An early passing change.** When v11 keeps the lane, the car is in the slow leader's lane behind the pass point
     and could still reach it before the leader leaves (at the 26.8 m/s cap), it takes the left lane as soon as the
     lane-change check allows it and v3's rear-car test passes at 2.5 m/s² instead of 1.5. It reads the leader's
     position from the simulation, as the pass count does, beyond the 120 m the car's context sees (the expert is
     privileged, as with v3's projections).
  2. **Merge spacing during a lane change on a passing task:** while any change runs there, IDM behind every leader
     uses 1.2 s and 3.0 m (v10's merge spacing); the following-bound margin stays v3's 1.0 m/s.
  - On every other task v12 returns v11's request, lane and record unchanged. Study row 10 (a Pasadena merge)
    reproduced v11's report and trace hashes exactly (uncharged). So the development rows were not re-run; this
    replaces option 1's "check the other cases on development rows".
  - Uncharged on study row 363 (Adams): agent_2 took the left lane at 0.1 s (its rear-car test read −1.81 m/s²,
    which 1.5 would have refused) and passed, with no cut-ins.
- **Study check (study-02):** v12 on the study set's 60 passing rows (30 Adams, 30 on the v05 road), charged 39.3 s.
  - **52 of 60; v11 passed 51** of the same rows in study-01.
  - Adams 23 of 30, the same 7 failures as v11; one more car passes on row 83 (36 passes against 35).
  - v05 road 29 of 30: rows 142 and 324 gained, row 198 lost, all three on request jerk. In each, the environment's
    drive ceiling drops in one decision 59–77 s into the row (a background car ahead brakes or cuts in), and the
    request follows it. No lane change or merge spacing is active then, and v11 fails the same way, so row 198 is that
    failure landing on a different row after the paths diverged.
  - One override episode (row 198; a kind v11 had) and no cut-ins. Minimum headway 1.67 s and minimum time to
    collision 6.5 s over the 60 rows (v11 1.58 s and 6.8 s).
- **Set:** `v16-held-out-7`, the same 14 cases at 15 seeds never used before (6962001–6962015), 210 rows, run once in
  phase `v16-10` (460,000 decisions and 400 s, from the study's time after the raise), graded as held-out-6 is.
- **Result:** expert v12 passes **189 of 210 (90.0%, 95% interval 85.2–93.4%)**; 189 were needed, so the goal is
  **met, at the bar**, with no row to spare.
  - With the approved rule alone (3 m/s, no waiver) it passes 185, and under the earlier gates alone 180. Over the
    approved rule, option 1's grading gains rows 92 and 122 (the 5 m/s limit) and 97 and 209 (the waiver: no car
    could have passed). It loses none.
  - Charged 177.1 s and 407,658 decisions; the canary matched. **391.8 s of study time are left.**
- **By case** (passed of 15; held-out-6 with v11 in brackets):
  - I-110 merge: **9** (11)
  - Pasadena northbound merge, 8 of 16 cars: **10** (9)
  - Adams southbound passing, 4 of 16 cars: **10** (9), 2 of them through the waiver
  - Adams southbound merge, 8 of 16 cars: **13** (14)
  - 2-lane ramp, 120 m: **14** (14)
  - Pasadena northbound focused merge: **14** (13)
  - Adams southbound focused merge: **14** (15)
  - the other seven cases: **15** each (held-out-6: 14 on both 180 m ramps, 15 on the rest)
- **Adams passing, 5 rows fail** (the passing gate):
  - **Rows 69, 153 and 181:** the one car in the leader's lane that could reach the pass point has a left-lane car so
    close from the start that v3's rear-car test refuses even at 2.5 m/s² (it reads −6 m/s² or far below). Later a
    car ahead in the left lane, and then the environment's lane-change check, refuse. On rows 153 and 181 the car
    changed late (11.7 s at 15.0 m/s, 13.2 s at 13.9 m/s) and still missed; on row 69 it never changed.
  - **Rows 111 and 167:** by v12's estimate no car in the leader's lane could reach the pass point before the leader
    leaves, even at the cap. The waiver's check, from each car's first record, found a car that could, so both
    rows count as failures.
  - Rows 97 and 209 had no pass either, but no car could have passed, and the waiver applies.
- **Where v12's changes acted** (its merge spacing runs during every lane change on a passing task):
  - The early change fired on 4 rows, all of which pass: Adams rows 13 and 41 and v05 rows 16 and 142, each at 0.1 s.
  - v11's own passing changes ran on Adams rows 27, 41, 139 and 195, which pass, and 111, 153 and 181, which fail.
  - Whether either change decided a row isn't known: that needs v11 re-run on these rows, which the held-out rule
    forbids. v11 scored 188 on held-out-6 under the same grading, so a one-row difference is within the spread
    between sets.
- **The other 16 failures** (v12 drives these cases exactly as v11):
  - **The speed band, 11 rows:** Pasadena 6 (rows 8, 10, 36, 50, 120 and 162), I-110 2 (42 and 70), and Adams merges 3
    (51, 93 and 95). Rows 10 and 50 also fail the per-car comfort gate.
    - On the 9 Pasadena and Adams rows, every failing car misses before the stop line, always too slow. After the
      line, 9 of the 10 cars match on every sample. Decision v16-16 keeps grading the approach; see
      [the approach review](evidence/v16-benchmark/held-out-7/approach-review.md).
  - **A neighbouring car brakes harder than −3 m/s² while ours stays in band, 5 rows:** I-110 rows 0, 28, 56 and 154,
    and ramp row 116. Row 28 also fails the stable-merge check.
- **Events:** 5 cut-ins (rows 22, 37, 93 and 112, twice on 112). Rows 22, 37 and 112 pass, and 93 fails on the band.
  v11 had cut-ins before, so there is no new kind. There were no override episodes or stops.
- **What it means:**
  - The goal as recorded is met: a rule driver passed at least 90% of a fresh 210-row set, run once, with no new event
    kind. It was met at the bar, on the seventh fresh check, under the user's option-1 grading.
  - The 95% interval (85.2–93.4%) still includes rates below 90%. The four 210-row checks scored 186, 184, 188 and
    189 under the gates each ran with (v11 three times, then v12), so the true rate looks close to 90% rather than
    clearly above it.
- Evidence: `documentation/evidence/v16-benchmark/held-out-7/` and `documentation/evidence/v16-benchmark/study-02/`.
- **Video of five runs** (November 29; kinematic SUMO replays on the LA model, not physics; outside Git):
  - **Asked:** "make a 3d viz of 5 simultaneuous runs."
  - **Rows:** 8, 9, 10, 11 and 13: seed 6962001, the set's first, on five of the six LA-model cases, with the dense
    following case left out. That rule picks rows without looking at results: 9, 11 and 13 pass, and 8 and 10 fail.
  - **How:** each row was re-run for the video only, with every car's pose recorded. Each reproduced its benchmark
    trace exactly, so the results above stand. The five were rendered one at a time on the LA model and are played
    together on one clock, with the followed cars' speeds below
    (`outputs/highway-merge-v16/video-02/grid/five-runs-3d.mp4`). The renderer takes at most 300 frames, so rows 8
    to 11 were rendered in two parts that overlap by 1 s; the cameras agree within 0.09 m where the parts join.
  - **Movement** (speed traces and frames):
    - Every ramp car drops below 10 mph for 10–16 s before it merges. In rows 8, 9 and 10 nothing is ahead of it on
      the ramp: v12 holds it at 3–9 mph. In row 11 it queues behind a SUMO ramp car stopped at the yield line.
    - They merge at 20–27 mph, 20.9–27.8 s in. The nearest traffic within 80 m is doing 41–51 mph (row 9 has none
      that close). They reach 52–60 mph 8–13 s later. Rows 9 and 11 pass with this crawl.
    - In row 13 the followed car moves left at once (v12's early change) and speeds up from 45 to 60 mph. It passes
      the 22 mph slow car at 13.2 s, after two other v12 cars pass it at 9.9 and 11.5 s.
  - **Why the ramp cars wait** (asked "why do some of them seen to pause before merging even if theres no other
    cars?", then "how can thi sbe fixed"; offline, from these re-runs' records; post hoc, and held-out-7 is spent,
    so nothing is tuned on it):
    - **Who they wait for:** four SUMO cars in the right lane (main_11, main_8, main_5 and main_2), 120–370 m back
      when the wait starts, so off camera. They pass the yield line 2.4–5.0 s apart at 42–51 mph. All four are
      SUMO's, so our own cars can't open a gap here.
    - **Best case under v3's gap test** (the functions of `experiments/v15_stream_gaps.py` on the recorded stream:
      the earliest crossing each gap allows, at the highest speed the car could have at the line then, from its
      first decision at 26 mph, 85–102 m from the line, and no sooner than 1.5 s after the ramp car ahead; open
      loop, an upper bound):
      - **Rows 8 and 9: the wait is forced.** No gap passes before the last of the four goes by (best 18.1 and
        17.2 s; they crossed at 17.8 and 17.0 s). Even running up at once and crossing ahead of main_11 at 5.5 s
        and 44 mph, main_11 would brake 2.6 and 7.0 m/s² by its own IDM, against the rule's 2.0. v12 first
        committed to that gap on a constant-speed forecast while main_11 was speeding up, held 26 mph, and
        dropped it at 1.5 and 0.4 s.
      - **Row 10: a driver miss, the commit flip.** The gap ahead of main_8 passes at 8.1 s at up to 41 mph; the
        car crossed at 19.9 s. v12 committed to it at 1.7 s while braking at 2.8 m/s² toward a crawl. Under the
        3 m/s³ jerk limit the braking took about a second to end, the car slowed to 16 mph, the follower's
        predicted braking neared 3 m/s², and v12 dropped the commit at 2.5 s.
      - **Row 11: SUMO's ramp car.** ramp_0 stops at the yield line from about 12 to 18.5 s, waiting for the same
        four cars. Ours queues behind it and crosses at 22.9 s, at most 2–3 s later than it could have.
    - **Fixes (none made):**
      - **The road:** an acceleration lane on the LA ramps (decision v16-2 option B), the only fix for rows like
        8 and 9. It changes the 3D model, which is your call; that it removes the waits is an expectation, not
        tested.
      - **The driver:** plan the run-up from the car's current braking, and keep rolling rather than braking to a
        crawl while a gap is seconds away (row 10's kind). A similar "go now" draft was dropped after
        held-out-2, so this needs a SUMO check on study rows, then a fresh set.
      - **Not recommended:** accepting harder braking from the freeway car (row 8 at 2.6 m/s²; SUMO's cars don't
        react until the ramp car crosses), or changing SUMO's traffic (a benchmark change).

### The driver fix: expert v13 (built and checked on study rows)

- **Asked:** "how can thi sbe fixed", answered "Driver fix first" (November 29). Held-out-7 is spent, so v13 is
  built and checked on study rows only.
- **What v13 changes** (`traffic/v16_rule_expert_v13.py`, `rule:expert-v13`; at a yield entry only, the rest is v12's):
  - **A timed approach as a way to wait.** When v3's steady hold crosses too slowly for the car behind a gap, v12
    passes the gap up and waits for a later one. v13 also tries a timed approach: brake at 2.0 m/s² to a turn speed,
    crawl at 0.5 m/s only if the wait needs it, then run up at 1.5 m/s² to cross the line just as the gap allows. Of
    these it takes the latest turn, which crosses fastest. The run-up stops at the following bound behind the car
    ahead of the gap and behind the car ahead on the ramp (less the 1.0 m/s margin), and there's no approach while
    that ramp car hasn't crossed the line.
  - **Driving it.** Each phase starts half a jerk-limited ramp early. While the car is on an approach, the approach
    comes first for its gap, ahead of the steady hold. Once started, a run-up keeps its gap while the car behind would
    brake at most 3.0 m/s², as v3's commits do, and carries on through the commit.
  - **Checked offline:** the approach crosses on time (2,684 cases against a 1 ms integration, worst difference 3.5e-9)
    and never slower than v3's crawl claims under the same cap (2,327 cases). 238 tests pass.
- **Code checks** (uncharged and outside the ledger, as announced in the master; study rows 302, 303, 400 and 403; one
  worker at below-normal priority; 36.6, 31.2 and 33.9 s; SUMO only, no physics):
  - **First check:** on rows 400 and 403 the approach ran up behind SUMO's ramp car, which was waiting at the yield
    line, and lost its gap (crossing 0.7–0.8 s later than v11). Fixed with the ramp-car cap above.
  - **Second check:** on row 303 the steady hold took over 1.5 s into an approach. When the gap disappeared at 5.7 s,
    the car was 6.7 m from the line at 8.4 mph, and it crept below 0.1 m/s at the line, which counts as a stop. v11,
    10.6 m out when it lost the same gap, crawled at about 0.5 m/s. Fixed: the approach the car is on comes first.
  - **Third check, with both fixes**, graded as the benchmark grades: agent_0, the first ramp car, is shown; the
    gradings are v15's rules / the approved rule / option 1.

    | Row | Case | agent_0 crosses (v13 / v11) | Below 10 mph before the line | v13 passes | v11 passes |
    |---|---|---|---|---|---|
    | 302 | Pasadena, 8 of 16 | 8.6 s / 9.1 s | 4.1 s / 4.5 s | no / no / no | no / no / no |
    | 303 | Adams, 8 of 16 | 7.6 s / 15.6 s | 3.2 s / 12.2 s | no / no / yes | yes / yes / yes |
    | 400 | Pasadena, 8 of 16 | 23.2 s, the same | 9.8 s, the same | yes / yes / yes | yes / yes / yes |
    | 403 | Adams, focused | 21.9 s, the same | 9.1 s, the same | yes / yes / yes | yes / yes / yes |

    - Rows 400 and 403 reproduce v11's hashes. Row 302 fails the speed band for both drivers; v13's speed match is
      the higher under each grading (agent_0: 0.71, 0.83 and 0.85 against 0.67, 0.78 and 0.82).
    - In row 303 agent_4 also crosses sooner (16.5 s, not 20.8 s), and no car stops.
  - **What row 303 shows about the gate:** v13's agent_0 is graded on its last 2.9 s before the line (4.7–7.6 s),
    because the graded window starts 8 s before its merge completes (12.7 s). There the car is at 2.5–5.2 m/s, while
    the follow reference, which kept rising through the wait, is at 9.0–12.8 m/s; all 30 missed samples are there.
    v11 crossed at 0.7 m/s and completed its merge 7.9 s later, so its window starts 0.1 s before the line and its
    12.2 s crawl falls outside it. The study set is graded with v15's rules alone, so a study check can count v13's
    sooner crossings as failures. Changing the gate is your call; no change is proposed here.
- **The study check (step study-03; decision v16-10, "Yes, raise it", November 29):**
  - **What ran:** 60 rows, 14k + c for k = 0–14 and the four LA merge cases c = 8–11, run once (47.2 s and 79,641
    decisions charged; SUMO only, no physics). It is compared with v11's study-01 runs of the same rows.

    | Grading | v13 | v11 | v13 gains | v13 loses |
    |---|---|---|---|---|
    | v15's rules (the study set's grading) | **53 of 60** | 52 | row 106 | none |
    | The approved rule | 59 | 58 | row 106 | none |
    | Option 1 | 59 | 58 | row 106 | none |
    | Recorded gates | 52 | 52 | row 106 | row 191 |

  - **What changed:** 55 of the 60 episodes are identical to v11's (the same report and trace hashes). Both drivers
    have 3 stops, the same ones (rows 120, 121 and 122). Across the 68 ramp cars, the time below 10 mph before the line
    is 688.3 s against v11's 701.9 s; 13.2 s of that 13.6 s gap is row 191's car. Each driver has 21 commit flips.
  - **The approach rarely engaged:** it started on 6 of the 68 ramp cars, and each one ended within its braking phase
    (0.2–2.2 s; 4.2 s in all). No car reached the crawl or the run-up. In row 190, the longest, the car braked toward
    an approach for the gap ahead of a freeway car from 0.9 s. By 3.2 s that gap had failed v3's gap test, and the car
    crawled as v11's did. Rows 78, 79 and 190 cross 0.1 s later than v11.
  - **Row 191 (Adams, 8 of 16), the one merge that changes materially:** v11's first ramp car gave its gap up at 2.9 s
    and crawled until 17.1 s (13.2 s below 10 mph). v13's kept the same run-up 0.7 s longer, at about 13 mph,
    committed at 4.0 s and crossed at 5.2 s without dropping below 10 mph. The freeway car behind braked at most
    0.65 m/s² (the rule allowed for up to 2.3). No approach ran. Worked out from the code (the decision itself isn't
    logged): the approach v13 offers as a way to wait let v3's gap check, which v7's plan defers to, accept that gap,
    so v7's steady run-up stayed in use. The row passes all three gradings, but fails the recorded merge gate, which
    v11 passes.
  - **Row 106 (Pasadena, 8 of 16), the row gained, at the gate's edge:** both cars brake to a 2.5 mph crawl by 3.5 s
    and wait there until 9 s. v13 braked a little more gently for 0.3 s and is about 0.5 mph slower after the wait.
    That lifts its speed match to 0.94 from 0.80: a change in the grade, not a different merge.
  - **What it shows:**
    - On these rows v13's approach never carried a car through a gap, and 55 of the 60 episodes are unchanged.
    - The commit flips, row 10's kind in the five-run video, stay at 21 each.
    - By design v13 can't help rows 8 and 9's kind (the stream leaves no sooner gap) or row 11's (SUMO's ramp car
      ahead).
    - The 7 rows failing v15's rules are Pasadena rows with identical episodes for both drivers (speed match
      0.80–0.87).
    - The road change (an acceleration lane, decision v16-2 option B) is still the untested alternative.
    - The I-110 merge rows (c = 0) weren't run: their 36 ramp cars spent no time below 10 mph in study-01, so v13 is
      untested there.

## Budget

- **Left:** 344.6 s of study time after study-03 (391.8 s after held-out-7, with the 300 s raise chosen under
  decision v16-8; 1,414.8 s when this plan was written). Phase v16-7, the study set's, has 36,662 of its 1,000,000
  decisions and 264.9 s of its 700 s left (decision v16-10 raised its decision cap).
- **Rough total for Phases 1–5:**

  | Item | Cost |
  |---|---|
  | Option B's re-run | 238 s |
  | Phase 2, two drivers | about 210 s |
  | Phase 4's rule | 400 s |
  | A held-out check | about 110 s |
  | Phase 3, if needed | up to 1,690 s |

- **So a raise is likely needed** if Phase 3 runs. That's your decision (v16-5). After Phase 0
  (uncharged), Phases 1, 2, 4 and 5 come to about 720 s with option A or 958 s with
  option B, inside what is left. See [Phase 0 results](#phase-0-results).

## Decisions for you

- **v16-1, Phase 0:** done ("Yes, run Phase 0", November 28). Results are in
  [Phase 0 results](#phase-0-results).
- **v16-2, the road:**
  - **Option A:** keep the model's roads.
  - **Option B:** add an acceleration lane to the LA ramps in both SUMO and the 3D model.
  - If you're willing to change the model, B is the change most likely to fix the slow merges: the
    merge-speed method is already built for it. Otherwise A, and the waits on the short ramps stay.
  - You can decide now or after Phase 0d.
  - **Option B planned** ("Yes, plan it"): [the acceleration-lane plan](highway-merge-accel-lane-plan.md). It tests
    the lane in SUMO before any change to the model. A new lane-graph reading there: northbound has about 245 m of
    room, not the 284 m Phase 0d found, because a connector runs alongside from about 240 m past the merge point.
    Its steps wait on decisions v16-11 to v16-14.
  - **Offline steps done** ("Yes, start A0–A2", November 30): the decks allow 166.1 m of full-width lane northbound
    and 145.7 m southbound, and the SUMO networks are built and checked. In A2's code check, v11 drives the new lane
    late and slowly. It passed 5 of 10 rows against 9 on today's roads (v15's rules), and the merge grade measures it
    against the same plan that slows it.
  - **A fair test, then stopped:** decision v16-15 made the test fair (A2b: a lane mode for the driver, the same
    start points and a drafted grade). The lane still didn't help: expert v14 passed 4 of 10 rows under v15's rules
    and 1 under the drafted grade. Decision v16-12 was answered "Stop the lane track" (December 1, 2026), so today's
    roads stay.
- **v16-3, gap-opening:** as a rule first, then imitated (recommended), or learned directly.
- **v16-4, movement checks:** keep them as reported checks, or make them gates once Phase 0c shows
  that expert v3 can meet them where the road allows.
- **v16-5, budget:** a raise for Phases 1–5, sized after Phase 0.
- **v16-6, the car's physics settings:** keep them provisional (as now), or measure them.
- **v16-7, after held-out-5 (the 90% goal):** answered "Option 1: widen, run" (November 28). Held-out-6 gave 188 of
  210, one short; see [The sixth check](#the-sixth-check-held-out-6-with-decision-v16-7-option-1-210-rows). As asked:
  v11's driving hasn't changed since held-out-3. Most of what's left is what the gates count, and a driver change has
  about 1% of room.
  - **Option 1 (recommended, chosen):** two more grading fixes, then one fresh 210-row set (held-out-6, about 190 s of the
    491.1 s left), run once:
    - the queued-rear rule up to 5 m/s instead of 3 (no passing row on any recorded step would fail);
    - Adams passing: don't fail a row where no car could get past the slow leader even at the speed cap
      (`experiments/v16_adams_reach.py`: held-out-5 rows 13, 69 and 153; 6 of the 11 earlier fresh failures; no
      passing row on any step).
    - Applied after the fact, the two would give held-out-5 190 and the 924 never-tuned rows 861 (93.2%). That's post
      hoc, so it doesn't count; only held-out-6 would.
  - **Option 2:** keep today's gates and stop. v11 stands at 186 and 184 of 210 on the two large fresh sets.
- **v16-8, after held-out-6 (the 90% goal, one row short):** answered "just do what you think" (November 28), with a
  request to stop the notifications. Claude chose option 1 and its 300 s raise. Held-out-7 gave 189 of 210, the 189
  needed; see [The seventh check](#the-seventh-check-held-out-7-with-expert-v12-210-rows). One change from the option
  as written: the other cases weren't checked on development rows, because v12 drives them exactly as v11 (study row
  10 reproduced v11's hashes). About 216 s of the raise was used (study-02 39.3 s, held-out-7 177.1 s). As asked:
  v11 stands at 186, 184 and 188 of 210 on the three large fresh sets. 308.3 s of study time are left. The runner
  reserves 340.5 s for a 210-row set, from expert v3's old rate, though the three 210-row runs charged 182–192 s. So
  another fresh set needs a raise, or that reserve sized from the measured runs. Either is your call.
  - **Option 1 (recommended, chosen): a passing fix, then one fresh set.** The clearest driver-side misses are the Adams
    passing rows where a car follows the slow leader but doesn't take a short left-change window (held-out-6 rows 139
    and 153), or never closes on it (row 195). Tune that on the study set's 30 Adams passing rows, check the other
    cases on development rows, then run one fresh 210-row set once. Expect about 1–3 rows per 210; about 300 s more
    study time.
  - **Option 2: stop here.** The goal as recorded is not met. v11 passes 1,032 of the 1,134 never-tuned rows (91.0%)
    with the approved rule.
  - **Option 3: one more fresh set with v11 unchanged.** At v11's fresh rate (about 89–90%), it passes about half
    the time: another draw, not an improvement.
- **v16-9, after held-out-7 (the 90% goal, met at the bar):** Claude's call, under "just do what you think": stop the
  benchmark here. A confirmation set isn't needed for the goal as recorded, and at the rate the two sets graded with
  option 1 show (377 of 420, 89.8%) it would reach 189 only about half the time. If you want one anyway, a fresh
  210-row set fits in the 391.8 s left without a raise. Nothing more is planned without you.
- **v16-10, expert v13's study check:** answered "Yes, raise it" (November 29). Phase v16-7's decision cap rose by
  100,000, from 900,000 to 1,000,000, and study-03 ran once (47.2 s and 79,641 decisions charged; study time wasn't
  raised). v13 passed 53 of 60 to v11's 52; see
  [The driver fix](#the-driver-fix-expert-v13-built-and-checked-on-study-rows).
  - **Yes (recommended, chosen):** the only way to measure v13. The four code-check rows show what it does, not how
    often.
  - **Not now:** v13 stays built and unmeasured, and nothing runs.
- **v16-11 to v16-15, the acceleration lane:** in
  [the acceleration-lane plan](highway-merge-accel-lane-plan.md#decisions-for-you).
  - **v16-11 answered "Yes, start A0–A2"** (November 30). Nothing was charged.
    - **A0** fixed the lanes from the model's decks: 166.1 m full width northbound and 145.7 m southbound.
    - **A1** built and checked the SUMO networks, six new case ids and the row set `v16-study-accel`.
    - **A2 ran v11 on 10 rows of the new roads.** It takes the lane-change path but merges late and slowly: a median
      3.3 m/s, 11–89 m before the lane's end. It passed 5 of 10 rows against 9 on today's roads (v15's rules), with 7
      cut-ins.
    - **The cause** is the environment's merge-speed plan, which v11 follows and the merge grade measures against. On
      the lane it mostly plans to fall in behind the next car.
    - **A1 missed a start-point difference:** in 11 of A3's 60 rows, some mainline cars start 15–62 m from their start
      on today's roads.
    - See [the results](highway-merge-accel-lane-plan.md#results).
  - **v16-15 answered "Yes, make it fair"** (November 30). A2b was uncharged. It built:
    - expert v14 (v11 plus a lane mode), which drives today's roads exactly as v11;
    - the same start points for every car;
    - a drafted grade rule for lane merges.
  - **The result:** on the new roads v14 passed 4 of 10 rows under v15's rules and 1 under the drafted rule, against
    9 on today's roads. The environment's lane-change gap acceptance binds. See
    [the A2b evidence](evidence/v16-accel-lane/a2b-code-check.md).
  - **v16-12 answered "Stop the lane track"** (December 1, 2026). A3 to A5 don't run, and v16-13 and v16-14 fall
    away.
- **v16-16, how the gate grades the approach at a yield entry:** answered "Keep it as is" (December 1, 2026).
  - **Why it was asked:** the hive-mind track found that most of its speed-match failures at a yield entry are
    misses on the approach, before the car commits, and asked this session to review that grading (its decision
    H-21).
  - **On held-out-7, offline:** the 9 yield-entry rows that fail on the speed band have 10 failing cars.
    - Every one misses before the stop line, always too slow.
    - In none of the 310 missed samples was v12 yielding to the car the gap plan would merge in front of. In 249 it
      was heading for the plan's own gap, slower.
    - With nothing before the line graded, v12 would pass 196 of 210. That's a what-if, not a result.
  - **Kept:** the approach stays graded and nothing is regraded, so 189 of 210 stands.
    - Grading from the driver's commit would read the driver's own state, which a late commit could dodge.
    - Grading from the stop line can't see crawling.
  - **Not built:** a new environment-only measure of what the approach costs.
  - See [the approach review](evidence/v16-benchmark/held-out-7/approach-review.md).

**Separate from v16, each needing your approval:**
- merging the v15 branch to main;
- sending the portfolio session a caveat on the slow merges. Its cause would be named as the
  yield-line ramps and the gap rule, not the merge logic.
