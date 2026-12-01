# Plan: an acceleration lane on the LA ramps

**What this is:** the plan for decision v16-2's option B in
[plan v16](highway-merge-training-plan-v16.md#decisions-for-you): an acceleration lane on the two LA on-ramps, in
SUMO's networks and in the 3D model. Asked with "Yes, plan it"; written November 30, 2026.

**Status: stopped.** Decision v16-12 was answered "Stop the lane track" (December 1, 2026), after A2b made the test
fair. A0 to A2b are done, and nothing was charged ([Results](#results)):
- **A0 and A1:** the lane's lengths are fixed from the model's decks, and SUMO networks with the lane are built and
  checked.
- **A2:** v11 on 10 rows of the new roads. It drives the lane but merges late and slowly, and passes 5 of the 10 rows
  against 9 on today's roads (v15's rules).
- **A2b:** a driver that uses the lane (expert v14), the same start points for every car, and a drafted grade for
  lane merges. With all three the lane still doesn't help: v14 passes 4 of the 10 rows under v15's rules and 1 under
  the drafted grade. The environment's lane-change gap acceptance is the binding limit.
- **Not run:** A3 to A5. Today's roads stay. The new networks, case ids, row sets, v14 and the drafted grade stay
  built and unused.

No existing network, model file or recorded result changed.

## Why

- **The waits come from the road.** On the five short LA ramps the car starts 42–50 m from a yield line at about
  29 mph, and the gaps in the traffic need 40–69 mph at the line (plan v16, Phase 0). The model has no acceleration
  lane, so neither do SUMO's networks (round 19).
- **The driver fix didn't move them.** Expert v13's study check (study-03) left 55 of 60 episodes identical to v11's,
  with the same 3 stops. Its approach never got past braking.
- **The one comparison isn't clean.** Round 18 (an invented 250 m lane) and round 19 (the model's roads) validated
  the same policy on the same 14 cases: a pooled merge-speed match of 0.567 against 0.381. The speed limits changed
  too, from 60 and 30 mph to 65 and 45 mph.
- **So the plan tests the lane alone, in SUMO, before any change to the 3D model.** If SUMO shows no gain, the model
  is never touched.

## What's known

**Sources:** Phase 0d (`documentation/evidence/v16-phase0/report.md`), and new read-only readings of the model's lane
graph (`highway_usd/la_10_110/lanegraph.json`) on November 30. The readings use lane centrelines only; the decks,
barriers and bridge structure weren't read.

| | Northbound, Pasadena | Southbound, Adams |
|---|---|---|
| Benchmark cases | 8, 10, 12 | 9, 11, 13 |
| Ramp lane in the lane graph | 375.8 m | 231.6 m |
| How the ramp joins the right lane | over its last ~25 m: 5.4 m out at 25 m, 2.9 m at 10 m | over its last ~50 m: 5.4 m out at 50 m, 2.5 m at 25 m |
| Where the ramp is one lane width (3.66 m) out | about 14 m before today's merge point | about 35 m before |
| Height at the merge point | 4.6 m; grade by +100 m; climbing again from +250 m | 5.6 m; grade by +150 m; climbing again from +250 m |
| Next roadway (Phase 0d) | +364.0 m, where a two-lane connector joins | +427.4 m, the model's edge |
| Lanes to the right | the connector (way 27767404) from about +190 m: 8.2 m right of the right lane, at the same height, from +240 m to +320 m; 5.1 m by +350 m | 11–13.6 m right and up to 1.6 m lower to +220 m; then way 148356766, 8.5–10.8 m right and 1.6–5.7 m lower, to +420 m |
| Shoulder (Phase 0d) | barrier face 4.23 m and deck edge 4.83 m right of the right lane's centre | the same |

(+N m is the distance past today's merge point, along the right lane.)

**What follows:**
- **A 3.66 m lane beside the right lane reaches 5.49 m:** 1.26 m past the barrier and 0.66 m past the deck (Phase 0d).
  So the deck, barrier and paint change on both ramps. The bridge structure may change too: both merge points are
  4.6–5.6 m up.
- **Northbound has less room than Phase 0d found.** From about +240 m, a full-width lane would leave 0.88 m between its
  edge and the connector's lane. So it probably has to end, taper included, by about +230 m: about 245 m in all from
  where the ramp is one lane width out. Phase 0d's "fits" counted only the road's length (364 m). This is from lane
  centres; step A0 checks it against the decks.
- **Southbound has room** for a full-width lane to about +220 m. Past that, the road on the right is lower and
  8.5–10.8 m away, which needs the decks read.
- **The model's generator isn't in the repository.** The model's README names `projects/la_10_110/build_all.py` and
  `tools/*.py`, with an `overrides.json` that changes OSM tags (such as `lanes`) per OSM way.

## The design (proposed)

- **One parallel acceleration lane per LA ramp,** 3.66 m right of the right lane:
  - **Start:** where the model's ramp is one lane width out (about 14 m before today's merge point northbound, 35 m
    southbound). The ramp before that point stays exactly as the model has it.
  - **Length:** full width, then a taper, fixed in A0 from the decks. About 245 m in all northbound (the connector);
    southbound, round 18's 250 m or plan v12's 266 m if the decks allow.
  - **No yield line:** the ramp runs straight into the lane.
- **SUMO:** today's networks (layout v2: the model's lanes and speed limits, 65 and 45 mph, with the vehicles capped
  at 60 mph) plus the lane, which ends at a lane drop.
  - **The road is the only difference,** unlike round 18 against round 19.
  - **The driver:** with no yield entry, it takes v3's lane-change path, where v15's merge-speed rule applies (Phase
    0d). That's an expectation, not tested.
- **The 3D model:** a derived copy, not an edit of the original. An edit layer sits over the unchanged model layers and
  is flattened to a new `.usdc`, with the new lanes in a copy of the lane graph. The original stays byte-exact, so
  every recorded result stays reproducible.

## Steps

| Step | What | Charged | Waits on |
|---|---|---|---|
| A0, measure | Read the decks, barriers, paint and structure along both stretches. Fix the lane and taper lengths, and list every prim the edit would touch | No | v16-11 |
| A1, SUMO networks | A new builder, new networks in a fresh outputs folder, compiled checks, pinned checksums, six new case ids. No traffic | No | v16-11 |
| A2, code check | The driver on a few study rows of the new cases, outside the ledger, as v13's code check was | No | v16-11 |
| A2b, fixes for a fair test (added after A2) | A lane mode for the driver (expert v14), every car's start point as on today's roads, and a drafted grading rule for lane merges; all checked on A2's rows | No (the rule needs your yes before it grades anything) | v16-15 |
| A3, SUMO study check | The driver on the 60 LA-merge study rows on the new roads, run once, against v11's study-01 runs on today's roads | About 47 s and 80,000 decisions | v16-12 |
| A4, the 3D model | Only if A3 shows a gain: the derived model, its checks, one physics drive on each new lane | The physics checks | v16-13 |
| A5, physics and held-out | Matched physics drives, then fresh held-out rows on the new roads, run once | Sized after A3 | v16-14 |

**Details:**
- **A1:**
  - **Builder:** `scripts/build_la_10_110_corridors_accel.py`, from the exact builder
    (`scripts/build_la_10_110_corridors_exact.py`).
  - **Output:** `outputs/highway-flow-rl/v16/la-corridors-accel-01/` (new; outputs stay out of Git). Case ids follow
    today's with "accel" in place of "model", e.g. `v16-val-la-nb-pasadena-accel-merge-8of16-medium`.
  - **Checks:** lane counts and connections; the ramp's link isn't a yield link; the through lanes stay within 0.25 m
    of the model's, as today; tests.
  - **Unchanged:** today's networks (`la-corridors-exact-01`) and their contract.
- **A2:** does the driver take the lane-change path, merge from the lane, and grade as a lane-change merge? A few
  rows, uncharged, like v13's code check on 4 study rows.
- **A3:**
  - **Rows:** 14k + c for k = 0–14 and c = 8–11, the same 60 rows as study-01 and study-03.
  - **Driver: v11.** Its study-01 runs are the same rows on today's roads, so the road is the only difference. v12
    changes only passing tasks, and v13 only yield entries, which the new roads don't have.
  - **After A2:** the driver would be A2b's v14, which has to drive today's roads exactly as v11 does, so that v11's
    study-01 runs stay the baseline. Every car would start where it does on today's roads.
  - **Read:** passes under all three gradings, stops, time below 10 mph before the merge, merge speed, and any car
    stopped at the lane's end.
- **A4:**
  - **The edits:** a deck strip; the right barrier moved out; edge and lane paint with the taper; the structure, where
    the stretch is on a bridge; colliders and semantic labels; the new lanes in the USD lane graph and in
    `lanegraph.json`, with their successors and neighbours.
  - **Its checks:** the model's own build checks aren't in the repository, so A4 writes its own. Successors join
    within 1 cm; a 2.4 m by 4.4 m vehicle envelope swept along each new lane hits no mesh; a rigid body dropped on each
    new lane rests on the deck in Isaac; and one physics drive runs along each lane.
  - **Physics reads the lane graph:** physics drives take the corridor's lanes and heights from it
    (`read_model_surface` in `scripts/render_i110_merge_replay.py`). So the new corridors' manifests point at the
    derived lane graph.
  - **The other route, only if you have the model's generator:** rebuild with `overrides.json`. Its overrides change
    whole OSM ways, so the lane would run the merge way's full length (northbound, 364 m into the connector's
    junction) instead of a chosen length. And the whole model is rebuilt, so every checksum changes.

## Results

### A0, measure (done November 30, read-only)

Evidence: [`documentation/evidence/v16-accel-lane/a0-measure.md`](evidence/v16-accel-lane/a0-measure.md), with the
JSON record beside it.

- **How:** every mesh edge of the model's roads, streets and signs along both stretches, sampled every 0.25 m. At
  each 1 m station, the lane fits where today's barrier already clears it, or where the next geometry within ±6.2 m
  height leaves room for the shoulder and a new barrier.
- **The design:** the model's own shoulder (barrier face 2.40 m past the lane edge, 0.60 m barrier) and a 300 ft
  (91.44 m) taper.

  | | Northbound | Southbound |
  |---|---|---|
  | Lane starts (the ramp one lane width out) | −12.5 m | −35.1 m |
  | Full width ends | +153.6 m: **166.1 m** | +110.6 m: **145.7 m** |
  | With the taper | 257.5 m, to +245 m | 237.1 m, to +202 m |
  | What binds | the connector's deck, level and 5.0 m out at +239–241 m | a 3 m gap at +155–157 m where today's barrier ends and a shared one begins; the next link's deck is 6.66 m out |

- **Southbound, read the other way:** if that gap counts as barrier, the lane could run 11 m further (to +121.6 m).
  The build takes the mesh as it is, and the shorter lane.
- **For A4:** the prims each edit would touch are listed in the evidence. Southbound's first 36.5 m past the merge
  point are a bridge over a street, and both mainlines' light poles stand on the right edge.

### A1, SUMO networks (done November 30, no traffic)

- **Builder:** `scripts/build_la_10_110_corridors_accel.py` (layout v3). It's the exact builder's road (the model's
  lanes and speed limits) with round 18's topology. The ramp is the model's own up to the lane start, and then the
  lane, at the mainline's speed, ends at a lane drop. The ramp joins it on a plain link, with no yield line.
- **Networks:** `outputs/highway-flow-rl/v16/la-corridors-accel-01/` (not tracked), with checksums pinned in
  `traffic/v16_accel_lane.py`:
  - northbound `01623411…`, a 166.1 m lane;
  - southbound `e7ef70be…`, a 145.7 m lane.
- **Compiled checks, all passed:**
  - round 18's layout checks: lane counts, connections, no ramp crossing or foe;
  - a plain ramp link (state M, no visibility);
  - the model's speeds;
  - through lanes within 0.014 m of the model's, the ramp within 0.006 m;
  - the lane 3.650–3.671 m from the right lane;
  - no lane after the drop, and no zero-length lane.
  - The road-grade loader takes all 32 lanes.
- **One fix while building:**
  - Where the road is straight, netconvert gave the plain split n2 a zero-length junction lane. Round 18's
    southbound network had one too, at n4.
  - The road-grade loader (`traffic/road_grade.py`) can't profile such a lane.
  - The two plain splits (n2, n4) now get an explicit 0.32 m-deep junction, the depth netconvert computed at today's
    networks' n2 to n4. Shared code is unchanged.
- **Ramp cars start a little further along:** the compiled ramp lane now ends 14.1 m (NB) and 36.7 m (SB) before
  today's merge point, against 16.0 m and 39.0 m on today's networks. From the same first point, it's 1.84 m and
  1.93 m longer. Ramp cars are placed from its end, so they start that much further along the ramp, as A2's traffic
  shows. (This note first said 1.9 m and 2.3 m; 2.3 m was the end's shift along the mainline.)
- **Mainline cars don't always start where they did** (found in A2): see
  [A2's start-point finding](evidence/v16-accel-lane/a2-code-check.md#a-start-point-difference-a1-missed).
- **Six new case ids:** today's six LA cases with "accel" in place of "model" and v16's prefix, e.g.
  `v16-val-la-nb-pasadena-accel-merge-8of16-medium`. Only the id, network, checksum and road notes change.
- **Row set `v16-study-accel`** (`experiments/v16_pool.py`): the 420 study rows with the six LA cases moved onto the
  new roads. Row 14k + c is the same case and seed as in `v16-study`, so A3's rows keep study-01's numbers. Rows with
  c = 0–7 are unchanged (those roads have no lane). The same seed doesn't always give the same start points, though
  (A2).
- **Tests:** `tests/test_v16_accel_lane.py`, 7 tests, including a rebuild that reproduces both checksums. 265 of the
  268 v16, pool, runner and corridor tests passed while the hive-mind session's training segment was open. With it
  closed, 2 of the other 3 pass. The third (`tests/test_v16_rule_expert_v5.py`, the development-step resolve) fails:
  - `experiments/v16_benchmark.py` counts the hive-mind session's 4,814.2 s against plan v16's study time;
  - so by its count −4,469.6 s are left, against 344.6 s counted as in [Budget](#budget).
  - The benchmark is stopped (v16-9), so nothing runs through it. A3's resolve has to count the adjusted way.

### A2, code check (done November 30, uncharged)

Evidence: [`documentation/evidence/v16-accel-lane/a2-code-check.md`](evidence/v16-accel-lane/a2-code-check.md), with the
JSON record beside it.

- **What ran:** v11 on 10 rows of `v16-study-accel` (rows 8–13 and 22–25), one worker, outside the ledger, between
  the hive-mind session's runs (57.1 s of episodes). Compared with study-01's runs of the same rows on today's roads.
- **It takes the lane-change path, as expected.** Every ramp car left the lane by a lane change into the right lane,
  with no yield-line record, and the merge grade took the change as the merge.
- **It drives the lane badly:**

  | Rows passed | Recorded gate | v15's rules | Approved rule | Option 1 |
  |---|---|---|---|---|
  | New roads | 1 of 10 | 5 of 10 | 5 of 10 | 5 of 10 |
  | Today's roads | 9 of 10 | 9 of 10 | 9 of 10 | 10 of 10 |

  - The 10 ramp cars changed lanes at 0.04–10.4 m/s (median 3.3 m/s), 11–89 m before the lane's end. On today's
    roads, the same cars crossed the yield line at 1.9–17.5 m/s (median 7.9 m/s).
  - New roads: 7 cut-ins, 2 stops and 1 override episode. Today's: none.
  - Time below 10 mph before merging fell from 71.1 s to 39.4 s in all. 4 cars merged sooner, 6 later (by up to
    20.1 s).
- **Why:** v11 drives to the environment's merge-speed plan, the same target the merge grade uses.
  - On the lane, the plan mostly chose to fall in behind the next car coming up the left lane (76% of decisions),
    at per-car medians of 3.4–13.4 m/s, while that lane ran at 12–27 m/s.
  - It accepts a gap at speed only when the gap is about 45 m or more on each side at 25 m/s. Checked offline: with
    30 m gaps it plans 5.0 m/s even for a car already at 25 m/s.
  - The safety test refused the change for 2.2–21.3 s per car. The lane-end brake never fired.
- **SUMO's own ramp cars on the same lanes** merged at a median 6.6 m/s (19 cars, 0–17.2 m/s). In these streams,
  slow merges aren't only v11's.
- **Found on the way:** in 11 of A3's 60 rows, some mainline cars start 15–62 m from their start on today's road.
  The demand counts edge lengths but not junctions, and today's merge junction is longer. A2's 8 merge rows aren't
  among them.
- **So A3 as planned would measure a known loss** with a confound in 11 rows. A fair test of the lane needs three
  changes first (A2b, decision v16-15):
  - a driver that uses the lane;
  - every car starting where it does today;
  - a merge grade that doesn't measure lane merges against the fall-in-behind plan. That one is a gate change, your
    call.

### A2b, a fair test (done November 30, uncharged)

Evidence: [`documentation/evidence/v16-accel-lane/a2b-code-check.md`](evidence/v16-accel-lane/a2b-code-check.md), with
the JSON record beside it. Code: commit `d0f7862`.

- **What was built:**
  - **Expert v14** (`rule:expert-v14`): v11 plus a lane mode. It drives toward the left lane's speed and takes a gap
    the environment's mask and v3's safety test accept. On today's roads it reproduced study-01's v11 runs exactly
    (18 rows, identical traces and reports).
  - **The same start points:** row set `v16-study-accel-b`. Every car starts within 0.010 m of its start on today's
    road (all 180 LA rows of the study seeds, checked offline).
  - **A drafted grading rule,** `lane_merge_traffic`: the speed match measured against the target lane's traffic.
    Not approved; it grades nothing.
- **What ran:** 503.6 s of episodes, one worker, outside the ledger:
  - v14 (two drafts) and v11 on A2's 10 rows with the fair start points;
  - v14 on 18 of today's rows;
  - one variant with a later lane-end brake (not adopted).
- **The lane still doesn't help:**

  | Rows passed, of 10 | Recorded gate | v15's rules | Drafted rule |
  |---|---|---|---|
  | v11, A1's start points (A2) | 1 | 5 | 2 |
  | v11, today's start points | 1 | 4 | 1 |
  | v14 | 1 | 4 | 1 |
  | Today's roads (v11, study-01) | 9 | 9 | 9 |

  - v14 merges at a median 4.6 m/s (v11: 3.5 m/s), with 7 cut-ins and 3 stops before merging.
- **Why:** the environment's lane-change gap acceptance.
  - 33 gaps passed A2's ramp cars on the lane. Matching the speed of the car behind, the mask would accept 9 of
    them, and the mask and v3's safety test together 5.
  - A later lane-end brake changed nothing measurable, and fair start points didn't help v11.
- **Corrected on the way:** the environment's neighbour search has no blind spot behind the lane's start. Its gaps
  equalled v14's own check on every lane decision.
- **Decision v16-12 was answered "Stop the lane track"** (December 1, 2026). A3 to A5 don't run.

## What stays as it is

- **Today's networks, the 3D model and every recorded result,** labelled "the model's roads". The 90% goal (expert
  v12, 189 of 210 on held-out-7) was measured there and stands.
- **Results on the new roads are a separate series,** never pooled with today's.
- **The gates and gradings.** Changing them is your call.
- **If the new roads ever replace today's** for training or the benchmark, these don't carry over (Phase 0d): 30 of
  the 70 development rows, 18 of the 42 held-out rows for each of 3 drivers, the 12 physics drives, and three v15
  evidence sets.

## Risks

- **A lane can swap one stop for another.** On I-110's ending lane (case 0, 368.2 m), v3 runs beside the platoon and
  stops or crawls at the lane's end (Phase 0a). A3 counts lane-end stops. A2 saw it here: v11's ramp cars crawled
  along the new lane and changed lanes at a median 3.3 m/s, and SUMO's own ramp cars at a median 6.6 m/s.
- **A fair test needs a gate change** (A2): today's merge grade measures a lane merge against the same
  fall-in-behind plan that slows v11.
- **Both lanes are short:** A0 gives full widths of 166.1 m northbound and 145.7 m southbound (257.5 m and 237.1 m
  with the taper), against round 18's 250 m and plan v12's 266 m. If they don't change the merges, the 3D model is
  never touched.
- **The 3D edit is hand-made geometry,** without the model's own build checks. A4's checks stand in for them.
- **The car's physics settings are still provisional** (decision v16-6).

## Budget

- **Left:** 344.6 s of study time. Phase v16-7, the study set's, has 36,662 decisions and 264.9 s left.
- **Counting:** the hive-mind session's runs share the ledger on phases of their own (`hivemind-*`). So plan v16's
  time left is its 65,800 s plus the seconds charged to `hivemind-*` phases, less the ledger's total: still 344.6 s.
  A3's resolve has to count it that way.
- **A3:** about 80,000 decisions (study-03 charged 79,641 for the same rows; the new road may change that) and about
  47 s. That's more decisions than phase v16-7 has, so A3 needs a ledger phase of its own or another raise of
  v16-7's cap: decision v16-12.
- **Plan v16's 238 s for option B** (re-running every baseline) is replaced by these steps. A full re-run is needed
  only if the new roads replace today's.
- **A4 and A5:** sized after A3.
- **A0 to A2b charged nothing.** A2's 57.1 s and A2b's 503.6 s of episodes ran outside the ledger, as v13's code
  checks did.
- **A3 to A5 didn't run** (decision v16-12, "Stop the lane track"). Plan v16's 344.6 s are untouched.

## Decisions for you

- **v16-11, start the offline steps (A0–A2)?** Answered "Yes, start A0–A2" (November 30). A0 to A2 are done, with
  nothing charged and no existing network, model file or result changed ([Results](#results)).
  - **Yes (recommended).**
  - **Not now:** the plan stays a plan.
- **v16-15, after A2: make the test fair, or stop?** Answered "Yes, make it fair" (November 30). A2b is done
  ([Results](#results)). It was asked because A2 showed v11 merging late and slowly on the new lane, graded against
  the same plan that slows it, with different start points for some cars in 11 of A3's rows.
  - **Make it fair first (recommended):** A2b, uncharged and outside the ledger:
    - **expert v14:** v11 plus a lane mode. On an acceleration lane it drives toward the left lane's speed and takes
      a gap the safety test accepts. It brakes for the lane's end as v11 does. It must drive today's roads exactly as
      v11, checked on today's rows.
    - **The same start points:** every car starts at its world start point on today's road.
    - **A drafted grading rule for lane merges:** the speed match measured against the target lane's traffic, not
      the fall-in-behind plan. It's checked on A2's rows and comes back to you before it grades anything.
    - **Then:** v16-12 (A3) is asked with all three.
    - **The payoff is uncertain:** SUMO's own ramp cars also merged slowly on these lanes, and the model allows only
      146–166 m of full-width lane.
  - **Stop the lane track:** today's roads stay, and A3 to A5 don't run. The networks, case ids and row set stay built
    and unused.
- **v16-12, the SUMO study check (A3):** answered "Stop the lane track" (December 1, 2026).
  - Asked after A2b, with stopping recommended: with a fair test the lane still didn't help.
  - A3 would have been a ledger phase of up to 100,000 decisions and about 47 s of the 344.6 s left. Nothing was
    charged.
- **v16-13, the 3D model (A4), and v16-14, physics drives and a held-out check on the new roads (A5):** these fall
  away with the stop. The 3D model was never touched.
