# Plan: an acceleration lane on the LA ramps

**What this is:** the plan for decision v16-2's option B in
[plan v16](highway-merge-training-plan-v16.md#decisions-for-you): an acceleration lane on the two LA on-ramps, in
SUMO's networks and in the 3D model. Asked with "Yes, plan it"; written November 30, 2026.

**Status:** a plan only. Nothing is built, run or charged. No network, model file or recorded result changes. Every
step that builds a road, changes the model or spends budget waits on you: decisions v16-11 to v16-14 below.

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
| A3, SUMO study check | v11 on the 60 LA-merge study rows on the new roads, run once, against its study-01 runs on today's roads | About 47 s and 80,000 decisions | v16-12 |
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
  stops or crawls at the lane's end (Phase 0a). A3 counts lane-end stops.
- **Northbound's lane is short:** about 245 m in all, from lane centres. If A0 finds less, northbound gets a shorter
  lane or none.
- **The 3D edit is hand-made geometry,** without the model's own build checks. A4's checks stand in for them.
- **The car's physics settings are still provisional** (decision v16-6).

## Budget

- **Left:** 344.6 s of study time. Phase v16-7, the study set's, has 36,662 decisions and 264.9 s left.
- **A3:** about 80,000 decisions (study-03 charged 79,641 for the same rows; the new road may change that) and about
  47 s. That's more decisions than phase v16-7 has, so A3 needs a ledger phase of its own or another raise of
  v16-7's cap: decision v16-12.
- **Plan v16's 238 s for option B** (re-running every baseline) is replaced by these steps. A full re-run is needed
  only if the new roads replace today's.
- **A4 and A5:** sized after A3.

## Decisions for you

- **v16-11, start the offline steps (A0–A2)?** Nothing is charged, and no existing network, model file or result
  changes. A2 runs SUMO on a few rows outside the ledger, as v13's code check did.
  - **Yes (recommended).**
  - **Not now:** the plan stays a plan.
- **v16-12, the SUMO study check (A3):** a ledger phase of up to 100,000 decisions, with time from the study total
  (about 47 s of the 344.6 s left). Asked after A2.
- **v16-13, the 3D model (A4):** asked only if A3 shows a gain. The recommended route is the derived copy. You've ruled
  out changing the model so far (v15 decision 18); the original stays untouched either way.
- **v16-14, physics drives and a held-out check on the new roads (A5):** sized after A3 and A4.
