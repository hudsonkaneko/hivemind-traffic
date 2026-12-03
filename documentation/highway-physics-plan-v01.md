# Physics plan v01: expert v12 in PhysX, and the road it drives on (December 2, 2026)

**Status:** Steps 0 to 2 done on December 2, 2026, after "Yes, run Steps 0–2" (decision P-1, 571 s raise). 403.9 s
charged of the 590 s cap; 186.1 s of study time left. The 3D model is unchanged. P-2 was answered "Keep model,
controller" on December 2, 2026: Step 3 doesn't run. The offline controller analysis that followed is in
`documentation/physics-controller-findings-v01.md`. P-3 ("Yes, test C3") drove controller C3 in PhysX the same day
(243.0 s in phase `physics-2`, 357.0 s of study time left): it lowers the flags on every row but passes 0 of the 5
southbound windows. P-4 ("Yes, make C3 the default") made C3 the physics server's default controller (code
only). The northbound drives with C3 ("yes, run C3 on the northbound rows", 141.2 s in phase `physics-3`, 215.8 s of
study time left) complete the 10 rows: **with C3, physics matches SUMO on 3 of 10 rows** (southbound 0 of 5,
northbound 3 of 5), against 2 of 10 with C2. Row 52 shows a new physics fault (unexplained drag while braking, then
the bias learner stuck at its limit). P-5 was answered "Split it" the same night (a separate offline road session;
row 52 traced here): 60.6 s in phases `physics-4` and `physics-5`, 155.2 s of study time left. Row 52's sudden stop
came from the lane-occupancy rule (fixed as a selectable option, not yet the default); its drag is a rear wheel
locked by the sudden brake. With the option row 52 fails 2 gates instead of 5 but still differs, so the count stays
3 of 10. P-6 was answered "Default fix, test tires": the fix is now the physics default, and a stiffer tire (24,525 N
per unit slip, PhysX's own sample value, instead of 5,000) drove rows 66, 52 and 11 (88.1 s in phase `physics-6`,
67.2 s of study time left). It hurts: it chatters below about 10 m/s (row 11 gains a gate failure), and at speed rows
52 and 66 flag at the same road spots as before. Not adopted; still 3 of 10. P-7 waits on the user.

## Results (December 2, 2026)

Evidence: `documentation/evidence/physics-v01/drives.json` (Step 1) and `standard-fit.json` (Step 2). Runs and the film
are in `outputs/physics-v01/`, not in Git.

### Step 0: code checks (uncharged)

- The ideal-driver check (SUMO with exact kinematics through the physical environment) ran on all 10 rows, 3.3–5.9 s
  each. Each matched the SUMO reference's verdicts and events.
- **Correction to the plan:** its pass rule "the decision count matches the horizon" was wrong, because episodes end
  early. I used v15's rule instead: match the SUMO reference.

### Step 1: expert v12 in PhysX with C2 (charged)

- **SUMO reference** (9.0 s): v12 passes 8 of the 10 rows. Northbound rows 24 and 38 fail the rolling-merge check.
- **PhysX drives** (315.6 s): 8 of the 10 rows driven, one at a time, unrendered.
  - The stop rule ended the step before northbound rows 52 and 66. The first drive (row 11) took 99.6 s against
    25–33 s for the others: Isaac Sim's start-up took 32.7 s against about 7 s, and the drive 56.5 s against about
    23 s. I haven't traced why; a cold start is likely but unverified. The rule estimates each next drive at the
    longest so far, so it stopped with 94.4 s left.
- **No collision, and no wheel off the deck** in any 0.1 s sample of the 8 drives.
- **Headline: physics matches SUMO on 2 of the 8 rows driven** (southbound 0 of 5, northbound 2 of 3).

| Row | | SUMO | PhysX fails | Stable-merge window flags (at a slope change) | Cause, by the fixed rule |
|---|---|---|---|---|---|
| 11 | SB | passes | stable merge, rolling-merge quality | 6 (3) | road |
| 25 | SB | passes | stable merge, rolling-merge quality | 7 (4) | road |
| 39 | SB | passes | stable merge, rolling-merge quality | 9 (5) | road |
| 53 | SB | passes | stable merge, rolling-merge quality | 6 (4) | road |
| 67 | SB | passes | stable merge, rolling-merge quality | 7 (6) | road |
| 10 | NB | passes | per-car route comfort or control | 0 (route: 34 flags, 5 at a slope change) | driver or controller |
| 24 | NB | fails rolling-merge quality | the same, plus per-car route comfort or control | 4 (0) | matches by verdict |
| 38 | NB | fails rolling-merge quality | rolling-merge quality | 0 | matches |

- **Southbound:** every row fails the stable merge on the intervention fraction: 6–9 of the window's 81 decisions are
  flagged (7.4–11.1%). On each row at least half of those flags fall where the slope changes, so all five read
  "road". Row 11 sits exactly at half.
- **Northbound:** the failures aren't at the slope changes. Rows 10 and 24 fail on flags spread along the route
  (34 and 32 flags; 5 and 2 of them at a slope change).
- **Row 24 caveat:** it "matches" only at verdict level, since it fails in both. In PhysX it also fails one more gate.
- **Next step, by the rule fixed before the drives:** 5 of the 6 physics-only failures read "road", so Step 2 runs and
  its result decides P-2.
- **Spawn fix (decision 22): confirmed.**
  - On all 8 drives the body's horizontal speed equals SUMO's hand-off speed.
  - Rows 53 and 67 peak at 3.94 and 3.84 m/s³, under the 5 m/s³ limit. They had failed a first-decision jerk in plan
    v15.
- **Rendered drive (79.3 s):** row 38, the best physics result by the fixed rule (fewest failed gates, then fewest
  flags). It gave the same verdict and the same 12 flags as its unrendered drive.
  - **Film (physics, not a replay):** `outputs/physics-v01/render/row38/physics-with-graph/physics-with-graph.mp4`,
    40 s, watched before sending.
  - **What it shows:** the car brakes at about −2.8 m/s² from about 30 mph to about 2 mph. It waits at the end of the
    ramp until about 21 s, then accelerates at about +1.5 m/s² and merges. It holds the target band through the
    stable-merge window and reaches 56 mph by 40 s.
  - The measured acceleration lies on the commanded one throughout. The slow merge is v12's own, as in SUMO.
  - There are dark streaks on the road surface in some frames. They are rendering artefacts that I haven't traced.

### Step 2: can a standard road fit? (offline, uncharged)

Script: `experiments/physics_v01_fit.py`. It solves a linear programme: the least height change along the car's
paths (the ramp, the mainline before the merge, and the trunk after it) that meets the manual.

**Rules held:**
- the sight-distance K at 65 mph mainline and 45 mph ramp;
- grades of at most 6% on the freeway and 8% on the ramp;
- 6.4 m deck to deck at crossings, or the model's own if smaller, and 6.2 m across the crossing deck's span;
- the outer ends' heights and grades.

**Added after the first fit:**
- **Surface streets.** The first fit used the lane graph alone, which has no surface streets. It "fitted"
  southbound by lowering the merge 7.3 m into a street. So the fit now reads the model's street decks
  (`/World/Streets`, which "keep their true overpass heights") and holds their clearance.
- **No new trench:** nothing goes below the model's grade level.

**Two facts behind the bumps:**
- **The southbound merge crest bridges a surface street** 5–27 m after the junction (5.88 m of clearance). It isn't a
  modelling slip.
- **The model's profiles rise and fall by about 6 m every few hundred metres along both paths.** The lane polylines
  change grade at each vertex, about 4.5 m apart. How sharp that is was measured before the run (above): crests of
  1.2–6.3 m of road per 1% over 50–200 ft windows, against the 99.9 m the standard asks at 65 mph.

**Results:**
- **Northbound fits** at a reach of 800 m each side of the merge.
  - The road changes over about 1.5 km (−775 m to +767 m), moving heights from −2.9 m to +7.0 m.
  - 3 curves stay shorter than Index 204.4's minimum length: sags of 103–150 m with 2.1–5.5% changes, against
    137–198 m.
  - A strict check that guarantees those lengths (one K of 121.9 m per 1%) doesn't fit up to 1 km, and the solver
    couldn't decide at 1.5 km. Full compliance is not shown.
- **Southbound doesn't fit at any reach up to 1.5 km, even with trenches allowed.**
  - The ramp starts 232 m before the merge at 1.79 m, falling at 4%. At the 45 mph sag K it can't turn and climb to
    clear the street past the junction: it reaches at most about 4.1 m there, against 5.9 m needed.
- **Sensitivity** (not the plan's rule):
  - **Ramp's starting grade allowed to change** (height kept): southbound fits. Its mainline is raised by up to
    5.7 m over about 1.9 km and becomes one continuous elevated road (at least 4.1 m up). Some curves stay short
    (4 along the mainline path, 2 along the ramp path).
  - **Ramp design speed of 35 mph or slower:** southbound also fits.
  - **Freeway grades of 4% or 3%:** southbound doesn't fit.

**What this means:**
- A standard road here isn't a touch-up. It is a re-profile of 1.5–1.9 km per corridor, with heights moving by up to
  7 m.
- The southbound one only works if the ramp's start changes too.
- Either one would touch the crossing decks, which would keep their clearance, and the connecting ramps.
- It would also move every LA SUMO result onto a new road (Step 3's cost, plus its own raise). The model's build
  and check scripts aren't on this machine.

**My recommendation for P-2: keep the 3D model.** Look at the controller next, offline first. The northbound
failures aren't the road's at all. On the southbound rows, between half and six sevenths of the window flags sit on
slope changes, so the rest have another cause either way.

**Physics** here means the Isaac Sim PhysX car on the LA I-10/I-110 3D model, as in plan v15's Stage 5 and its
physics gap. One car of ours is the physics car; every other car is SUMO. A **kinematic replay** is not physics, and
nothing in this plan is a replay.

## Where physics stands

- **The rows physics can drive:** only the 10 focused development rows (1 of 16 cars ours) have corridors the
  physics server loads:
  - southbound Adams: rows 11, 25, 39, 53 and 67;
  - northbound Pasadena: rows 10, 24, 38, 52 and 66. These have never been driven in physics.
- **The last physics run** (plan v15's physics gap, November 27, 462.7 s charged):
  - the driver was the learned policy `l2:bc7c050f6d3da3ce`, with controller C2, which is now the default;
  - no southbound row passed. The stable merge failed on 5 to 9 realization flags in its window, 44% to 67% of
    them where the road slope changes;
  - rows 53 and 67 also failed on a first-decision jerk. The spawn-speed fix for that (decision 22) has not been
    confirmed by a drive.
- **Expert v12 has never driven in physics.** It also has no SUMO record on these 10 rows: expert v11 has (dev-06),
  passing all 5 southbound rows and 3 of 5 northbound ones.

## What I measured today (offline, nothing run)

Script: `experiments/physics_v01_profile.py`. Output: `documentation/evidence/physics-v01/road-profile.json`.

**Southbound, along the physics car's own path.** This is the slope the physics server read at each 0.1 s decision,
in the five saved C2 drives. All five rows show the same three breaks:

| Where | Grade change | Over | Car speed | What the car felt |
|---|---|---|---|---|
| Ramp junction (sag) | +3.1% to +7.6% | 3.2–3.5 m | 10.5–11.6 m/s | — |
| Merge, right after the junction (crest) | +7.6% to −5.0% | 10.7–12.7 m | 11.9–12.8 m/s | suspension compression 0.05 m, about half of the 0.10 m on flat road |
| Mainline, after the merge (second crest) | +5.0% to −0.9% | 8.0–10.7 m | 26.8 m/s | compression down to 0.021–0.027 m, about a quarter |

- **No wheel left the ground** in any 0.1 s sample of the five drives. Shorter lift-offs between samples can't be
  ruled out from the log.
- **The merge window sits on the first two breaks.** On row 11, 8 of its 9 flags fall between the junction sag and
  the end of the merge crest (plan v15). The ninth, at 43.1 s, is on the second crest.

**Northbound, from the lane data** (not driven, so not the car's path):
- the ramp has a crest about 45 m before its end, as sharp as about 1.9 m of road per 1% of grade change over a 50 ft
  window;
- the mainline lanes after the merge range from −6.1% to +5.2%.

## The standard to judge the road by

This is the **Caltrans Highway Design Manual**, Chapter 200, July 1, 2020 edition
([PDF](https://dot.ca.gov/-/media/dot-media/programs/design/documents/chp0200-a11y.pdf)). It's an independent rule:
none of its numbers were picked with our rows in view.

- **Index 204.4, minimum curve length:**
  - a grade change of 2% or more at a design speed of 40 mph or more needs a vertical curve at least 10V feet long:
    650 ft (198 m) at 65 mph and 450 ft (137 m) at 45 mph;
  - smaller changes, or slower design speeds, need at least 200 ft;
  - a change of 0.5% or less needs no curve.
- **Figures 201.4 and 201.5, stopping sight distance:** the curve must also let a driver see far enough ahead to stop
  (Table 201.1: 660 ft at 65 mph, 360 ft at 45 mph). In metres of curve per 1% of grade change:

| Design speed | Crest | Sag |
|---|---|---|
| 65 mph (mainline) | 99.9 m | 49.0 m |
| 45 mph (ramp) | 29.7 m | 23.8 m |

- **Table 204.3, maximum grades:**
  - freeways: 3% in level terrain, 4% in rolling and 6% in mountainous;
  - ramps: 8%, or 9% on descending on-ramps and ascending off-ramps.
- **Design speeds:** I use the model's posted limits, 65 mph mainline and 45 mph ramp. The model doesn't state a
  design speed, so that choice is mine.

**The model against it:**
- **The merge crest:** its 12.6% change happens in about 11 m. The standard asks for at least 198 m at 65 mph
  (137 m at 45 mph) by Index 204.4, and about 1,260 m (375 m at 45 mph) for sight distance.
- **The second crest:** its 5.9% change happens in 8–11 m. The standard asks for at least 198 m and, for sight
  distance, about 587 m at 65 mph.
- **The junction sag:** its 4.5% change happens in about 3.5 m. The standard asks for at least 137–198 m.
- **The grade into the merge crest:** +7.6% on the mainline, above every freeway row of Table 204.3.

**What this means for "smoothing":**
- Meeting the standard is not a touch-up of the corners. It means re-profiling a few hundred metres around each
  merge: different grades, and curves 10 to 100 times longer than today's.
- I haven't checked whether that fits. The crest may be there to clear a road or deck below, and a longer curve may
  not keep that clearance. Step 2 checks it.

## The plan

### Step 0: code checks (uncharged, no Isaac Sim)

- **A runner, `experiments/physics_v01.py`.** It drives `rule:expert-v12` through v15's physics-drive code, the way
  Stage 5 drove expert v3.
  - It reuses `experiments/v15_physics_gap.drive` and `compare` and imports `experiments/v16_pool` for v12.
  - Code reading says this works. It is unverified until this check runs.
- **The ideal-driver check on all 10 rows.** This is SUMO with exact kinematics through the physical environment:
  not physics, and uncharged.
  - **It passes if** every row runs to its horizon with the controlled car placed on the model road, and the
    decision count matches the horizon.
- **Tests** for the runner.

### Step 1: expert v12 in PhysX on today's road (charged; needs a raise)

1. **SUMO reference:** v12 on the 10 rows, the record each physics drive is compared with.
   - **Likely about 25 s, cap 35 s.** v11's dev-06 episodes on these rows took 1.9–5.7 s, plus the pool's start-up
     (5–22 s measured).
2. **PhysX, controller C2, unrendered, one drive at a time:** southbound rows 11, 25, 39, 53 and 67 first, then
   northbound rows 10, 24, 38, 52 and 66.
   - **Likely about 330 s, cap 410 s.** The physics gap's C2 drives took 31.6–33.8 s each, unrendered.
3. **One rendered drive (10 Hz) to watch:** the row with the best physics result.
   - **Likely about 90 s, cap 145 s.** The physics gap's rendered drives took 89.9 and 121.4 s.
   - I watch the film before sending it, and label it physics.

**Total:**
- likely about 445 s, cap 590 s;
- **raise: 571 s**, since the study has 19.0 s left.
- A southbound-only version (5 drives plus the rendered one) has a cap of about 383 s, so a raise of 364 s.

**Stop rules:**
- **Before each drive:**
  - the lock is free;
  - no SUMO or Python run of mine is going;
  - the hive-mind track isn't running;
  - no Isaac Sim is open that this run didn't start. If one is, I stop and ask, and never close it.
- **During:** I stop at any of these:
  - a collision in physics;
  - a server error, or the car placed off the model road;
  - a server that doesn't report C2 with its frozen gains;
  - the cap.
- **Northbound:** if the first drive can't start or place the car, I skip the other northbound rows and report.
- **Never:** held-out rows, or physics alongside SUMO.

**The reading, fixed before any drive:**
- **A row matches** when the physics drive passes the same gates as its SUMO reference, under both gate sets
  (recorded and re-baselined, as the physics gap compared them), with no collision.
- **Headline:** "physics matches SUMO on k of 10 rows", southbound and northbound given apart.
- **Each row that fails only in physics gets a cause:**
  - **"road"** if at least half its stable-merge flags fall in decisions where the slope changes by more than 0.005
    (plan v15's measure);
  - **"driver or controller"** otherwise.
- **Spawn fix (decision 22):** confirmed if rows 53 and 67 pass the per-car jerk gate on their first decision.
- **What decides the next step:**
  - most physics-only failures are "road": Step 2's result decides P-2;
  - otherwise: the road isn't the lever. I drop Steps 2 and 3 and propose controller work instead.
- **My expectation, not verified:** v12 fails the stable merge on most southbound rows, as the learned policy did,
  because the flags sit on the breaks.

### Step 2: can a standard road fit? (offline, uncharged, no model change)

- **What it does:** for each corridor's merge stretch, fit a vertical profile that meets Index 204.4 and the
  sight-distance K at the design speeds above.
  - It holds the model's heights at the stretch's two ends.
  - It holds the clearance where another road or deck crosses. The model's README uses 6.4 m deck to deck.
  - The standard sets the shape. Nothing is fitted to drive results.
- **It reports:**
  - how far the heights would move, and over what length;
  - whether the profile fits at all;
  - which crossing decks it would touch.
- **What I can't check here:** the model's build scripts (`build_all.py`, `tools/roadway.py`, the `check_*.py`
  checks) aren't on this machine. So the fit is checked against the lane graph and the deck meshes in
  `layers/roads.usda` only.

### Step 3: change the road (only with your yes to modify the 3D model, asked after Step 2)

- **New tools would:**
  - rewrite the corridor stretches' deck meshes (`layers/roads.usda`), `lanegraph.json` and the flattened USDC;
  - regenerate the two corridors with `scripts/build_la_10_110_corridors_exact.py`;
  - rerun `isaac/validate_in_isaac.py`.
- **Then rerun:**
  - every LA SUMO result, which would move to a new road;
  - Step 1's drives.
- **What stays on the old road:** the held-out comparisons, because held-out rows never re-run.
- **Cost (plan v15's estimate):** about 215 s of SUMO and up to 354 s of physics, plus the rebuild. It needs its own
  raise.

## What this plan doesn't do

- no training, including Isaac Lab training;
- no gate change;
- no held-out row;
- no change to the 3D model without decision P-2;
- no merge to main.

Decision v17-11 (the passing-on-the-right raise) stays open and separate. SUMO runs and physics drives never overlap.

## Decisions

- **P-1 (now):**
  - **Steps 0 to 2 with a 571 s raise** (recommended);
  - southbound only, with a 364 s raise;
  - or Steps 0 and 2 only: no raise and nothing in PhysX.
- **P-2 (after Step 2):** whether to change the 3D model (Step 3).
  - **P-1 answered "Yes, run Steps 0–2"** on December 2, 2026. Done; results above.
  - **P-2 answered "Keep model, controller"** on December 2, 2026. The 3D model stays as it is and Step 3 doesn't
    run. The controller analysis (offline, nothing charged) is in `documentation/physics-controller-findings-v01.md`.
- **P-3 answered "Yes, test C3"** on December 2, 2026. Done; the result is in the findings document.
- **P-4 answered "Yes, make C3 the default"** on December 2, 2026. C3 is the physics server's default controller;
  C2 and stage5 stay selectable.
- **"yes, run C3 on the northbound rows"** on December 2, 2026. Done: with C3, physics matches SUMO on 3 of 10 rows.
  The table and the row 52 and 66 analyses are in the findings document's "C3 on all 10 rows".
- **P-5 answered "Split it"** on December 2, 2026: the road's slope joints went to a separate offline session, and
  row 52 was traced here, with the fix the trace pointed to. Done; see the findings document's "Row 52 traced".
- **P-6 answered "Default fix, test tires"** on December 2, 2026: `ego_occupancy='body'` is the physics default
  (code only). The stiffer tire drove on December 3 and hurts; not adopted. See the findings document's "Stiffer
  tires tested".
- **P-7 (waits on the user):** see the findings document.
