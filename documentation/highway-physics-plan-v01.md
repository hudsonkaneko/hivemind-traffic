# Physics plan v01: expert v12 in PhysX, and the road it drives on (December 2, 2026)

**Status:** proposed after the user's "lets go back to physics". Nothing has run. The 3D model is unchanged.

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
