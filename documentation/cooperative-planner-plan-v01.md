# Cooperative planner plan v01: what the top layer controls and how (December 3, 2026)

Written by the main session on branch `2026-11-17-policy-candidate`. Every phase needs the user's go-ahead, and every
SUMO phase needs a raise of study time (67.2 s are left).

**Status (December 3, 2026): phases 0 and 1 DONE** on branch `2026-12-03-hivemind-planner` (pushed; results in its
`documentation/hivemind-planner-phase1-results-v01.md`). Step pw-01 charged 72.5 of 120 s (SUMO): on 40 development rows
the watch driver drove exactly as v05, with 0 planner errors. Human cars are predicted to 0.89 m at 3 s on through lanes
(92% in the band), but only 56% sit in the band at I-110's ramp and lane end. At the yield ramps the planner rarely has a
plan (17% of ticks, mostly "reach"); at the I-110 lane end it has one on every task, a median 3.2 s before v05. Next
user questions (asked December 3): "predict ... with a +- variation" and "make the safe limit in a merge a bit tighter".

**Phase 0 and 1 go-ahead (December 3, 2026):**
- **The user:** "start 0 and 1 but also i want the projected path to be visualized as well.", in answer to "Should I
  start phases 0 and 1 (an offline check of the predictions, then the planner in watch-only mode with its first
  still, about a 120 s raise), or change the plan first?". Then: "make sure to use subagents and other branches if
  necesdsary".
- **So phase 1 also draws the projected path.** In watch-only mode the car drives as v05, not along the plan. The
  planner screen therefore shows three things, each labelled: the human cars' predicted paths, the planner's
  projected path for the merging car ("planned, not driven"), and the path the car actually drove.
- **Where it is built:** the main session builds phases 0 and 1 on a new branch, `2026-12-03-hivemind-planner`, cut
  from the hive-mind branch at `758f2fc`, in its own worktree (`outputs/worktrees/hivemind-planner-2026-12-03`).
  - The hive-mind session is building the I-110 merge the user approved there, so it is not interrupted.
  - The planner goes in new files; the hive-mind's own files are left alone as far as possible.
- **Decisions taken as recommended** (the user's standing "just do what you think"):
  - decision 2: the planner sees human cars within 120 m of any of our cars;
  - decision 4: the planner replaces v05 in the paper only if it meets its marks.
  - Decision 3 changed for now: the main session builds phases 0 and 1, for the reason above.

**Asked (December 3, 2026):** "make a detailed plan about how much top layer will be able to control and how it
actually does like. for example like if it needs to merge, itll predict where the car needs to go and have a
calculated path to that point kinda like how the tesla autopilot visualizes things."

The question before it: "is it possible to have multiple layers of decisions being made? like we have v12 drive the
main system while the cooperative policy tells v12 what to do and helps facilitate it?" It is, and the hive-mind
driver `rule:hivemind-v05` is already built that way (below). This plan is about giving that top layer more say.

Sources: "H:" is the hive-mind worktree (`claude-mappo-2026-11-29`), "M:" this one. Numbers come from the code and
documents cited. Anything not yet known is marked **unknown** or **proposed**.

## The short version

- **Three layers.** At the bottom, the safety layer: the environment's guard and v12's own checks. In the middle,
  expert v12 drives each car every 0.1 s. On top, a new **cooperative planner**.
- **What the planner does for a merge:**
  - it predicts where every car will be over the next 10 s;
  - it picks a gap, a merge point and a time;
  - it computes a path to that point: a speed profile, plus when the lane change starts;
  - it asks our cars to make room if no gap will do;
  - it sends the plan to our cars, so each car knows the others' plans instead of guessing.
  - It re-plans every 0.5 s.
- **How much it controls:** the planner decides *where and when*; v12 decides *how*, every 0.1 s. The safety layer
  can always say no, and the planner then re-plans. The planner never commands an acceleration directly, and never
  overrides a safety check.
- **What is new compared with v05:**
  - v05's top layer can only open gaps. The merging car still drives as v12 does, and v12's own gap test decides
    when it goes.
  - The planner gives the merging car a plan of its own, and it chooses among several gaps with predictions,
    where v12 looks at one gap with constant-speed projections.
- **The film view** draws exactly what the planner recorded at each moment:
  - each human car's predicted path;
  - our cars' plans;
  - the merging car's planned path to its gap;
  - the gap itself, and the messages between cars.
  - It comes as a top-down "planner screen" beside the 3D road. Like the earlier films, these are SUMO motion
    replayed, labelled so.
- **What to expect, honestly:**
  - The planner should make merges **visible and explainable**, cut crawling at the ramps, and help most at the
    I-110 lane end.
  - It may **not** raise the pass rate at the two ramps. They have no acceleration lane, so merging cars enter far
    below stream speed.
  - Two earlier tries at the same ramps found no gain: v17's search over every drive of the merging car alone found
    0 of 13 failing rows it could fix, and v06's early merges cost the cars behind more than the ramp cars gained.
  - The plan measures before it claims anything.
- **Cost:**
  - building is code only;
  - checks on development rows: roughly 400–700 s of SUMO, a **proposed estimate**;
  - adding the planner to the paper's share sweep: about 250–300 s more;
  - the films: render time only.

![The planner screen, a concept illustration](evidence/cooperative-planner-v01/concept.png)

*A concept illustration with made-up positions, not a run. `python -I experiments/cooperative_planner_concept.py
<out.png>` draws it again.* The merging car M on the ending lane asks (ASK). Our car H agrees (OK) and eases off to
open the gap ahead of it. M's planned path (blue) runs to the merge point in that gap. M sends its plan to A and to
the others (PLAN). Grey dashes are the human cars' predicted paths; cyan lines are the plans our cars have sent.

## What the layers are today (v05)

| Layer | Who | What it decides | How often | Where |
|---|---|---|---|---|
| Safety | The environment's guard and SUMO | Caps every request: speed ceiling, the following bound `vL + 0.5(gap − 2.5 − 1.5v)`, a stop before the lane end, comfort 4 m/s³. Allows a lane change only with a 5 s cooldown and a gap on each side of `2.5 + max(1.5·v, stopping term)`: about 64 m at 40 mph, 90 m at 60 mph | Every 0.1 s | H:`environments/highway_stage1_env.py:34-46`, `i110_merge_env.py:223-238` |
| Driving | Expert v12 | One acceleration in [−4.5, 2.0] m/s² and a lane request (−1, 0, +1). The acceleration is the smallest of its terms: free road `2.0 × (target − v)` capped at 1.8, IDM following (1.8 s, 4 m), the bound, stop line, lane end; then a jerk band | Every 0.1 s | H:`traffic/v15_rule_expert.py:325-345, 520-521` |
| Gap tests (part of v12) | Expert v12 | At a yield line: go only if the car behind the gap would brake at most 2.0 m/s². At a lane change: the new rear car at most 1.5 m/s² | Every 0.1 s | `v15_rule_expert.py:208-237, 357-367` |
| Cooperation | v05's calls | A car that must wait asks up to 5 of our cars within 250 m. The car behind the gap eases off (at most 1.0 m/s², 0.5 with a human close behind) to open it. The car behind a merge holds its speed through the junction | When a car must wait | H:`traffic/hivemind_driver.py`, `hivemind_ghost.py:41-61` |

**What v05's top layer cannot do:**
- choose which gap the merging car takes, or when;
- plan the merging car's speed so that it arrives as the gap opens. The "promise" only lifts its hold speed;
  v12's gap test still decides when it goes (H:`hivemind_driver.py:868-869`);
- see further ahead than one gap. v12's projection keeps each car at constant speed
  (`v15_rule_expert.py:422-457`).

**What it sees:** each car's neighbours within 120 m, plus status messages from our cars (250 m reach, 0.1 s
delay, no loss by default). The experts also read the simulator directly ("privileged"): every car's state, and
SUMO's own driver settings for its cars.

## The planner (the new top layer)

### 1. What it sees

- **Our cars:** their state and their plans, by message (as today: 250 m, 0.1 s delay, losses selectable).
- **Human cars:** position, speed and lane.
  - **Proposed:** a car is seen when it is within 120 m of *any* of our cars, and our cars report what they see
    ("shared view").
  - That ties the planner's sight to the share of our cars, which is the paper's variable.
  - The alternative is the experts' privileged view of everything. It is simpler but less honest. **Decision 2.**
- v12 underneath stays as it is, privileged reads included. The paper has to say so.

### 2. What it predicts (the grey lines on a driver-assist screen)

- **Human cars:** 10 s ahead in 0.1 s steps, each along its own route's lanes, with an IDM forward model.
  - This is plan v17's Phase C model (M:`documentation/highway-merge-training-plan-v17.md:784-849`), designed and
    never built.
  - **Proposed:** three versions (cautious, nominal, eager driver settings) give a band, not one line. The planner
    must work for the whole band. The settings are fixed in phase 0 from saved runs.
  - A human's lane change is not predicted. The planner re-plans when one happens.
- **Our cars: no guessing.** Each car's own plan is broadcast, so the planner knows it. This is the hive-mind's real
  advantage, and it grows with the share of our cars.

### 3. What it plans (the blue path)

For a car that has to merge: a ramp car at a yield line, or a car on the ending lane at I-110.

1. **Candidate gaps:** the gaps between predicted cars in the lane it must enter, up to three ahead and three
   behind (**proposed**; v17's Phase C used three).
2. **For each gap, the path:**
   - **The merge point:** where along the lane it enters.
   - **The speed profile** to get there at the gap's speed, inside every limit:
     - jerk at most 3 m/s³;
     - acceleration under the environment's ceiling, including 1.285 m/s² on the Adams grade;
     - braking no harder than v12 brakes for comfort.
   - **When the lane change starts.** It takes 3.1 s in SUMO (H:`environments/highway_environment_v05.py:111,
     161`).
   - Several shapes per gap, as in v17's design: early and steady, late and quick, wait then run up.
3. **Checks on each path, against the whole prediction band:**
   - the environment's lane-change gap on both sides at the moment of the change;
   - the car behind the gap brakes at most 2.0 m/s² at a yield line, or 1.5 at a lane change (v12's own limits);
   - after the merge, headway at least 1.5 s and time to collision at least 3 s;
   - no stop longer than 1 s;
   - **the merge gate's speed-match reference** over the 8 s before and after the merge.
     - This is new: v06 lost all 11 of its lost development rows because the merging car fell under that reference
       (speed match 0.68–0.87 against 0.9).
     - The planner plans to the gate instead of discovering it afterwards. The gate itself does not change.
4. **If no path works with the gaps as they are,** the planner looks for one of our cars that can open one.
   - It plans that helper's slowdown too, inside today's helper limits: at most 1.0 m/s², 0.5 with a human close
     behind, never under 5 m/s, never more than 2 m/s under the speed it agreed.
   - It asks, and re-checks the paths with the helper's plan in place of its prediction.
5. **The cost:** the merging car's time to merge, plus the time every car behind loses (ours and humans,
   predicted), plus a comfort term.
   - This is mark C4 of the end goal ("helping pays") made into the choice.
   - It stops the planner from buying a sooner merge with more of the others' time, which is how v06 lost: 725 s
     lost against 959 s gained on development rows.
6. **The plan is sent** to every car of ours within reach, for example "car 7 merges behind car 3 at 412 m, at
   21.3 s, at 19 m/s; car 5 eases off from 17 s".
7. **The commit point:** until the lane change starts, or until stopping would need more than 3.5 m/s² at a yield
   line (v3's commit rule), the planner may switch gaps. After that it holds the gap, as v05's promise does.
8. **Re-planning** happens every 0.5 s, and at once when a human car leaves its predicted band.

### 4. How a plan reaches the car: what the top layer is allowed to control

The plan is a **target for v12, not a command**. Each part goes through v12 and the safety layer:

| Decision | Decided by | Can be overruled by | How it reaches the car |
|---|---|---|---|
| Which gap, where and when | Planner | The safety layer at any moment; the planner then re-plans | The plan |
| The merging car's speed | Planner, as a speed target over time | v12's IDM following, the following bound, the environment's ceiling and comfort limit | It replaces v12's free-road target. v12's `compose` still takes the smallest term, so the plan can never make the car follow closer or drive faster than v12 would allow |
| When the lane change starts or the car crosses the yield line | Planner proposes | **Both** v12's gap test and the environment's lane mask must agree at that moment. If either refuses, there is no change, and the planner re-plans | The lane request |
| A helper's slowdown | Planner asks; the helper agrees or declines | The helper's limits and its own safety checks | v05's ghost term, given the planner's profile |
| The order of our ramp cars | Planner | — | Each car's plan |
| Each 0.1 s acceleration | v12 | The environment's guard | As today |
| Emergency braking | The safety layer only | — | As today |

**One change v12 needs:** its gap test predicts the car behind the gap as a SUMO human driver. When that car is ours
and has agreed to a plan, the test should use the plan instead. Otherwise it refuses gaps that our helper is opening.
This is the only change to v12's logic, and it applies only to our cars that have agreed.

**What the planner may never do:**
- skip v12's gap test, as v06's "bond" did;
- command an acceleration;
- touch the environment's guard;
- move a human car (it can only predict one).

### 5. How much control, step by step

The control is handed over in four modes. Each is a driver of its own, so it can be compared with v05 on the same
rows:

| Mode | The planner… | The car drives as | Proposed id |
|---|---|---|---|
| **Advisory** | predicts, plans and records, and changes nothing | v05, exactly. Every trace must equal v05's | `rule:hivemind-v07-watch` |
| **Merging car** | plans the merging car's gap, speed and timing. Helpers act as in v05 | v12 following its plan | `rule:hivemind-v07-solo` |
| **Group** | also plans the helpers, the followers and the ramp order | v12 following its plan | `rule:hivemind-v07` |
| **Learned choice** (optional) | the plans are the rules'; a small learned policy picks among the planner's candidates (which gap, which helper) | as Group | `rule:hivemind-v07-pol-…` |

**Why a learned choice could work here when MAPPO didn't before:**
- MAPPO's choices were two yes/no questions ("ask now?", "help?"), and the rules were already right at every
  decision, so it copied them.
- Here it would choose among several checked plans with their costs. That is a richer choice, and every option is
  safe by construction.

## The film view (driver-assist style)

**What exists:**
- The 3D films are Isaac Sim renders of SUMO recordings, 1280×720 at 10 fps (H:`scripts/render_i110_merge_replay.py`).
  Cars are coloured boxes; nothing else is drawn in 3D.
- **Captions and callouts** are drawn on the frames afterwards with ffmpeg and PIL. The close-line film places
  callouts on cars through the saved camera pose (H:`experiments/hivemind_line_film.py:116-132, 310-355`).
- **A path line in 3D exists once:** the loop viewer draws a cyan USD curve 6.5 cm above the road and rewrites it
  every frame (M:`visualization/highway_loop_view.py:37-54`).
- **A top-down per-frame renderer exists,** with SUMO's real lane shapes (`scripts/render_highway_flow_topdown.py`).

**What is not recorded today, so the planner must record it:**
- predicted paths;
- the ghost's position (only its gap is kept);
- what an asking car needs;
- a log of each radio message. Today only counts and call events are kept (H:`traffic/hivemind_channel.py:54-93`).

The planner writes, every time it plans:
- each human car's predicted band;
- each plan: sampled positions, the lane-change time, the target gap's two cars and the merge point;
- each message: time, sender, receiver, kind.

**What is drawn:**

| Element | Look | Shows |
|---|---|---|
| Human cars' predictions | Thin grey lines, 5 s ahead, fading | Where the planner expects them |
| Our cars' plans | Thin cyan lines | What each of our cars has said it will do |
| The merging car's planned path | A wide blue ribbon to the merge point, curving across at the planned lane change | The calculated path to the point |
| The target gap | A green box in the lane between its two cars, with its length in metres | The room being used or opened |
| The helper | An amber marker, "making room" | Who gives way, and how hard |
| Messages | A short pulse between two cars at the moment of sending: ASK, OK, GO, DONE | The communication itself |
| Status panel | Each car's state (planning, committed, merging, done) and its time to merge | What the planner is doing |
| Label on every frame | "SUMO motion replayed on the 3D LA road; plans as recorded by the planner" | What the viewer is looking at |

**Two views, shown side by side:**
- **the planner screen:** top-down, built from the existing top-down renderer, cheap to make;
- **the 3D road**, with the paths as USD curves laid on the road and the panel drawn afterwards.
  - Whether these curves show up well in the path-traced render is **unknown**. One still is checked before
    anything is filmed.

**Rules, as for earlier films:**
- every frame is drawn from records, never from a re-made guess;
- a still goes to the user before any film;
- the film is watched before it is sent;
- a plan the car does not follow is never shown as if it did. In advisory mode the projected path is drawn at the
  user's request (December 3), marked "planned, not driven", beside the path the car actually drove.

## Measures

- **Prediction:** position error of human cars at 1, 3 and 5 s, and how often a committed plan is broken by a human
  leaving its band.
- **Following the plan:**
  - how closely each car keeps to its plan;
  - how often v12 or the environment refused a planned step.
- **Merges:** the existing gates, unchanged; time to merge; seconds below 5 m/s; entry speed; stops.
- **Cost to others:** helpers' and followers' lost time (mark C4).
- **Safety:** collisions, emergency braking, cut-ins, smallest headway and time to collision.
- **Against the end goal's cooperation marks** (H:`documentation/hivemind-end-goal-v01.md:84-88`), each fixed
  before the run:
  - C1: at least half of later ramp cars get a gap (today none of 49 requests completed);
  - C2: merges 2.0 s sooner than v12 (today 0.6 s);
  - C3: a third fewer slow entries than v05;
  - C4: helping pays at least 3 times;
  - C5: the gain grows with the share.

## Where it can help and where it can't

**I-110 lane end (most room):**
- A merge at stream speed is possible there. The planner can choose a gap and run alongside it, and a helper can
  open it.
- The environment's lane-change rule needs a gap of about 64 m at 40 mph (90 m at 60 mph) on each side. A
  cooperative merge into a close line needs the environment change of showcase piece 3: our cars' close gap
  accepted for a lane change once a helper agrees.
  - That change is off by default.
  - On paper: 58 m to reach 18 m/s, a hole opening in 6–11 s, a 3 s change, within 366 m
    (H:`documentation/hivemind-showcase-driving-v01.md:208-220`).
  - **It is being built now.** On December 3 the user answered "Yes, start it" in the hive-mind session to "Start the
    merge into this line at the I-110 lane end, with up to 600 s of SUMO?".
    - That allowance is not charged to the study's ledger, and 84.9 s of it went to the close line's three leftover
      checks.
    - The merge itself has no SUMO run yet (`TRAINING_COORDINATION.md`, December 3 entries).
    - The planner should build on that work rather than repeat it: piece 3's rule merge is a fixed plan for one gap,
      and the planner's group mode generalizes it.
- With half the cars ours, v05 fails about 4 in 10 I-110 rows today.

**The Pasadena and Adams ramps (little room):**
- There is no acceleration lane; the ramp meets the right lane at a yield line. The ramps are limited to 45 mph
  (20.1 m/s), and cars reach 15–20 m/s against the stream's 27.
- **Three earlier results argue against a large gain:**
  - v13's timed approach started on 6 of 68 ramp cars, and each ended still braking;
  - v17's ceiling search found 0 of 13 failing study rows fixable by any drive of the merging car alone;
  - v06's early merges cost the cars behind more than they gained.
- **What the planner adds that those didn't:**
  - helpers planned together with the merging car;
  - the cost to others in the choice;
  - the gate's speed match as a constraint.
- **Expected:** less crawling, and merges you can see being arranged. A higher pass rate is an open question,
  answered on development rows before any held-out row.

## Phases

| Phase | What | SUMO time (**proposed estimate**) | Mark, fixed before it runs |
|---|---|---|---|
| 0 | Offline: the prediction model checked against saved runs; the three driver settings fixed | 0 if the saved runs keep the human cars' tracks (**unknown**, checked first), else about 20 s | Prediction error reported at 1/3/5 s |
| 1 | Build the planner, advisory mode; record plans, predictions and messages; first planner-screen still | About 60–120 s on 40 development rows (the planner's own computing time is **unknown**; one row is measured first) | Every trace equals v05's |
| 2 | Merging-car mode on the 120 development rows, all shares | About 170–340 s | No new safety event; C2 and C3 against v05 |
| 3 | Group mode on the same rows, plus the staged I-110 merge into the close line (on piece 3's environment change, which the hive-mind session is building) | About 170–340 s, plus up to 200 s staged | C1–C5; the staged merge holds without a safety event |
| 4 | Films: the I-110 cooperative merge, a ramp merge with a helper, the close line with its plans. Planner screen beside the 3D road | Render time only (about four minutes a clip) | A still approved first; each film watched before sending |
| 5 | The paper: the planner joins the share sweep as a fourth condition, if phases 2–3 meet their marks; otherwise v05 stays the paper's policy | About 250–300 s on top of the sweep's | As the paper plan's |
| 6 (optional) | Learned choice among the planner's candidates | Sized after phase 3 | Beats the rules' choice on development rows |

The films should show the paper's policy. If the planner does not join the sweep in phase 5, the films say so.

## Who does what

- **The hive-mind session** owns the cooperative driver and its films; it builds phases 0–4 in its own worktree.
- **The main session** keeps the physics track and the coordination file. The planner's path is also what a physics
  car would track later (paper plan B3), not now.
- **Runs:** one SUMO or Isaac Sim run at a time, through `TRAINING_COORDINATION.md`.
- **The paper plan's A1** (0% rows, more shares, the new test set, the sweep runner) is needed whatever the policy
  is, and can be built alongside.

## Decisions for the user

1. **Go ahead with phases 0 and 1:** an offline check, the advisory planner and its first still, with a raise of
   about 120 s.
2. **What the planner sees:** a shared view of human cars within 120 m of any of our cars (recommended: it makes the
   share matter), or everything, as the experts do.
3. **Who builds it:** the hive-mind session (recommended), or this one.
4. **The paper:** the planner replaces v05 in the paper only if it meets its marks on development rows
   (recommended), or the paper keeps v05 and the planner is the films'.
5. **Phase 6,** the learned choice: now, later or not at all.

The I-110 merge into the close line (piece 3) is already approved and under way in the hive-mind session, so it is
not a decision here.
