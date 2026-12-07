# Ramp driver v09-ramp: pick the gap early, never wait at the line (v01, 2026-12-04)

The user, December 4, 2026: "when i merge on a highway i usually go up the ramp pretty fast then when i see a car i
can calculate if i need to speed up or slow down to get through the merge and i never have to stop", then "yes build
the ramp driver and smooth the slope dont stop until done".

Driver id `rule:hivemind-v09-ramp` (`traffic/ramp_driver.py`, registered in `experiments/hivemind_pool.py`): v05,
with a different rule for a car on an on-ramp. It is the live scene's driver now (`traffic/live_loop.DRIVER`). (Since
December 7, 2026 that holds for the physics scene, whose merge node is a priority node; the SUMO scene, whose node is
a zipper, is driven by `rule:hivemind-v14-ramp`, and from 3ab376c until then v09-ramp's merge plan did not run there
at all: `documentation/ramp-zipper-driver-v01.md`; later that day by `rule:hivemind-v15-ramp`:
`documentation/ramp-commit-driver-v01.md`.) It is
**not** a benchmark driver: nothing here was scored, no ledger time was used, no gate or held-out row was touched.
Everything in the tables is SUMO (kinematic) unless it says physics.

## Why v05 stopped

v05 (expert v12's gap test) judges the gap at the stop line, at the speed the car would cross it. At the live scene's
Adams merge the junction lane from the line to the right lane is 43 m long. A car that has slowed near the line needs a
gap long enough for its whole run-up, the right lane's 2-3 s gaps never are, and it holds at the line
(documentation/live-scene-smoothness-v01.md).

## What v09-ramp does

From 250 m out, every 0.1 s, a ramp car:

1. **Predicts the stream at the conflict point.** The ramp's junction lane and the main road's run side by side and
   come closer than a car's width about 25 m before they become one lane (measured on the corridor network: 4.1 m
   apart at the line, 1.9 m at 25 m to go). That point is where the order must be settled. Every car that will pass
   it (main road, the junction's other lane, just past it, or ahead on the ramp) gets a time there: constant speed,
   or the plan of a car of ours ahead on the ramp.
2. **Lists the gaps.** Each window between two such cars is a slot: arrive at least 1.0 s after the front car's rear
   has passed and leave 1.0 s before the rear car arrives, plus room for a faster rear car to close on a slower
   merging car (at 1.5 m/s²).
3. **Plans a smooth arrival.** For each arrival time and arrival speed (the slot's speed or, where that cannot be
   reached smoothly, slower), the constant-jerk speed profile has a start acceleration
   a0 = 2 (3D − 2 v0 T − vf T) / T². A plan is possible when the start and end accelerations stay within
   [−2.5, +2.0] m/s² and the speed between 1.5 m/s and the road's speed.
4. **Picks the gentlest.** Cost = largest |acceleration| + 0.03 per second of waiting + 0.15 per m/s arriving under
   the slot's speed + 0.5 per second a car of ours is asked to give. It keeps its slot unless another is clearly
   gentler (0.25 m/s²).
5. **Falls back in two steps.** When no slot fits, it searches again with firmer limits (+2.5 / −4.0 m/s², down to
   0.5 m/s), then at the environment's own limits (−4.5 m/s², down to a stop). Only if that also fails does v05's
   own rule decide.

The plan's acceleration is one more term in v12's composition, so following the car ahead, the environment's
following bound, the curve cap and the rate band still apply.

**Cooperation (cars of ours on the main road).** A car of ours behind a slot a ramp car has taken eases off so that
it reaches the conflict point no sooner than 1.0 s after that car's rear (at most −3 m/s²). When the planner lists
slots, such a car can give up to 40% of its time to the point (at most 3 s).

**Alongside.** Within 25 m + max(10 m, 2 s of its speed) of the shared lane, a car follows any car (any speed) that is
nearer the shared lane than it is. The road left before the two ways meet counts as room. v3's projections leave out
cars under 3 m/s and any whose projected gap would be under zero, so two cars of ours had met alongside in the
junction.

## Live ramp results (SUMO, 300 s, seed 1, 2,000 cars, 24 of ours; Adams ramp)

"Stopped" = a ramp trip whose lowest speed on the ramp or its junction lane was under 0.5 m/s. Collisions are SUMO's
collision warnings in the corridor (junction and lane).

| Corridor cars | Driver | Ramp trips done | Stopped | Collisions |
|---|---|---|---|---|
| 51 (the scene's share) | v05 | 18 | 7 | 4 |
| 51 | v09-ramp | 17 | 3 | 0 |
| 36 | v05 | 11 | 5 | 2 |
| 36 | v09-ramp | 19 | 4 | 0 |
| 24 | v05 | 3 (8 standing at the end) | 1 | 0 |
| 24 | v09-ramp | 23 | 3 | 0 |

v09-ramp, all three runs: safety overrides 0.02-0.04% of our cars' decisions; cars of ours stopped with no car within
50 m ahead in their lane: 4, 6 and 2 decisions (0.4, 0.6 and 0.2 s in all), each a car of ours on the junction's main
lane giving way to a ramp car. The trips still counted as stopped wait in a queue on the ramp behind another car.

Eleven rounds were run to get there (`outputs/live-loop/la-ramp9*`); each fixed one cause found in the decision
records (`expert.jsonl`, `junction.ramp`):

1. first version: 20 collisions in the 24-car run between cars of ours (the main-road car did not know the ramp car's
   plan);
2. planned at the end of the junction, not where the lanes meet; moved to the conflict point;
3. my error: every plan was cleared at every step (the episode hook ran every decision), so cooperation never acted;
4. the environment's merge speed target asked ramp cars near the line for about 0 m/s; a car with a plan now aims at
   the road's speed;
5. arrival speed was fixed at the stream's speed, so a slow car near the line found no slot; lower arrival speeds
   allowed;
6. a car that crossed the conflict point without a plan had no rule; it now drives through;
7. two cars alongside were invisible to each other (v3's 3 m/s and zero-gap filters); the alongside rule;
8. the alongside rule braked as if bumper to bumper 35 m early (cars stopped); the road left counts as room;
9. crawling arrivals were too cheap; costs for slow arrival and for asking our cars to give;
10. a car at 19 m/s with no slot fell to v05's dilemma commit and met a slow car; the last search at −4.5 m/s²;
11. our main-road cars stopped briefly to let crawling ramp cars in; the cost for asking them to give.

## Rules added for physics (December 4, after the SUMO rounds)

With PhysX driving all 24 cars of ours (`--physics 24`, rounded road `--road smooth`), these causes came up in the
physics runs (`outputs/live-physics/goal-ramp-05` to `-13`) and were fixed in the driver (`traffic/ramp_driver.py`):

1. **Coasting step.** v3 coasts at −0.19 m/s² when following asks for between −0.6 and −0.19; at −0.6 the request
   jumped. Between −0.6 and −0.4 it is now blended (`_coast`, `coast_blend_m_s2`).
2. **Asking more than the car has.** A request over the car's drive limit on the upgrade missed every time; requests
   are capped at 1.5 m/s² (`accel_cap_m_s2`).
3. **Who goes first alongside.** Two cars of ours alongside could swap leader every step. The pair's order is now
   settled by a ramp car's plan when there is one, else kept for 1 s (`side_keep_s`), and only while both are before
   the conflict point (past it, the nearer car leads).
4. **Crawling arrivals.** A ramp car may not plan to arrive at under 4 m/s ahead of a car of ours that is more than
   2 m/s faster (`give_min_speed_m_s`, `crawl_match_m_s`); a car of ours eases off only for plans of 4 m/s or more.
   In a crawling queue the ramp still merges in turn.
5. **No slot within stopping reach.** A ramp car with no slot holds short of the conflict point once it is within
   v²/(2·1.5) + 10 m of it (`hold_m_s2`, `hold_m`); a stopped car does not creep (requests under 0.25 m/s² at under
   0.3 m/s are 0).

Physics runs, 300 s, seed 1, 24 PhysX cars of ours, rounded road (flag = realized acceleration off the command by
more than 0.05 m/s², counted as a safety override):

| Run | Change | Flags | Collisions | Stall decisions | Result |
|---|---|---|---|---|---|
| goal-ramp-05 | before these rules | 1.54% | 0 | 5 | |
| goal-ramp-07 | rules 1-3 (order kept 1 s) | 0.46% | 0 | 0 | |
| goal-ramp-09 | + rule 4 | 0.33% | 0 | 0 | |
| goal-ramp-11 | + rule 5 | 0.42% | 0 | 0 | stopped at 115.3 s: odometry error |
| goal-ramp-12 | + odometer guard | 13.1% by the end | 0 | 1,634 | stopped at 266.9 s (below) |
| **goal-ramp-13** | + deck seam and hold fixes | **0.32%** (231 of 71,744) | **0** | **0** | **full 300 s** |
| **goal-ramp-15** | + conflict point at 34 m (below) | **0.64%** (458 of 71,759) | **0** | **0** | **full 300 s** |

Runs 11 and 12 stopped on the same spot, (−45, −253), where the ramp deck lies over the main road's deck. Three
faults there, all fixed:

- **A step between two decks** (`traffic/smooth_road.py` `merge_overlap_dz`, `scripts/build_la_smooth_road.py`).
  The ramp deck sat up to 1.3 cm below the main deck in the model and 1.45 cm in the first rounded build, so the main
  deck's edge was a lip facing ramp cars. A car held short of the conflict point and then crawling along that edge
  pressed a tyre against it: full drive torque, 0.2 m/s, for 80 s (agent_14), and the queue behind it backed up.
  The rounded build now puts the ramp deck into the main deck's plane over the overlap (weight 1 from 30 m before
  J, none from 40 m). Largest step across the overlap: 1.45 cm → 0.42 cm (at the taper's end). The ramp's outer
  edge rises up to 4.8 cm (cross-slope change ≤ 0.8%). The original model is unchanged; it still has the 1.3 cm step.
- **Rolling back under a zero command** (`scripts/live_physics_server.py`). Each 0.1 s decision's reference speed
  started at the measured speed, so a car drifting back at 8 cm/s was asked to keep drifting, and a command a hair
  over 0 kept the hold brake off. The reference now starts at no less than 0, and commands within 0.001 m/s² of 0
  are 0.
- **SUMO odometry** (`traffic/live_physics.py`). A physics car's SUMO odometer can step back by millimetres when a
  tiny forward move is mapped to the junction's internal lane; drops of up to 5 cm are held and counted. Run 13: no
  drop at all; the largest roll-back held was 1.1 mm.

Run 13 in full: 0 collisions, 0 stall decisions, no wheel off the road, the SUMO shadow exactly at the physics pose,
lateral error p95 3.8 cm (max 12.9 cm), |jerk| p95 1.05 m/s³, 4 decisions (0.4 s) of a car of ours stopped with no car
within 50 m ahead (agent_16 on the junction's main lane at 121 s, giving way), 13 hard brakes of ours. 0.31× real
time.

**Not fixed: SUMO's cars brake hard behind a late merge.** In run 13, SUMO's own main-road cars braked at 9 m/s²
(SUMO's emergency braking) three times (64.5, 141.5 and 255.6 s), each just after a ramp car of ours entered the
junction lane in front of it; no contact. The SUMO-only checks of this driver show the same, 0 to 4 per 300 s run,
so it is the driver, not physics. At 64.5 s the record shows why: agent_23's slot between two SUMO cars was closing
as the main lane slowed into a queue (its plan's start acceleration rose 0.9 → 2.2 m/s²), 22 m before the conflict
point it found no slot, the hold rule fired, but v05's comfort band (±0.3 m/s² per 0.1 s) let it brake only gently and
it rolled onto the junction lane. Candidate fixes: drop a slot earlier once its plan needs much more than at first,
and let the hold brake past the comfort band.

## The conflict point moved from 25 m to 34 m (visual check, December 4)

Frames of run 13 (rerun with stills as goal-ramp-14-frames; the run is deterministic and its counts match) showed
cars passing a ramp car of ours that was holding near the conflict point as if through it (agent_11 at 103.2 s,
agent_0 at 134.7-135.2 s). Nothing in the counts showed it: no collision, no flag. Part of what the frames showed was
a drawing fault found later (below: background cars drawn on the merge's junction); the side clearance itself was
measured on the corridor's own cars in SUMO, so the finding and the fix stand. Measured on the corridor
network's lanes, the ramp's junction lane `:n1_0_0` and the main road's `:n1_1_0` are this far apart (centreline to
centreline) by distance along `:n1_0_0`:

| Along `:n1_0_0` (m) | 0 | 4 | 8 | 12 | 16 | 20 | 24 | 28 | 32 | 36 | 40 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Apart (m) | 4.12 | 3.62 | 3.13 | 2.66 | 2.18 | 1.75 | 1.36 | 0.97 | 0.63 | 0.41 | 0.19 |

At 25 m before P (18.3 m along) they are about 1.9 m apart: no room between two 1.9 m-wide cars, so a ramp car
holding short of that point can still be inside the passing stream's width. At 34 m (9.3 m along) they are 2.9 m
apart, about 1 m between cars. SUMO checks, 300 s each, side clearance measured every step between a car on
`:n1_0_0` and one alongside on `:n1_1_0` (`outputs/live-loop/la-side*`):

| Conflict point | Runs (corridor cars, seed) | Least side clearance | Steps under 0.5 m | Ramp trips stopped | Collisions |
|---|---|---|---|---|---|
| 25 m | 24/1, 36/1, 51/1 | 0.01, 0.41, 0.06 m | 114, 7, 12 | 6/21, 3/16, 4/20 | 0 |
| 34 m | 24/1, 36/1, 51/1 | 1.67, 0.94, 1.31 m | 0, 0, 0 | 1/19, 9/22, 2/18 | 0 |
| 34 m | 24/2, 36/2, 36/3, 51/2 | 1.23, 1.28, 0.96, 1.15 m | 0 | 6/21, 2/19, 2/21, 6/15 | 0 |

`conflict_m` is now 34. Stopped ramp trips do not change on the whole (13 of 57 at 25 m, 28 of 135 at 34 m; per seed
better at 24 and 51 cars, worse at 36), and SUMO's own emergency brakes stay at 0-4 per run.

Physics with 34 m, goal-ramp-15 (same settings as run 13): 458 of 71,759 decisions flagged (0.64%, run 13 0.32%),
0 collisions, 0 stalls, 1 SUMO emergency brake (run 13: 3), 29 hard brakes of ours (13). The extra flags are at the
new hold point, (−40, −240): 165 there against none in run 13, 220 of all flags at under 1 m/s. 68 of them are a car
standing still asked for −0.3 m/s² (it stays at 0, which is what SUMO would do too, and is flagged); the rule was left
as it is. Cars of ours stopped with no car within 50 m ahead in their lane: 43 decisions (4.3 s in all), 35 of them
agent_5 holding on the junction lane at 207-229 s while the main road ran; run 13 had 4. The SUMO shadow's odometer
was held 221 times (largest 4.8 mm; run 13: 16, 1.1 mm).

Chase frames of run 15 (goal-ramp-15-frames, identical counts; five ramp trips that stopped):

- **Background cars drove through the merge (drawing fault, live window too).** The scene hides the whole-model
  background's cars on the corridor's ways, but not on that network's own junction lanes, and its Adams junction
  (`:n27_0_0`, 43.3 m) lies exactly on the corridor's merge. Its cars were drawn driving through the policy's merge
  without seeing its cars (agent_8 at 140.5 s: a box on top of it). `LaPolicyLoop._hidden_road`
  (`traffic/la_live.py`) now also hides the junction lanes leading into or out of a corridor way (13 junction
  edges; a 3.2 m pass-through lane at n107 that touches no corridor way stays drawn). SUMO check, 200 s: what is
  still drawn within 25 m of the merge is on other roads 10 m or more away.
- **Stop-go side by side (driving, not fixed).** agent_2 on the main road's junction lane stopped beside agent_5,
  which held on the ramp's with no slot (216-218 s, 30 m free ahead of agent_2); agent_5 then crept stop-go for 8 s.
  The pair rule makes the car nearer the shared lane lead, and the holding ramp car was nearer. Tried: a holding ramp
  car never leads. SUMO checks (`outputs/live-loop/la-hold34-*`, 3 runs finished) were worse: stopped ramp trips
  3/17, 15/21, 11/20 against 1/19, 6/21, 2/19 without it, hard brakes of ours up to 156 from 74. Removed.
- A box seen against the back of agent_2 at 217.0 s is most likely the nearer car hiding it from the raised camera;
  not verified (the frame run does not record background positions).

Also seen in the frames, not driving faults:

- Background boxes on the median barrier: the physics server drew every background car within 4 m of a corridor lane
  at the corridor deck's height, so cars on the street level beside the raised deck (3.3 m away, 6.6 m lower) were
  drawn on the barrier. Fixed in the stills only (`BACKGROUND_LEVEL_M`, `scripts/live_physics_server.py`); the live
  viewer already used each car's own road height.
- Black streaks between decks and crumpled barrier pieces at the gore: the same in the original model.
- A faint ghost car and green patches near the overhead signs: few render passes, not a car.

## Not done

- No benchmark score. The driver was checked only on the live scene.
- Only the Adams ramp (a yield entry) was exercised. I-110's lane end is a lane change, untouched.
- SUMO's own cars do not yield to ours; the planner allows for that only by its gaps (and the late-merge case above).
- Physics checked on one seed (seed 1) and one corridor (Adams). Other areas of the LA model (the loops, the centre)
  have not been driven in physics.

## Files

New: `traffic/ramp_driver.py`, `tests/test_ramp_driver.py`. Changed: `experiments/hivemind_pool.py` (registration),
`traffic/live_loop.py` (`DRIVER`; the per-car log now says `physx` or `sumo` per car and step), `traffic/la_live.py`
(the health line names the driver in use), `traffic/live_carlog.py`, `traffic/live_physics.py` (odometer guard, bias
carry option), `scripts/live_physics_server.py` (hold fixes, `--bias-start`), `scripts/live_physics_smoke.py`
(frame sequences), `traffic/smooth_road.py` and `scripts/build_la_smooth_road.py` (merge overlap).
