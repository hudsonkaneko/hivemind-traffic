# The live driver on other parts of the LA model (v01, December 5, 2026)

The user asked, about the live scene's ramp driver `rule:hivemind-v09-ramp` (documentation/ramp-driver-v01.md),
"so how do we know it'll work on all areas"; I proposed a Pasadena transfer test and corridors cut through the loops
and the centre, and the user answered "Yes, both". Nothing here is a benchmark run: no ledger time, no held-out row,
no gate, environment or training change. SUMO runs are SUMO only; physics runs drive 24 cars of ours with PhysX
(Isaac Sim, controller C3) and everything else with SUMO.

## The corridors

The environment drives one road shape: a one-lane ramp ending on the right lane of a three-lane road (edges sb1-sb5
and mlk_on). I listed every merge of the model's lane graph; four have that shape:

| Corridor | Where | Upstream / downstream | Ramp (+ junction lane) | Conflict point (2.9 m rule) |
|---|---|---|---|---|
| `adams` (benchmark) | CA-110 SB, Adams on-ramp | 450 / 427 m | 193 + 43 m | 34 m before P |
| `pasadena` (benchmark) | CA-110 NB, Pasadena on-ramp | 450 / 364 m | 359 + 21 m | 16 m |
| `centre` (new, live only) | I-10 WB at (322, -141), off the SE loop, descending through the stacked decks | 450 / 458 m | 219 + 46 m | 35 m |
| `nwloop` (new, live only) | I-10 EB at (-650, -51), where the NW loop's lead road hands its traffic to I-10 | 150 / 390 m | 37 + 22 m (a 55 m street ramp) | 17 m |

- The two new corridors are cut by the benchmark's own exact builder, its code unchanged
  (`scripts/build_la_live_corridors.py` adds their sites at run time; output `outputs/live-loop/la-corridors-live-01`).
  Both pass that builder's model-fidelity checks.
- The other merges are lane additions (a ramp that becomes a new lane: the loop leads and four more), left-side joins
  or one-lane connector merges. The loops' own five-lane trunks have no merge of this shape, so "through the loops"
  is the NW loop's exit, where the loop's traffic meets a street ramp.
- `traffic/la_live.CORRIDORS` names all four; `--corridor` on `scripts/live_physics_smoke.py` picks one. The new
  corridors borrow the Adams row (A1-adams-16of16) with their own network.

## Changes made on the way

1. **The conflict point comes from each merge's own lane shapes** (`traffic/ramp_driver.conflict_from_geometry`): the
   first point before P where the ramp's centreline is 2.9 m from the right lane's, rounded up to a metre. This is the
   rule behind Adams' 34 m (December 4), so Adams is unchanged. On Pasadena 16 m did better than Adams' 34 m (below).
2. **A car of ours rejoining the ramp starts no faster than it could stop by the ramp's end at 2.5 m/s²**
   (`traffic/live_loop.LiveLoopEnv._rejoin_speed`). Before, it started at SUMO's 'max'. On the 37 m NW-loop ramp
   cars put back at 17-19 m/s met cars of ours in the junction (2 SUMO collisions in 4 runs). On Adams and Pasadena
   the stopping speed is above the ramp's limit, so nothing changes there.

## SUMO (300 s per run, 24/36/36/51 corridor cars, seeds 1/1/2/1; whole-model SUMO background)

"Stopped" is a ramp trip whose slowest speed was under 0.5 m/s. Side clearance is measured between cars on the two
junction lanes that overlap along the road.

| Corridor, conflict point | Ramp trips | Stopped | Collisions | Overrides (ours) | Least side clearance | SUMO emergency brakes |
|---|---|---|---|---|---|---|
| Adams, 34 m (7 runs, December 4) | 135 | 28 (21%) | 0 | 0.00-0.15% | 0.94 m | 13 |
| Pasadena, 34 m (Adams' value) | 45 | 27 (60%) | 0 | 0.09-1.00% | 0.21 m | 0 |
| Pasadena, 15.5 m (its own; the rule gives 16) | 57 | 30 (53%) | 0 | 0.08-0.21% | 0.73 m | 1 |
| Centre, 34 m | 68 | 15 (22%) | 0 | 0.00-0.09% | 0.76 m | 3 |
| Centre, 35 m (its own, the default) | 64 | 4 (6%) | 0 | 0.00-0.06% | 0.61 m | 5 |
| NW loop, 34 m, old rejoin speed (2 runs) | 47 | 16 | 2 (one run) | 0.14-0.22% | -1.38 m (overlap) | 5 |
| NW loop, 17 m, old rejoin speed (2 runs) | 47 | 24 | 2 (one run) | 0.08-0.12% | -1.10 m (overlap) | 1 |
| NW loop, 17 m, rejoin fix (the default) | 95 | 14 (15%) | 0 | 0.00-0.19% | 0.15 m | 7 |

- **Centre:** transfers; with its own conflict point it is the best of the four.
- **NW loop:** no collision after the rejoin fix, but side passes are tight (0.15 m and 0.33 m least in two runs; 7
  steps under 0.5 m in all) and our cars brake hard often (204-306 hard brakes per run, against 23-83 on Adams).
- **Pasadena:** about half the ramp trips stop. Our driver's records show why (run la-pas15.5-36-s1): the ramp cars
  plan to reach P at the right lane's speed there, and from about 120 s the right lane near P runs at 2-8 m/s while
  the other two lanes run at 23-26 m/s. The right-lane cars of ours are held by the environment's following bound,
  by IDM behind the queue, by giving way to ramp cars, and by the side-by-side rule, which stops a main-road car in
  the junction when a crawling ramp car is level with it. On Pasadena's 21 m junction that rule covers the whole
  junction. With only about 200 ramp cars an hour, the queue is ours, not the demand's.
- Ramp cars also cruise the ramp slowly (7-10 m/s): Pasadena's ramp starts on a curve (environment target 7-10 m/s),
  and each ramp car plans behind the one ahead of it.

## Physics (300 s, 24 PhysX cars, seed 1, the model's own road; Adams on its rounded copy)

| Run | Corridor | Flagged decisions | Collisions | Stalls | Stopped with a free road (ours) | Hard brakes |
|---|---|---|---|---|---|---|
| goal-ramp-15 (December 4) | Adams, rounded road | 458 of 71,759 (0.64%) | 0 | 0 | 43 | 29 |
| xfer-pas-01 | Pasadena | 1,503 of 71,702 (2.10%) | 0 | 0 | 0 | 4 |
| xfer-centre-01 | Centre | 760 of 71,694 (1.06%) | 0 | 10 (one car, 1 s) | 28 | 30 |
| xfer-nwloop-01 | NW loop | 2,818 of 68,873 (4.09%) | 0 | 8 (one car, 0.8 s) | 55 | 172 |

Where the flags are (from the policy-car log, by corridor edge and 50 m):

- **Pasadena:** 389 in the last 34 m of sb1, 94 in the junction and 130 just past P, where the model's road drops
  from 5.7 m to 4.8 m within about 4 m (a 56% grade change in the corridor shapes); 359 in the ramp's first 100 m,
  where cars put back at 25 m/s brake for its curve.
- **Centre:** 388 just past P (a 3.5% grade break), 147 in the first 50 m of sb1 (cars just put back).
- **NW loop:** 1,596 in sb1 (the loop lead road descending 4.9 m in 101 m, a 4.5% break), 653 at sb5's start
  (a 3.5% break).
- The centre stall: agent_17 on the main road's junction lane, stopped by the side-by-side rule (its term asked
  -109 to -726 m/s²) with 178 m clear ahead, while a ramp car of ours crawled alongside (281.7 s).

So on the other corridors the flags come where they came on Adams before its road was rounded: at the model's slope
breaks. Getting them under 1% would need the same rounding there, which is a change to my copy of the model
(`highway_usd/la_10_110_smooth`, the original unchanged) and waits for the user.

## Visual check (Pasadena physics, run xfer-pas-01-frames)

The Pasadena physics run was driven again with stills on (same seed; the counts came out identical). That gave 254
stills in 12 sequences: six fixed merge views and six chase views, at 0.5 s or 1 s steps. These are rendered from
the physics run, not replays. Cars of ours are the PhysX SUVs; the corridor's own SUMO cars are drawn as boxes. I
looked at:

- merge views of agent_16 (48 s), agent_1 (186 s; its slowest merge, 0.78 m/s) and agent_17 (237 s), with agent_1's
  junction cropped and enlarged from 185 to 196 s;
- chase views of agent_6 on the ramp (117-128 s), agent_23 at its flag burst (146-151 s) and agent_17 at its jerk
  peak (166-172 s).

What they show:

- No car overlaps another, floats, sinks into the deck or crosses a barrier in any still viewed; cars stay in their
  lanes.
- agent_1's crawl looks as the data says. It waits at the gore from 185 to 191 s and enters at 192-193 s, while the
  main road's right lane next to it holds a queue of SUMO cars and the other lanes move.
- At 117.7 s an SUV beside agent_6 looked yawed about 30°. The physics log says no: every PhysX car within reach had
  its yaw equal to its direction of travel within 0.1° (agent_15, 9.9 m away: 83.3° and 83.3°). The look comes from
  the camera's angle on the curving road.
- agent_17's "jerk" sequence jumps from the main road to a curved road under a bridge between 168.1 and 169.1 s.
  The fleet events show why: the car was parked at 168.6 s and put back at the corridor's start at 168.8 s. So the
  jerk picked was a put-back, not driving.
- A dark smudge on the road in the merge views is the known render artifact with the denoiser off, not a car.
- Not looked at: the centre and NW-loop runs (no stills taken), and anything between still steps.

## What this said (before the fixes below)

- The driver itself carries over: no collision on any corridor in physics, none in SUMO after the rejoin fix.
- Open, in order of effect:
  1. The side-by-side rule stops main-road cars in short junctions (Pasadena's right-lane queue, the centre stall;
     the stop-go case left open on Adams). A first try on Adams ("moving car leads") was worse and was removed.
  2. Slope breaks on the Pasadena, centre and NW-loop roads (physics flags 1.06-4.09%).
  3. Tight side passes and hard braking on the 55 m NW-loop ramp.
  4. Cars put back at the start of a curved ramp at main-road speed (Pasadena's first 100 m of ramp).

## Fixes (December 5, later; the user: "do both work on your own until the issues are fixed")

"Both" is items 1 and 2 above: round the slope breaks of the three other corridors in my copy of the model, and fix
the side-by-side rule. As above, nothing here is a benchmark run, and the original model is unchanged.

### Rounded roads (my copy `highway_usd/la_10_110_smooth`, built for all four corridors)

`scripts/build_la_smooth_road.py` now rounds the four corridors one after another, each against the model as rounded
for those before it, by the Adams method (documentation/live-physics-smooth-road-v01.md). `--road smooth` reads each
corridor's manifest from `highway_usd/la_10_110_smooth/corridors/<id>/`. The SUMO cars in the physics scene are now
drawn on the rounded lane graph (`traffic/la_live.use_road_surface`): before, their heights came from the original
graph and were up to 3.55 m off on a raised stretch.

| Corridor | Largest slope step before -> after | Largest move | Kept as built |
|---|---|---|---|
| Pasadena | main 4.84 -> 1.12%, ramp 6.49 -> 1.11% | +0.90 m, 76 m before P | the break at -457 m (outside the driven part) |
| Centre | 4.91 -> under 1% | -0.455 m, 23 m past P | -363 m (a street meets the deck at that level); the ramp's crest |
| NW loop | 4.47 -> 1.2% | +0.30 m, 309 m past P | none |

- Checks: the deck under every lane matches the rounded profile within 2.9 mm. Across all corridors, every lane
  of every moved road was sampled every 2 m (5,180 samples) against other decks and streets. Each keeps 6.4 m or
  the model's own separation, with a worst margin of 0.6 mm. Adams' rounded profile is unchanged: its physics run
  below gives the same counts as goal-ramp-15.
- Pasadena's "5.7 m to 4.8 m in 4 m" drop (above) is in the SUMO network only. The model's deck there does not
  have it, so rounding does not touch the flags it causes at P.

### Put-back on a curved ramp

A car of ours put back on the ramp also starts no faster than the driver's own curve rule allows at the ramp's
start (`LiveLoopEnv._rejoin_speed`). That gives 12.9 m/s on Pasadena; Adams, centre and NW loop are unchanged.

### The side-by-side rule: tried, not kept

I tried a "main road first" rule. It let a main-road car that is level with a ramp car in the junction go on, and
held the ramp car instead. Four versions were run in SUMO on Pasadena and centre, each against the unchanged rule
with the same seeds.

- **Versions 1-3:** collisions or overlaps. They exposed holes in the ramp driver that only this rule triggers:
  - a ramp plan arriving several seconds later still counted as "through";
  - a ramp car held short of the point counted as through;
  - the pull-away floor overrode a ramp hold;
  - v05's rear hold and the side rule deadlocked.
- **Version 4** (with guards for all of these) had no collision. But our cars spent far longer stopped with a free
  road, and the waits got longer:

  | Corridor | Stopped with a free road, unchanged rule | With version 4 | Longest single wait |
  |---|---|---|---|
  | Pasadena | 300 | 1,741 | 19.9 s -> 91.7 s |
  | Centre | 37 | 155 | 2.4 s -> 14.2 s |
- **The hole fixes alone**, without the new rule, also raised these counts (centre 37 -> 256, Pasadena 300 -> 565).

So all of it was removed, and the side-by-side rule is as it was. The NW loop's tight side passes and Adams' main
junction stops stay open (below).

### Main-road put-back: tried twice, not kept

On the NW loop, 704 of the physics run's 792 flags come within 3 s of a car of ours being put back at the corridor's
start. That start is the loop's lead road, a curving 5% descent. Cars put back at SUMO's 'max' (median 19 m/s; 175
of 230 had a car within 3 s ahead) brake at once (median -2.6 m/s²). The flags are the controller trailing a
quickly changing brake command by 0.05-0.09 m/s².

Two fixes were tried:

1. **The first edge's curve speed** (about 20 m/s): NW-loop physics got worse, 1.11% -> 1.59% (fin-nwloop-02,
   with 186 flags from cars stopped in a queue). SUMO had 2 collision events in 4 runs.
2. **The fastest speed the driver's own following rule accepts behind the lane's last car, and its curve rule over
   150 m.**
   - SUMO, leader part, all four corridors (4 runs each): mixed. On the NW loop the least side clearance rose
     0.15 -> 0.69 m and cars moved faster on the first 120 m. On centre, ramp stops rose 4 -> 15 and
     stopped-with-free-road counts rose 37 -> 165.
   - Physics, NW loop: 1.78%. Put-back speeds hardly moved (median 18.7 m/s): the speed the driver brakes to
     after a put-back (about 16.6 m/s) is lower than my estimate of its target. The run also formed a queue at the
     junction (182 flags from stopped cars).
   - Physics, Pasadena: 0.60% against 0.46%.

Both were reverted. Single physics runs on one seed diverge in traffic after any change, so a fix here needs a
better model of the driver's target speed there, not more tuning of the put-back.

### Results with the kept code

**SUMO** (300 s per run; 24/36/36/51 corridor cars, seeds 1/1/2/1; four runs per corridor):

| Corridor | Ramp trips stopped | Main-junction trips stopped | Collisions | Overrides (ours, worst run) | Least side clearance |
|---|---|---|---|---|---|
| Adams | 14 of 78 (18%) | 42 of 230 (36 ours) | 0 | 0.15% | 0.94 m |
| Pasadena | 17 of 55 (31%; 53% before) | 12 of 275 | 0 | 0.12% | 0.99 m |
| Centre | 4 of 64 (6%) | 18 of 283 | 0 | 0.06% | 0.61 m |
| NW loop | 14 of 95 (15%) | 12 of 237 | 0 | 0.19% | 0.15 m (7 steps under 0.5 m) |

The NW loop also has 1,057 hard brakes over its four runs, against 230-360 on the others.

**Physics** (300 s, 24 PhysX cars of ours, seed 1, rounded road, controller C3; runs fin-*-01):

| Corridor | Flagged decisions | Before rounding | Collisions | Stalls | Stopped with a free road | Hard brakes |
|---|---|---|---|---|---|---|
| Adams | 458 of 71,759 (0.64%) | 0.64% (already rounded) | 0 | 0 | 43 | 29 |
| Pasadena | 328 of 71,670 (0.46%) | 2.10% | 0 | 0 | 0 | 1 |
| Centre | 327 of 71,688 (0.46%) | 1.06% | 0 | 0 | 1 | 20 |
| NW loop | 792 of 71,170 (1.11%) | 4.09% | 0 | 0 | 0 | 112 |

Leaving out each car's first 3 s after a put-back, the share is 0.12% on the NW loop, 0.15% on centre, 0.20% on
Pasadena and 0.43% on Adams. The live loop's put-back is a teleport that a real road does not have, but the 1%
mark is read on the whole run, so the NW loop misses it.

### Visual check (rounded roads)

Stills from fixed cameras, rendered from physics runs. They are not replays.

- **Pasadena, side view of the 0.90 m raise** (60-90 s, 31 stills): run pb-pasadena-01, which drove the reverted
  leader-aware put-back; the road is the kept rounded road.
- **Pasadena, view along the road** (120-150 s, 31 stills).
- **NW loop, side view at 50 m before P** (60-90 s): run pb-nwloop-01.

I looked at contact sheets every 5-10 s and at crops of 70-72 s (Pasadena) and 74-76 s (NW loop).

- Cars stay in their lanes with wheels on the deck. None overlaps another; pairs that look close are in adjacent
  lanes.
- The rounded decks look continuous.
- The NW view shows a step in a deck edge. The same view rendered on the original model at 60 s
  (nw-model-still) shows the same step, so it is the model's, not a seam from rounding.
- The first along-road stills are blurred (the denoiser is off and the view had just changed).
- Not looked at: the centre corridor, and anything between still steps.

## What this says now

- **No collisions:** none in any physics run, none in the 16 final SUMO runs.
- **Physics flags under 1%:** met on Adams, Pasadena and centre. The NW loop misses at 1.11%, all of the excess in
  the 3 s after put-backs.
- **No errors:** no failures, stalls or SUMO errors in the final runs.
- **Open:**
  1. NW loop: the put-back flags; tight side passes (0.15 m least); many hard brakes on its 37 m street ramp.
  2. Adams: frequent main-junction stops (42 of 230 trips) and 43 stopped-with-free-road decisions in physics.
  3. Pasadena: 31% of ramp trips still stop in SUMO (none in physics).
  4. The side-by-side rule itself is unchanged. The one version without collisions made stops worse.

## December 6: the open items, worked one by one (the user: "just go through them all strategically until it functions as we want then move on to the next one")

Nothing here is a benchmark run: no ledger time, held-out row, gate, environment rule or training. The original model
is unchanged. SUMO runs are 300 s with whole-model SUMO background. Physics runs are 300 s with 24 PhysX cars of
ours, controller C3, the rounded road and seed 1 unless named.

### What changed (kept)

- **Placement wheel spin** (`scripts/live_physics_server.py`): a car put on the road now has its wheels spinning at the
  tire slip it holds under its first command. The fit is slip = 0.0977 x (command + g sin(pitch) + bias/mass) -
  0.0042, from 21,510 decisions of run spin-diag-01. Placed at zero slip, the wheels gave their spin into the car in
  the first decision, and 68-88% of first decisions after a placement were flagged. Centre went from 0.46% to 0.26%
  (slip-centre-01), and first-decision flags from 157 to 0.
- **Through cars** (`traffic/ramp_driver.py`, `_yield_term`): a car of ours gives way to a ramp car driving through
  only until that car's rear has cleared the conflict point.
- **Side-by-side order** (`_alongside`, `side_switch_m` 2.5 m): past the point, a pair within 2.5 m of level keeps
  the order it had. The nearer-goes-first rule flipped the order back and forth and gave 6 NW collisions (rq1).
- **Urgent braking** (`_urgent`): when the side or yield term asks for hard braking, braking builds by 1 m/s^2 per
  decision instead of 0.3. This applies only to a moving car (3 m/s or more). Applying it to all terms raised hard
  brakes by about 40% and held a stopped ramp car for 56 s.
- **Reachable plans** (`_reach_cap`): a ramp plan never needs more speed than the ramp's limit lets the car reach
  before the lane ends. A plan over 20.1 m/s on Pasadena set off a chain of brakes (ua).
- **Holds short of the point:**
  - with no slot, a car holds `hold_short_m` (1 m) short of the 1 m "past the point" zone (an Adams collision, ub);
  - a car inside that zone whose slot is more than 0.5 s away holds instead of driving through (two centre
    collisions, uc and ud).
- **v3's pull-away floor against the no-slot hold** (`_held`, `hold_go_s` 4 s): v3 asks at least 0.6 m/s^2 of a car
  that has stood 1 s with a free road. It does not see this layer's hold, so a held ramp car crept into the
  through zone 2.5 s ahead of a car at 20 m/s and was hit (fz-nwloop-24-s1, 241 s). The hold now beats the floor
  while the next main-road car is due at the point within 4 s.
  - Holding always gave stops of up to 32 s.
  - Letting the side and plan terms beat the floor too gave stops of up to 198 s, with two cars each waiting for
    the other.
- **A stopped car pulls away** (`_pull_away`): a stopped car that no term holds asks at least 0.25 m/s^2. v12's band
  anchors on the measured acceleration, which on a stopped PhysX car is noise. One Pasadena car on the 5.5%
  downgrade cycled between pulling away and braking for 20 s with the road clear (fix2-pasadena-01, agent_20,
  145 stalled decisions).
- **No over-braking at a stop:** a car never asks for more braking than its speed allows in one decision. In
  slip-nwloop-01, 254 flags were on stopped cars asking -0.3.
- **Put-back on the main road** (`traffic/live_loop.py`, `_rejoin_place`): a car is put back on the freest lane, at
  the speed its curve and the car ahead allow. Lanes already given to a car waiting to be placed are skipped. Two
  put-backs on one lane in one tick had left 3.25 m between them at 21 m/s.

### Tried and removed

- **Move-over** (a car of ours on the right lane moves left for the ramp):
  - The environment's lane-change rule blocked 4,168 of its decisions on Pasadena (`lane_gap`,
    `projected_maneuver_gap`); 3 went ahead.
  - Its lane changes on the NW lead road crashed a physics run (fix2-nwloop-01, 113 s, "distance_m must be monotonic
    route odometry").

### SUMO, final code (32 runs, batch fh: per corridor, 24 corridor cars with seeds 1 and 3, 36 with seeds 1-4, 51 with seeds 1 and 2)

| Corridor | Ramp trips stopped | Main-junction trips stopped | Collisions | Overrides (worst run) | Stopped, free road | Hard brakes | Least side clearance |
|---|---|---|---|---|---|---|---|
| Adams | 43 of 142 | 37 of 525 | 0 | 0.05% | 1,284 | 401 | 0.89 m |
| Centre | 28 of 140 | 22 of 543 | 0 | 0.04% | 653 | 420 | 0.86 m |
| NW loop | 87 of 137 | 34 of 501 | 0 | 0.08% | 1,537 | 912 | 0.28 m (2 steps under 0.5 m) |
| Pasadena | 37 of 130 | 24 of 568 | 0 | 0.06% | 915 | 644 | 0.68 m |

The same 8 seeds with the morning's code (batches ue and uv) had:

| Corridor | Collisions | Stopped, free road | Ramp trips stopped |
|---|---|---|---|
| Adams | 0 | 611 | 39 of 136 |
| Centre | 0 | 269 | 23 of 143 |
| NW loop | 0 | 251 | 65 of 167 |
| Pasadena | 0 | 496 | 37 of 130 |

The morning's rules still had the creep-in collision: with `_held` off, NW seed 24-s1 collided (batch h0, 4 collision
steps). The A/B, 4 runs per corridor:

| Arm (stopped with a free road) | Adams | Centre | NW loop | Pasadena | Collisions |
|---|---|---|---|---|---|
| `_held` off (h0) | 239 | 152 | 160 | 160 | 4 |
| `_pull_away` off, `_held` always (s0) | 860 | 566 | 1,018 | 206 | 0 |
| Both rules, `_held` always (first 4 seeds of fg) | 747 | 448 | 1,035 | 411 | 0 |

So the safety fix costs waiting: ramp cars wait at the lane drop for a gap instead of creeping in.

### Physics, final code

| Run | Flagged decisions | Before today (fin-*-01) | Collisions | Stalls |
|---|---|---|---|---|
| Adams, fix5-adams-01 | 269 of 71,706 (0.38%) | 0.64% | 0 | 0 |
| Centre, fix5-centre-01 | 111 of 71,704 (0.15%) | 0.46% | 0 | 0 |
| Pasadena, fix5-pasadena-01 | 187 of 71,700 (0.26%) | 0.46% | 0 | 0 |
| NW loop, fix5-nwloop-01 | 1,366 of 64,811 (2.1%) | 1.11% | 0 | 30 |
| NW loop, seed 2, fix5-nwloop-02 | 1,971 of 58,417 (3.4%) | - | 0 | 71 |

- **The NW loop's excess is its merge queue.** Most late flags are cars pulling away in the queue at (-700, -100).
- **The queue backs onto the put-back area.** The physics fleet falls to 19-20 cars (seed 1) and 14 (seed 2), since
  put-back cars wait for room.
- **It is not the pull-away rule:** with that rule off, seed 1 gave 2.03% (s0-nwloop-01).
- **It is the merge's capacity:** NW ramp trips stop in 64% of trips in SUMO too. The merge is a lane drop with no
  acceleration lane. Our cars hold most of the right lane near it and cannot move left, because the environment's
  lane-change gap rule blocks it.

### Visual check (NW loop queue, physics run fix5-nwloop-frames)

The final NW physics run was driven again with stills on. It used the same seed, and its counts came out identical
at 230 s. The stills are rendered from physics, not replays. I looked at:

- **A fixed side view of the merge** (-698, -100), 180-232 s every 1 s, on a contact sheet every 8 s. Cars stay in
  their lanes with wheels on the deck, and no two overlap.
- **A chase of agent_13**, 224.5-235.5 s every 0.5 s (the car with the run's 30 stalled decisions at 227-230 s).
  - It shows the queue: cars of ours crawl at 0-1 m/s in the right lanes while the next lane moves at 11-12 m/s.
  - At 226.5 s agent_8 passes the crawling agent_14. The still makes them look almost touching.
  - Measured, the bodies are 1.75 m apart, steady from 225.9 to 227.6 s, and each car is within 1 mm of its lane's
    centre. The tight look is perspective.
- **Not looked at:** the other corridors' final runs, and anything between still steps.
