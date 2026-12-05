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

## What this says

- The driver itself carries over: no collision on any corridor in physics, none in SUMO after the rejoin fix.
- Open, in order of effect:
  1. The side-by-side rule stops main-road cars in short junctions (Pasadena's right-lane queue, the centre stall;
     the stop-go case left open on Adams). A first try on Adams ("moving car leads") was worse and was removed.
  2. Slope breaks on the Pasadena, centre and NW-loop roads (physics flags 1.06-4.09%).
  3. Tight side passes and hard braking on the 55 m NW-loop ramp.
  4. Cars put back at the start of a curved ramp at main-road speed (Pasadena's first 100 m of ramp).
