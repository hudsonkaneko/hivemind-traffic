# Travel time to goal v01: goal legs and the delay metric on the LA sandbox

December 10-11, 2026 (America/Los_Angeles). Branch `claude/project-thread-todnd7`, from `2026-12-03-la-live-loop`.

## Asked

The user: the paper needs a metric, and the time a car takes to reach its goal point is a good one. Then "start a new
branch that basically is for implementing the backend for the travel time to goal metric. it should add the target
points, keep track of every datapoint thats necessary", and "dont stop until the hivemind cars all have the
capability to receive randomized normalized goal points that they work towards, changing lanes etc. once they get to
that point they should receive another one and the data should be logged according to the document brief". Scene:
"the 110 loop with the central bits and the 4 loop around return loops", the LA sandbox (`traffic/la_sandbox.py`).
The spec is the metric section of the design plan "Hivemind intent negotiation: design plan v01" (Claude Doc).
Implement in steps, each with a pass mark set up front.

This is the backend and Phase 0 (the B0 baseline) of that plan. No negotiation logic is built here.

## What was built

- `traffic/goal_legs.py`: the goals, the routing to them, and the log.
  - `RoadMap` holds the circulating ways of the network (exit and entry stubs are left out, so every goal can be
    reached and left), with lengths, speed limits and junction lanes, and finds fastest and shortest routes.
  - `GoalSequence` draws car i's goal k from (seed, car, k) with its own random generator. Goal 0 is drawn from
    the car's start place and goal k from goal k-1, so the sequence is the same in every run of the seed, whatever
    the cars do. A goal is a point on a way (at least 20 m from either end, on a way of at least 60 m), drawn
    uniformly over the road by length, and kept when its shortest route is 2 to 8 km. There is no standard distance.
  - `GoalLegs` routes each goal car by the fastest way to its goal (with 12 random ways after it, so SUMO never ends
    the route there) and starts the next leg on arrival. It logs every leg and integrates every car's lost time each
    step. Free-flow time is fixed at the start of the leg: the fastest route, each way driven at min(speed limit ×
    the car's speed factor, its top speed), junction lanes included.
  - Missed split, SUMO drivers: the car stands (< 1 m/s) within 100 m of the end of a lane that does not lead to its
    route's next way. It is routed on by the way its lane leads to, then by the fastest way back to the same goal,
    and the miss is counted. No teleport, no failure.
  - Missed split, policy cars (`early`): the environment needs a policy car's route to follow its lane's links, so
    the route is set with `SandboxGraph.lane_route`, keeping to the goal route wherever the lane leads that way. A
    car that drives onto a way off its goal route has missed the split, and it gets the fastest way back (counted).
  - Notice (December 11): a goal leaves room for the lane changes its route needs. From the goal's origin to the
    end of the route's first way with a choice of next ways there must be at least 1,000 m + 500 m for each lane
    that the worst-placed lane there has to cross. The goal itself must also not sit so near a split that the next
    goal could not give that notice. The rule depends only on the origin and the road, so pairing holds. It applies
    in both driver modes and is set with `--goal-notice BASE LANE` or `off`. The distances come from the
    route-following layer's thread: it asks 1,500 m + 500 m a lane ahead and still fails 16 to 18% of needed changes
    in dense traffic, waiting on the 1.5 s gap rule. A shorter notice would build misses into the draw. Draws that
    break the rule are redrawn, about 10 per goal. A goal that meets the rule in none of 400 draws takes the draw that
    falls least short (`goal_fallbacks` in run.json): 67 of 1,600 in an offline check, 48 of them leg 0, whose origin
    is the car's start place, so they're in the warm-up. To check the distances, each leg logs its first split's
    notice and lanes to cross (`first_split_notice_m`, `first_split_lanes`) beside its misses, so the share of
    missed legs can be read against notice.
  - Policy-car routes use only the way-to-way steps that the lanes policy cars keep to (`SandboxGraph.going_on`)
    can make. 11 steps of the circulating network are made only by the lanes they keep off, and routing over them
    sent a car that was in the right lane the other way: about half the misses left after the route-following
    layer, as that thread traced. Goals for policy cars are drawn on the 109 of 117 ways that can all reach each
    other by those steps. Probe (600 cars, 20% policy cars, rule driver with no layer, 2.5 min, seed 1): 0 routes
    over those steps, 0 start failures, 0 collisions, 0 teleports.
  - Accessors for a behaviour layer (intent negotiation, route following): `hive`, `goal(car)`, `route(car)`,
    `plan_ahead(car, edge)`, `leg(car)`, `lanes_ahead(car)` (SUMO's best lanes on the goal route),
    `reroute(car, via)`, `count(car, key)` (requests made and received go to the leg row), `listeners`.
- `experiments/goal_legs_run.py`: one sandbox run. `--driver sumo` (default) makes a seeded `--share` of SUMO's cars
  the goal cars, the same draw as the chain-formation runs. `--driver policy` uses the sandbox's policy cars, and
  `--driver-hook` installs another policy driver (e.g. the learned one on `d10-wide-policy`). `--behaviour` is
  `none` (B0), `sumo-eager` (a plumbing check, not hivemind: lcStrategic 4, lcCooperative 1 for goal cars), or
  `module:Class` for a layer.
- `experiments/goal_legs_report.py`: the paired report, hivemind on against off, by seed.
- `traffic/la_sandbox.py`, `loop_tick`: an optional `committed` set (the sandbox's own route choices leave those
  cars alone; the same line as the chain-formation branch) and an optional `goal_plan` that a policy car's replanning
  keeps to. Both are off unless a layer sets them.
- `tests/test_goal_legs.py`: 8 tests on a small network of their own.

## Definitions (the plan's)

- Leg: one car's trip from receiving a goal to reaching it.
- Delay = travel time − free-flow time. Travel time index (TTI) = travel time / free-flow time.
- Lost time, every car, every step: dt × (1 − v / v_free), with v_free = min(lane's allowed speed × speed factor, top
  speed). This gives regular cars a delay figure (seconds lost per km), and summed over all cars, the total delay.
- Warm-up 120 s: legs that start in it are logged but not counted. A leg counts only if it starts early enough to
  finish at 3× its free-flow time before the run ends. A counted leg still open at the end is kept at its delay so
  far, as a lower bound (status `unfinished`). Every leg is a row and nothing is dropped.
- Paired report: legs are matched by (car, leg number) and compared only if they count in both runs, and a
  mismatch of goals is an error. The unit is the seed: one paired difference per seed and figure, with the mean,
  sd and 95% t interval across seeds. Figures: median, p90 and mean delay; TTI median and p90; missed-split rate;
  unfinished legs; goals per car-hour; total lost time of all cars; regular cars' delay per km; delay by route
  length (under 2, 2-5, over 5 km).

## Output of a run

`legs.csv` (one row per leg: car, kind, leg, goal, start and end time and place, status, counted and why not,
travel, free-flow, delay, TTI, route length, distance driven, speed factor, lane changes, missed splits, reroutes,
teleports, lost time, the least notice of a missed split (metres driven on the route it missed: a goal drawn just
before a split it needs gives little notice), requests made and received, the route), `cars.csv` (per car: time, distance and lost time in
the measured window, delay per km, lane changes, legs), `samples.csv.gz` (every car every second: time, way, lane,
position, speed, odometer, enough to recompute everything), `goals.json` (every goal drawn), `run.json`.

## Steps and pass marks

| Step | Pass mark | Result |
| --- | --- | --- |
| 1. Goals fixed by seed, car, leg | the same goals with the behaviour on and off | pass: 0 of 1,702 shared goals differ (seed 1, none vs sumo-eager) |
| 2. Route to goals, new goal on arrival | 0 reroute failures, 0 teleports | pass: 0 and 0 (2,000 cars, 600 goal cars, 2 seeds, 4 runs); 1,143 to 1,190 arrivals a run in 12 min |
| 3. Calibration | lone car on the empty sandbox: TTI 1.00 ± 0.02 | pass: 1.007 and 1.008 (two arrived legs; small network test: within ± 0.01) |
| 4. A/A pairing | two runs of the same seed and driver give identical logs | pass: legs.csv, cars.csv and all position samples byte-identical |
| 5. Leg coverage | at least half of the legs started after the warm-up are counted | fails at 10 measured minutes (measured 9.4 to 11.5%); estimated 65% at 30 minutes, so the runner's default is now 30 measured minutes and the report warns under 50% (see "Coverage") |
| 6. Policy-car mode | runs clean; misses counted and rerouted | pass: 600 cars, 60 policy cars (rule driver), 4 min: 0 collisions, 0 teleports, 0 reroute failures, 45 misses, 10 arrivals |

The calibration's 0.7% is the car easing to a lower limit before it reaches the way where the limit changes, which
the free-flow time does not include. It is within the mark.

## Smoke run (2,000 cars, 30% goal cars, 2 minutes warm-up + 10 measured, seeds 1 and 2)

`sumo-eager` vs `none` (B0): a plumbing check that two drivers that differ give a report, not a hivemind result.

- Paired counted legs: 123 (seed 1) and 104 (seed 2).
- B0 delay median 44.9 and 33.7 s, p90 170.6 and 100.9 s, TTI median 1.36 and 1.31. Over all arrived legs of a
  run (counted or not) the TTI median is 1.32 to 1.34. **The plan's Gate 1 asks whether B0 is within about 3% of
  free flow. At 2,000 cars it is about 30% over, so there is time to win at this density.** One density and two
  seeds: a description, not a result.
- Missed-split rate in B0: about 4% of legs.
- sumo-eager − none: no difference beyond seed noise on any figure (2 seeds).
- About 107 ms a step with 2,000 cars, 13 min a run.

**Coverage, the finding of the smoke run:** only 9.4 to 11.5% of the legs started after the warm-up count. The
median free-flow time of a leg is about 210 s, so under the 3× rule a leg must start about 10 minutes before the end,
and 10 measured minutes leave almost nothing. The legs that do count are the short ones, which biases the result.

Expected share counted against the measured window. Legs start evenly over time, with the free-flow times of the
3,533 smoke-run legs, and a leg counts over a share max(0, W − 3·ff) / W of the window. This estimate gives 12.2%
at 10 minutes, against 9.4 to 11.5% measured:

| measured minutes | 10 | 20 | 30 | 40 | 60 | 90 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| legs counted | 12% | 48% | 65% | 74% | 83% | 89% |
| mean free-flow of counted legs (all: 210 s) | 124 s | 185 s | 197 s | 200 s | 203 s | 205 s |

**Recommended:** at least 30 measured minutes a run (the runner's default now), 40 to 60 for the paper's numbers.
At about 107 ms a step with 2,000 cars, a 30-minute run (plus 2 minutes of warm-up) takes about 35 minutes of wall
time on one core; the plan's 10 seeds per cell, on and off, is about 12 core-hours a cell. The report states each
run's coverage and warns under 50%. Per the user (December 10, 22:39 PST), the pipeline is to be ready, not the
numbers, so no long validation runs were kept (40-minute runs were started and stopped at about 17 minutes).

## What this does not do

- No hivemind behaviour: that is the intent-negotiation work, which plugs in through `--behaviour module:Class`.
- The sandbox's policy driver (rule or learned) does not change lane for its route. With goals it misses most
  splits that need a lane change, and its delay is mostly that. Making it follow its route is the separate thread
  "Make learned policy follow its route to goals" (branch `claude/project-thread-7oe3cz`, PR 117), which reads
  `plan_ahead` and plugs in as `--driver policy --driver-hook traffic.route_guard:install`; its stats go to run.json
  (`driver_hook_stats`). Its first runs on this backend (600 cars, 20% policy cars, 6 measured minutes): missed
  splits 130 without it, 58 and 66 with it (seeds 1 and 2), no contacts. The rest are refused by the driver's 1.5 s
  gap rule. On this backend with the kept-lane routes and the 1,000 m + 500 m notice (deeb9c9) and that layer at
  4067916, 600 cars, 20% policy cars, 6 measured minutes, seeds 1 and 2 (that thread's runs): missed splits 111 and
  114 without the layer, 20 and 21 with it; arrivals 65 and 61 without, 124 and 128 with; 0 contacts, 0 teleports.
- Demand-weighted goals (the plan's second goal draw) are not built yet: `GoalSequence` takes per-way `weights`,
  and no weights are passed.
- Kinematic SUMO, not physics.
