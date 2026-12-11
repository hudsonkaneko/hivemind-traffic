# Route following for the policy cars (December 11, 2026)

Kinematic SUMO runs of the LA sandbox, not physics. Code: `traffic/route_guard.py`, `experiments/route_guard_check.py`,
`tests/test_route_guard.py`; switches `goals` and `route_guard` on `traffic/la_sandbox.Sandbox` (both off by default).

## Why

The sandbox's policy cars had no destination: at a split a car went where its lane led and changed lane only for
speed or gaps. With a goal, that misses every split that needs a lane change, so travel time to a goal would mostly
measure the car ignoring its route. The user first asked for the learned driver (d10-wide) to be given its route as
an input and retrained, then decided for time: "i think we might need to just use the rule based policy at this
point". So the rule driver (`rule:hivemind-v20-ramp`) with a route layer on its commands is the goal-car driver. No
training was run.

## What the layer does

- **The route's lanes** (`RouteLanes`): for a car's lane and its ways ahead, the lanes from which it can drive on
  along the route without a lane change, and what the car needs: how many changes, which side, and the metres left
  before the end of the last way on which it can still change. Dead-end lanes (those outside
  `SandboxGraph.going_on`: exit-only lanes and the ramp stubs that feed them) are never a target.
- **Lane command** (`RouteGuard.lane`): within 1,500 m plus 500 m per change of that point, the lane command is the
  route's side. A change that would leave the route's lanes within 2,500 m of a split is cancelled. Otherwise the
  driver's own command stands.
- **Finding a gap** (`RouteGuard.apply`): when the environment refuses the change for the cars beside it, the
  acceleration request is changed: ease off (-1 m/s², -2 within 250 m) while a car beside or ahead in that lane is
  in the way, down to 4 m/s (8 when late) under that lane's speed and never under 8 m/s; hold speed while a faster
  car right beside it passes; otherwise ask for at least +0.8 m/s² to match or pull ahead of the car behind.
- **Nothing in the environment changes.** Every change still has to pass its 1.5 s gap rule and its projected-gap
  rule, and its limits on the acceleration request apply after the layer.
- `RouteTeacher` wraps a driver and keeps its call, `decide(env, agent, ceiling)`. `install(box)` is the driver hook
  for the travel-time run (`--driver policy --driver-hook traffic.route_guard:install`, branch of PR 115): there the
  car's plan is read from `env.goal_plan`.

## Pass marks, set before the runs

Missed splits at most 5% of the splits that need a lane change; no contact; hard braking (policy car-steps at
-4.5 m/s² or harder) at most 1.25 times the run without the layer; mean speed within 2 mph of it.

## Measured

600 cars, 120 of them policy cars, 6 minutes, one run per cell. In this module's own scene each policy car keeps a
route drawn at every split as SUMO's cars draw theirs; a split is missed when the car is still outside the route's
lanes with under max(40 m, 2 s of travel) left.

| Own scene | Missed splits | Changed lane and followed | Contacts | Hard-braking steps | Mean speed |
|---|---|---|---|---|---|
| no layer, seed 1 | 20 | 0 | 0 | 685 | 45.9 mph |
| layer, seed 1 | 4 | 13 | 0 | 744 (1.09x) | 46.0 mph |
| no layer, seed 2 | 23 | 6 | 0 | 579 | 47.1 mph |
| layer, seed 2 | 8 | 14 | 0 | 583 (1.01x) | 46.7 mph |

In the travel-time scene (`experiments/goal_legs_run.py` at 337ce49, 20% policy cars, 60 s warm-up, goals 2 to 8 km
away; a split is missed when the car drives onto a way off its goal route):

| Travel-time scene | Goal legs | Arrivals | Missed splits | Contacts | Hard-braking steps |
|---|---|---|---|---|---|
| no layer, seed 1 | 179 | 59 | 130 | 0 | 749 |
| layer, seed 1 | 215 | 95 | 58 | 0 | 752 (1.00x) |
| layer, seed 2 | 226 | 106 | 66 | 0 | 790 |

- **The safety marks are met** in every run: no contact, no teleport, hard braking 1.00 to 1.09 times the run
  without the layer, mean speed within 0.4 mph.
- **The missed-split mark is not met.** Own scene: 4 of 17 and 8 of 22 splits that needed a change (24% and 36%),
  against all of them without the layer. Travel-time scene: 58 against 130 on the same seed (55% fewer), and 61%
  more arrivals. The no-layer run of seed 2 in the travel-time scene was not made.
- **Why it still misses, own scene (counted at each decision the layer asked for a change, seed 1):** 8,962
  decisions; 33 accepted at once; 6,121 refused for the gap beside the car (the 1.5 s rule, with SUMO's cars
  following at 0.8 to 1.6 s); 5,716 refused by the environment's merge-speed rule (a required lane change must wait
  until the car has matched the merge target speed for 4 s, or is within 15 s of the lane's end). That second rule
  does not apply in the travel-time scene, where the car's SUMO route follows its lane.
- **Why it still misses, travel-time scene:** not looked into. A new goal is drawn the moment a car arrives, so some
  needed changes may come with too little road left; how many is not counted.
- Earlier versions, same own scene: commands only, no gap seeking (1-minute test, 300 cars): 2 of 4 needed splits
  missed, about 99% of requests refused. Easing off whenever blocked, starting 1,000 m before (v3): 7 and 10 missed.

## Not done, not claimed

- One seed pair, 6 minutes: about 20 splits a run need a change in the own scene, so the shares are rough.
- The learned driver was not run with the layer. `route_of(route_lanes)` gives the two values a learned driver
  would be given (lanes to move, left positive; metres left).
- The gap rule was not relaxed. The remaining misses are what a cooperation layer (cars opening gaps for each
  other) would have to remove.
