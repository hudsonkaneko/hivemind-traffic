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

- **The route's lanes** (`RouteLanes`): for a car's lane and its ways ahead (3,000 m), the fewest lane changes that
  drive the route, counted over every way ahead: a change may be made on the car's own way or on a later one that
  has room for it (400 m a change; a shorter way only when nothing else drives the route). From that, what the car
  needs: how many changes come first, on which side, and the metres to the end of the way by which they must be
  made. Dead-end lanes (those outside `SandboxGraph.going_on`: exit-only lanes and the ramp stubs that feed them)
  are used only when no other lane drives the route.
- **Lane command** (`RouteGuard.lane`): within 1,500 m plus 500 m per change of that point, the lane command is the
  route's side. A change that would leave the car with more changes to make, within 2,500 m of where the next is
  due, is cancelled. Otherwise the driver's own command stands.
- **One car per lane and place at a step** (`RouteGuard._claim`): a car is not given a lane that another car asked
  for at the same step within 1.5 s of travel (30 m at least). The environment checks the cars in the lane a change
  goes to, not a car two lanes over starting into the same lane at the same step.
- **Finding a gap** (`RouteGuard.apply`): when the environment refuses the change for the cars beside it, the
  acceleration request is changed: ease off (-1 m/s², -2 within 250 m) while a car beside or ahead in that lane is
  in the way, down to 4 m/s (8 when late) under that lane's speed and never under 8 m/s; hold speed while a faster
  car right beside it passes; otherwise ask for at least +0.8 m/s² to match or pull ahead of the car behind. With
  a policy car level with it in that lane (within 6 m), one of the two (by name) asks for more and the other eases.
- **Nothing in the environment changes.** Every change still has to pass its 1.5 s gap rule and its projected-gap
  rule, and its limits on the acceleration request apply after the layer.
- `RouteTeacher` wraps a driver and keeps its call, `decide(env, agent, ceiling)`. `install(box)` is the driver hook
  for the travel-time run (`--driver policy --driver-hook traffic.route_guard:install`, PR 115): there the car's
  plan is read from `env.goal_plan`. `RouteGuard.why[car]` holds what the layer last made of a car's route.

## Pass marks, set before the runs

Missed splits at most 5% of the splits that need a lane change; no contact; hard braking (policy car-steps at
-4.5 m/s² or harder) at most 1.25 times the run without the layer; mean speed within 2 mph of it.

## Measured

600 cars, 120 of them policy cars, 6 minutes, one run per cell, commit 4067916. In this module's own scene each
policy car keeps a route drawn at every split as SUMO's cars draw theirs; a split is missed when the car is still
outside the route's lanes with under max(40 m, 2 s of travel) left.

| Own scene | Missed splits | Changed lane and followed | Contacts | Hard-braking steps | Mean speed |
|---|---|---|---|---|---|
| no layer, seed 1 | 20 | 0 | 0 | 685 | 45.9 mph |
| layer, seed 1 | 6 | 27 | 0 | 660 (0.96x) | 46.3 mph |
| no layer, seed 2 | 23 | 6 | 0 | 579 | 47.1 mph |
| layer, seed 2 | 7 | 36 | 0 | 577 (1.00x) | 46.3 mph |

In the travel-time scene (`experiments/goal_legs_run.py` at deeb9c9 of PR 115: 20% policy cars, 60 s warm-up, goals
2 to 8 km away, routes over kept lanes only, a new goal leaves 1,000 m plus 500 m a lane before its first split; a
split is missed when the car drives onto a way off its goal route):

| Travel-time scene | Goal legs | Arrivals | Missed splits | Contacts | Hard-braking steps |
|---|---|---|---|---|---|
| no layer, seed 1 | 185 | 65 | 111 | 0 | 679 |
| layer, seed 1 | 244 | 124 | 20 | 0 | 792 (1.17x) |
| no layer, seed 2 | 181 | 61 | 114 | 0 | 605 |
| layer, seed 2 | 248 | 128 | 21 | 0 | 650 (1.07x) |

- **The safety marks are met at 20% policy cars**: no contact, no teleport, hard braking 0.96 to 1.17 times the run
  without the layer, mean speed within 0.9 mph.
- **The missed-split mark is not met.** Own scene: 6 of 33 and 7 of 43 splits that needed a change (18% and 16%),
  against all of them without the layer. Travel-time scene: 82% fewer missed splits on both seeds, about twice the
  arrivals, 19 of 244 and 19 of 248 legs with a miss (8%).
- **Why it still misses, own scene (seed 1, each decision the layer asked for a change):** 16,820 decisions; 64
  accepted at once; 11,167 refused for the gap beside the car (the 1.5 s rule, with SUMO's cars following at 0.8 to
  1.6 s); 9,343 refused by the environment's merge-speed rule (a required lane change waits until the car has
  matched the merge target speed for 4 s, or is within 15 s of the lane's end). That second rule does not apply in
  the travel-time scene, where the car's SUMO route follows its lane.

## What was wrong on the way, and how it was found

- **Commands only (first version):** about 99% of requests refused, 2 of 4 needed splits missed in a 1-minute test.
  Hence the gap seeking.
- **The layer went silent (commit 96a5080, the first one reported):** the route's lanes were worked out as one
  unbroken chain of lanes over the 3 km ahead, and where the route needed a change on a later way the layer found
  "no lane drives the plan" and did nothing. The cooperation thread's trace showed 13 of 15 misses with no request
  in the 20 s before; reproduced here as 12 of 14. The remaining misses had been put down to the gap rule in the
  travel-time scene without a count: that was a guess, and wrong for most of them. Fixed by counting changes over
  the whole route (ebef05d).
- **A contact (ebef05d, travel-time scene, seed 2, 2.4 s into the run):** two policy cars changed into the same lane
  from both sides at one step and touched; the two then stood. Fixed by the one-car-per-lane-and-place rule
  (4067916). No contact in the six runs at 4067916 above, nor in the nine cells of the integration thread's smoke run (0, 25 and
  50% policy cars).
- **Two cars level, each needing the other's lane (integration run at 25% policy cars, seed 1, 39.9 s):** both
  eased off at the same rate and stayed level for over 4 s; the environment's neighbour scan then missed the level
  car through rounding (fixed by the integration thread in the shared interface) and the two touched. On this side:
  the tie-break above (commit after 4067916). It is checked only by a 1-minute run at 50% policy cars (no contact,
  no error); the tables above are from 4067916, before it.
- **Routes over lanes the policy cars keep off (the scene's side):** 11 way-to-way steps among the circulating ways
  are made only by dead-end lanes. Goal routes used them; the sandbox then sent the car the other way and the scene
  counted a missed split, with the car in the correct lane (6 of 13 misses in a traced run). Fixed in PR 115, as was
  the notice a new goal leaves.

## Not done, not claimed

- One run per cell, 6 minutes; the own scene has 33 to 43 splits a run that need a change, so the shares are rough.
- **Hard braking at higher shares of policy cars is not settled.** The integration thread's smoke run (300 cars,
  3 minutes, seed 1, layer on, cooperation off) counted 1.71 against 1.28 hard-braking steps per 1,000 policy
  car-steps at 25% policy cars and 1.26 against 0.64 at 50%: 1.3 and 2.0 times the plain driver, over the 1.25
  mark. Its trace of 21 events found mostly a SUMO car changing into the gap 2 to 5 m ahead of a policy car, none
  on a step where the layer's ease, hold or pull command applied. In this module's own scene the rise does not
  show (300 cars, 150 policy cars, 3 minutes, seed 1, 4067916): 1.30 per 1,000 without the layer, 1.36 with lane
  commands only, 1.21 with the whole layer. So it is particular to the travel-time scene at high shares, and its
  cause there is not found.
- The learned driver was not run with the layer. `route_of(route_lanes)` gives the two values a learned driver
  would be given (lanes to move, left positive; metres left).
- The gap rule was not relaxed. The misses that remain are changes asked for and refused; a cooperation layer (cars
  opening gaps for each other) is what would remove them.
