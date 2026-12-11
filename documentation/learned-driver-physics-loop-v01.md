# Learned driver: physics on the LA loop scene, v01 (closed December 10, 2026)

**Short answer.** PhysX now runs on the whole LA loop scene (`la-sandbox`, 2,000 cars, 80 policy cars) for 24 of
the policy cars, and the rule driver's 180 s run ended clean. The network's 180 s PhysX run was started and then
stopped at the user's word before it drove a step ("close out any tasks that aren't going to help with running all
2000"): it is **not done**. Everything here is at 80 policy cars; nothing says anything about 2,000 policy cars.

## What was built (new files only; no scene, driver or server file was edited)

| File | What it is |
| --- | --- |
| `traffic/loop_surface.py` | Road height on the car's own level where roads cross (`LevelSurface`), heights of named ways (`WayHeights`) |
| `traffic/loop_physics_road.py`, `experiments/loop_physics_road_check.py` | The road files for the loop and an offline check of places a PhysX car should not drive (barriers inside the body's width, a deck gap, a 13 cm step) |
| `scripts/live_physics_loop_server.py` | The physics server for the loop (the stock server with the level-aware lookup) |
| `experiments/learned_driver_physics_loop.py` | The runner: up to 24 policy cars as PhysX vehicles, every other car SUMO's (kinematic) |
| five test files | 94 tests with the learned-driver tests |

## What was run (seed 875, the 24 cars chosen so that their saved SUMO paths stay off the road check's places)

| Run | Kind | Result |
| --- | --- | --- |
| `physics-loop/ideal-rule-s875`, 180 s | CODE CHECK, not physics (SUMO only, exact commands) | 1,800 steps, no failure, no collision, 41.11 mph; scene check "no car standing" lost, the other six hold; 924.1 s |
| `physics-loop/ideal-d10-s875`, 180 s | CODE CHECK, not physics, network `d10-wide` deciding | the same, 41.05 mph; "no car standing" lost; 1,037.2 s |
| `physics-loop/smoke-rule-s875`, 8 s | PhysX for 24 policy cars, SUMO for every other car; rule driver | no failure, no collision; chassis at most 0.047 m off its own road's height; no lookup off the car's level; 178.8 s |
| `physics-loop/rule-s875`, 180 s | PhysX for 24 policy cars, SUMO for every other car; rule driver | 1,800 steps, no failure, no stop, no collision, all seven scene checks hold, 40.77 mph; 699 of 43,200 decisions flagged for tracking error (1.6%), no stall; chassis at most 0.257 m off its road's height; no entry into a road-check place; 1,591.7 s |
| `physics-loop/d10-s875`, 180 s | PhysX, network deciding | **stopped by me at t = 0.2 s** (Isaac had just started); no result |

One still of the smoke run was looked at and sent (`physics-loop/smoke-rule-s875/stills/first.png`: the PhysX
vehicle on the road, SUMO cars as boxes, labelled).

## What this does not show

- The network under PhysX on the loop: not run. At the four ramps it was (documentation/learned-driver-physics-v01.md).
- Which car stood in the two code checks, and why that check is lost there and holds in the plain SUMO runs and in
  the PhysX run: not looked at.
- One seed, 180 s, 24 PhysX cars of 80 policy cars. Policy cars following each other at 0.6 s were never driven in
  PhysX in line.
- Run time went to `physics-loop-cost.json` files, not to the learned-driver cap.
