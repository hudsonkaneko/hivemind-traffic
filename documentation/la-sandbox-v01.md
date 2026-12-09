# LA sandbox v01: one run of the whole model, policy cars all over it, a camera to fly through it

December 9, 2026. Branch `2026-12-03-isaac-live-test`. Everything here is a kinematic SUMO simulation, not physics.

The user: "work until we have a whole singular simulation that acts like a sandbox where users can fly around to
view. there should be policy cars all around the scene and they shouldn't despawn. since it's a large loop the
vehicles should just be circulating without being removed/added".

## What it is

- **One SUMO run of the whole LA model** (`highway_usd/la_10_110`, 149 ways, its four loops included). Before, the
  live scene was two runs drawn as one: the policy drove 24 cars on one 880 m corridor, where cars were taken off at
  the end and put back at the start.
- **Every car is placed once and stays.** No car is added or removed after the first step. A car whose route is
  about to run out is given more road.
- **600 cars, 80 of them policy cars**, spread over the model. Other levels can be asked for.
- **A free camera**: fly anywhere with the mouse and keyboard.

Code: `traffic/la_sandbox.py` (the run), `scripts/free_camera.py` (the camera), scene `la-sandbox` in
`experiments/live_traffic_server.py` and `scripts/live_isaac_viewer.py`.

## How to start it

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sandbox --launch-server --view free --out outputs/live-loop/sandbox

Add `--markers 2.5` to put a yellow pin over every policy car. `--total` and `--ours` change the car counts.

The scene starts in the free view (the button "Free camera" returns to it):

| Control | What it does |
| --- | --- |
| Drag with the left mouse button over the image | Look around |
| W / A / S / D | Move forward, left, back, right |
| Q or Ctrl, E or Space | Down, up |
| Shift | Four times as fast |
| Mouse wheel over the image | Change the speed |

## What "policy car" means here

- The environment is the benchmark's own class chain, built on the whole network. Its `step` runs for every policy
  car: the acceleration guard, the lane-change rule and the lane-change manoeuvres are the ones the corridor runs
  use. Neither the environment nor the driver is edited.
- The driver is `rule:hivemind-v20-ramp`, the live corridor scene's. It decides for each policy car every 0.1 s.
- SUMO moves every car (kinematic). The other 520 cars are SUMO's own drivers, routed at random.

What differs from a benchmark run:

- A policy car is told about the cars within 600 m of it, not about every car. Measured at 600 cars with 120 policy
  cars: 2 cars' commands differed by 0.1 m/s² within 0.3 s against a run that goes through every car. With every
  car in view the two runs match car for car (a test checks this).
- Policy cars keep off 47 of the 296 circulating lanes. Those lanes lead only to an exit off the model, some within
  110 m of an on-ramp, where the environment's lane-change rule cannot be met. Before this rule a policy car stopped
  at such a lane's end for the rest of a run. Four give-way ramps lie on those lanes and see no policy car. SUMO's
  cars use every lane.
- The funnel onto the south-west loop (two 4-lane roads into 5 lanes) is connected in lane order on the sandbox's
  own copy of the network. In the model's lane links three pairs of paths cross there, and SUMO's junction locked
  up. The live scene's network and the 3D model are not changed.
- Two cars touching does not end the scene. The contact is counted.
- No merge results are claimed from this run. The merge measurements are the corridor runs'
  (`documentation/merge-slowdowns-v01.md`).

## What was measured

All runs are SUMO, uncharged development runs.

| Run | Same cars throughout | Added / removed | Contacts | Teleports | Cars standing over 30 s (at each minute mark) | Shortest distance any car drove | Policy / SUMO mean speed at the end |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 600 cars, 80 policy, seed 1, 10 min | Yes | 0 / 0 | 0 | 0 | 0 | 10.1 km | 48.8 / 49.1 mph |
| 600 cars, 80 policy, seed 3, 5 min | Yes | 0 / 0 | 0 | 0 | 0 | 4.8 km | 49.2 / 50.3 mph |
| 1,200 cars, 100 policy, seed 2, 5 min | Yes | 0 / 0 | 0 | 0 | 1 at the last mark | 2.7 km | 42.0 / 44.3 mph |

- **Where the policy cars went (10-minute run):** 109 of the model's 149 ways, every 500 m square of the model that
  had a car, and all 12 of the give-way lanes they can reach.
- **The one standing car at 1,200 cars** was a policy car at the end of a 31 m ramp. It waited about a minute for a
  gap, merged and drove on (measured by replaying the run).
- **Before the funnel was reconnected** (same seed 1, 600 cars): a queue stood at the funnel from the third minute,
  and by the tenth 86 cars had stood for more than 30 s, 11 of them policy cars.
- **Speed of the simulation:** a step of 0.1 s of traffic takes about 0.10 to 0.12 s at 600 cars with 80 policy
  cars. With the viewer rendering on the same machine the traffic ran at 0.8 of real time.
- **Memory:** the environment keeps a row per car per step for an end-of-episode report. The scene has no end, so
  the rows are cut back every 5 s. Before, the run grew 0.7 MB a step.

## The flight that was recorded

`outputs/live-loop/sandbox-01/` (not in the repository): the viewer ran without a window, a script flew the free
camera over the model, past three merge areas and three places on the loops, and 5,089 frames were recorded. 600 cars were present in
every health record, 80 of them policy cars, none added or removed, no contact. The scripted flight goes through the
same code as the keys and the mouse.

## Not done, and limits

- The window was not opened on the desktop for this record. The key, drag and wheel handlers are covered by tests,
  and the flight above used the same camera code.
- From high above, cars are too small to see at 1280 x 720. Fly down to a road to see them.
- 80 policy cars is about what runs in real time. More run slower than real time.
- At 1,200 cars SUMO's own cars brake hard on the loop roads. That was not looked into.
- Nothing here is merged to `main`.
