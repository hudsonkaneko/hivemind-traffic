# LA sandbox demo: 2,000 cars on the whole model, policy cars all over it, a camera to fly through it

December 9, 2026. Branch `2026-12-03-isaac-live-test`. Everything here is a kinematic SUMO simulation drawn in
Isaac Sim, not physics.

## Run the demo

You need Windows, Python 3.11, and NVIDIA Isaac Sim installed separately (tested with 6.0.1-rc.7 on an RTX 5070).
Nothing is installed into Isaac Sim's Python.

    git clone https://github.com/hudsonkaneko/hivemind-traffic.git
    cd hivemind-traffic
    git checkout 2026-12-03-isaac-live-test
    py -3.11 -m venv .venv
    .venv\Scripts\python.exe -m pip install -r requirements-ci.txt
    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sandbox --launch-server --view free --vehicle proxy --out outputs/live-loop/sandbox

Replace `C:\isaacsim` with your Isaac Sim folder. The first start builds the SUMO networks from the road model in
the repository (under a minute), then places the cars (about half a minute at 2,000 cars). A desktop window opens
with the rendered scene and the controls.

- `--vehicle proxy` draws block cars. The detailed car model is a local asset and is not in the repository.
- `--markers 2.5` puts a yellow pin over every policy car.
- `--total 600` starts with fewer cars. 2,000 cars run at about a third of real time on the test machine, 600 at
  about real time.

**Without Isaac Sim** you can still run the traffic and get pictures of it (maps of every car, charts of every
car's values):

    .venv\Scripts\python.exe experiments/la_sandbox_check.py --out outputs/live-loop/sandbox-check/try --minutes 5

### Controls

| Control | What it does |
| --- | --- |
| Slider "Cars in the scene" | 10 to 2,500 cars. A change starts a new scene. |
| Slider "Policy cars: share of all cars (%)" | 0 to 100% in steps of 10. A change starts a new scene. |
| Slider "Cars the policy drives" | The same setting as a number of cars. |
| Drag with the left mouse button over the image | Look around |
| W / A / S / D | Move forward, left, back, right |
| Q or Ctrl, E or Space | Down, up |
| Shift | Four times as fast |
| Mouse wheel over the image | Change the flying speed |
| Buttons | New scene, pause, car detail, the model's fixed views, free camera |

**The share slider and speed.** The policy decides for each of its cars every 0.1 s, and that is what the scene's
speed depends on. Measured without the viewer on the test machine (16 cores):

| Cars | Policy cars | Time for one 0.1 s step | Share of real time |
| --- | --- | --- | --- |
| 2,000 | 80 (4%, the start) | about 205 ms | 0.5 (0.34 with the viewer drawing) |
| 2,000 | 200 (10%) | 409 ms | 0.24 |
| 300 | 150 (50%) | not timed alone | 0.57 with the viewer |
| 300 | 300 (100%) | not timed alone | 0.27 with the viewer |
| 150 | 150 (100%) | 179 ms (4 helper processes) | 0.56 |
| 150 | 0 (0%) | 3 ms | paced to real time |

Each further policy car costs about 1.7 ms a step. At 2,000 cars a share above 10% runs very slowly (100% was
not run: by this rate it would take over 3 s a step). **To try high shares, lower the number of cars first**
(a few hundred).

## What it is

The user: "work until we have a whole singular simulation that acts like a sandbox where users can fly around to
view. there should be policy cars all around the scene and they shouldn't despawn. since it's a large loop the
vehicles should just be circulating without being removed/added". Then: "the sumo cars and scenario should have
realistic variations to things like speed and driving sentences". Then: "keep workign until we have around 2000
cars total running on the sandbox simulation. make sure to do visual and statistical checks on performance as well
as individual car performance." Then: "the demo should also have a slider that allows adjustment from 0% to 100%
policy cars in maybe like 10% increments".

- **One SUMO run of the whole LA model** (`highway_usd/la_10_110`, 149 ways, its four loops included).
- **Every car is placed once and stays.** No car is added or removed after the first step. A car whose route is
  about to run out is given more road.
- **2,000 cars, 80 of them policy cars** at the start (18.6 cars per km of lane).
- **Each of SUMO's cars has its own driver**: its own desired speed, following gap, acceleration, braking and
  readiness to change lane.
- **A free camera**, and sliders for the number of cars and the policy's share.

Code: `traffic/la_sandbox.py` (the run), `scripts/free_camera.py` (the camera), scene `la-sandbox` in
`experiments/live_traffic_server.py`, `scripts/live_isaac_viewer.py` and `scripts/live_window.py`,
`experiments/la_sandbox_check.py` (the checks of a run) and `experiments/la_sandbox_pictures.py` (its pictures).

## What "policy car" means here

- The environment is the benchmark's own class chain, built on the whole network. Its `step` runs for every policy
  car: the acceleration guard, the lane-change rule and the lane-change manoeuvres are the ones the corridor runs
  use. Neither the environment nor the driver is edited.
- The driver is `rule:hivemind-v20-ramp`, the live corridor scene's. It decides for each policy car every 0.1 s.
- SUMO moves every car (kinematic). The other cars are SUMO's own drivers.

What differs from a benchmark run:

- A policy car is told about the cars within 600 m of it, not about every car. Measured at 600 cars with 120 policy
  cars: 2 cars' commands differed by 0.1 m/s² within 0.3 s against a run that goes through every car. With every
  car in view the two runs match car for car (a test checks this).
- Policy cars keep off 47 of the 296 circulating lanes. Those lanes lead only to an exit off the model, some within
  110 m of an on-ramp, where the environment's lane-change rule cannot be met. SUMO's cars use every lane. At a
  share near 100% every car starts on the policy's lanes.
- The funnel onto the south-west loop (two 4-lane roads into 5 lanes) is connected in lane order on the sandbox's
  own copy of the network. In the model's lane links three pairs of paths cross there, and SUMO's junction locked
  up. The 3D model is not changed.
- **SUMO drives a policy car where two paths cross or part inside a junction** (50 lanes, 1.15% of the circulating
  lane length). The driver is not told about a car on the other path there. At 2,000 cars, before this rule,
  policy cars ran into slower SUMO cars 5 times in 15 minutes at one such junction. With the rule: no contact in
  any run since. SUMO drives a policy car on about 1.4% of its steps.
- A car's route is handed to the driver from 600 m behind the car on. SUMO keeps every way a car has passed, the
  lists grew all run, and the time for a step doubled in 12 minutes. With the cut the step time stays level.
- Two cars touching does not end the scene. The contact is counted.
- No merge results are claimed from this run. The merge measurements are the corridor runs'
  (`documentation/merge-slowdowns-v01.md`).

## Policy cars that talk to each other follow closely

The user: "are they basically bumper to bumper with each other so we can demonstrate the benefits of communication
between cars? they should be able to stay very close to other policy cars because they should instantly get
feedback if the surrounding vehicles are accelerating, braking, or switching lanes", then "focus on the policy
cars utilizing the benefits we can get from vehicles communicating".

Until this change they were not: a policy car kept about 3.5 s behind the car ahead, twice the gap of SUMO's cars,
whoever was ahead.

Now (`Sandbox.close_following = 'gap06'`, `CLOSE_FOLLOWING` in `traffic/la_sandbox.py`): behind a policy car whose
status message is fresh, a policy car keeps 0.6 s (16 m at 60 mph) and uses that car's planned acceleration, so a
line brakes together. Behind one of SUMO's cars, or a policy car that has gone quiet, it keeps the 1.5 s rule as
before. This is the hive-mind track's gap table (`traffic/hivemind_gaps.py`), switched on for the sandbox only.
`gap02` is the close line's 0.2 s (7.9 m at 60 mph) and `off` the old behaviour;
`experiments/la_sandbox_check.py --close gap02` runs a scene with it.

Measured (SUMO, seed 1, short runs):

| Scene | Close following | Contacts | Policy cars driving under 1 s behind the car ahead (median gap) | Shortest such gap |
| --- | --- | --- | --- | --- |
| 300 cars, 150 policy, 3 min | off | 0 | 0 of 150 | 2.03 s |
| 300 cars, 150 policy, 3 min | 0.6 s | 0 | 7 | 0.75 s |
| 300 cars, 150 policy, 3 min | 0.2 s | 0 | 12 | 0.35 s |
| 2,000 cars, 200 policy, 2 min | 0.6 s | 0 | 2 of 200 | 0.77 s |
| 2,000 cars, 200 policy, 2 min | 0.2 s | 0 | 5 of 200 | 0.38 s |

- **It needs policy cars behind policy cars.** At the starting share (80 of 2,000, 4%) two policy cars are seldom
  in line, so little of it shows. Raise the share with the slider to see lines form (a few hundred cars at 50%).
- **It is checked in runs of 2 and 3 minutes only**, one seed, with no brake test in this scene. The 2,000-car
  figures above (20 minutes, seeds 1 to 3) were measured with close following off.
- Not checked: a policy car that SUMO drives through a junction while another follows it closely.

## SUMO's drivers and routes

**Drivers** (`DRIVERS`, named `sandbox-drivers-v2`). Each SUMO car keeps its type (the live scene's three) and
draws its own values:

| Value | Spread | Where it comes from |
| --- | --- | --- |
| Desired speed | Normal around the type's, deviation 10%, cut at 80% and 120% | SUMO's own default for passenger cars |
| Following time gap | 0.8 to 1.2 of the type's 1.0 to 1.3 s: 0.80 to 1.56 s, 1.14 s on average | The width is a choice |
| Acceleration, comfortable braking | 0.8 to 1.2 and 0.85 to 1.15 of the type's | A choice |
| Readiness to change lane for speed | 0 to 1 (SUMO's default is 1) | A choice, compared on one seed |
| Passing on the right | Allowed | California allows it; the user allowed it for the merge background on December 2 |
| How full a road starts | 0.5 to 1.5 of its long-run share | A choice |

A lane of such drivers carries about 2,550 cars an hour at 60 mph. The Highway Capacity Manual gives a freeway lane
2,300 at that free speed (7th edition, as quoted in the Texas DOT traffic manual, section 3.2.8).

**Routes.** A SUMO car's route is drawn way by way. Where a road leads to two (13 places):

1. **Shares instead of equal odds** (`route_shares`). With equal odds half of a 5-lane road's cars go down a 2-lane
   branch, and at 2,000 cars a line of cars stood on the south-west loop from the fourth minute. The shares are
   searched so that no lane is asked for much more than the others, each lane's load taken as a share of what a
   lane carries at its speed, a lane two lanes feed counted 1.5 times.
2. **A car takes the branch its lane leads to** (`approaches`), the lanes dealt out from the right so that the
   shares still hold.
3. **Cars start where they will be in the long run** (`place`).
4. **A car standing at the end of a lane that leads the other way takes that way** (`late_way`). Before, two to
   six SUMO cars a run stood 30 to 130 s there with a line behind each.

## What was measured at 2,000 cars

All runs are SUMO, uncharged development runs: 2,000 cars, 80 of them policy cars, 0.1 s steps, seed 1 unless
said. `experiments/la_sandbox_check.py` runs the scene without the viewer and checks it.

| Run | Minutes | Contacts | Most cars standing over 30 s at a minute mark | Longest stand of any car | Hard-braking car-steps a minute | Mean speed, first to last minute |
| --- | --- | --- | --- | --- | --- | --- |
| Equal odds at splits | 10 | 0 | 19, from minute 4 | 64 s | not counted | 39.9 to 33.4 mph |
| Shares, lanes, SUMO at partings | 15 | 0 | 26, from minute 10 | 95 s | not counted | 41.9 to 36.8 mph |
| Shares by lane capacity | 20 | 0 | 1 | 50 s | 2,965 to 8,257 | 41.2 to 34.5 mph |
| + passing on the right | 20 | 0 | 1 | 61 s | 229 to 634 | 43.4 to 37.2 mph |
| + route cut, late-lane rule | 20 | 0 | 0 | 77 s | 237 to 652 | 43.6 to 39.0 mph |
| **+ lane changing 0 to 1 (as it is now)** | 20 | 0 | 0 | 10 s | 224 to 623 | 43.6 to 40.1 mph |

The seven checks of a run: the cars at every minute are the cars of the start; no two cars touched; no teleport;
no car had stood over 30 s at a minute mark; every car averaged 10 mph or more; the driver decided for every policy
car at every step (960,000 of 960,000); policy cars averaged no less than 5 mph under SUMO's. **The run as it is
now holds all seven on seed 1.** Seeds 2 and 3 with the final settings (12 minutes each): no contact, 6 of 7
checks. On each, one policy car waited over 30 s once (59 s and 96 s); mean speed 43.9 mph in the first minute
and 41.6 and 41.2 mph in the twelfth.

**The slow line is SUMO's traffic, not the policy cars.** The same scene with no policy car (seed 1, 20
minutes) slows the same way: 44.6 mph in the first minute, 40.1 in the twentieth, against 43.6 and 40.1 with 80
policy cars. It is a bottleneck: eight lanes of the return roads join into five, and more cars arrive than SUMO's
junction passes.

**Each car, as it is now** (seed 1, 20 minutes; `cars.csv` in a run's folder has one line per car, 27 values):

| Per car | Policy cars (80) | SUMO's cars (1,920) |
| --- | --- | --- |
| Mean speed: lowest / median / highest | 27.1 / 42.2 / 46.0 mph | 25.1 / 43.4 / 50.6 mph |
| Cruising speed on main lanes: median, highest | 49.7, 57.1 mph | 51.9, 62.9 mph |
| Distance driven: least / median | 14.5 / 22.6 km | 13.5 / 23.3 km |
| Longest single stand: 95th percentile, longest | 1.5 s, 10.3 s | 2.2 s, 8.7 s |
| Cars that never stood | 72 | 1,728 |
| Hard-braking events (4.5 m/s² or harder): mean, 95th percentile, most | 4.6, 10, 17 | 1.6, 11, 37 |
| Median time gap above 22 mph: median car, shortest | 3.5 s, 2.1 s | 1.7 s, 1.1 s |
| Speed at a merge: median, slowest | 33 mph, 10 mph (73 cars) | 38 mph, 11 mph |
| Contacts | 0 | 0 |

Policy cars keep about twice the time gap of SUMO's cars. Their mean speed is 1.0 mph under SUMO's.

**What does not hold at 2,000 cars**

- **A line of slow cars stands before the funnel onto the south-west loop** from about minute 4, and the scene's
  mean speed falls through the run (43.6 mph in the first minute, 40.1 in the twentieth; 249 cars under 15 mph in
  the last minute). The junction passes 12 cars a minute from each of two lanes that share a lane, whatever was
  tried. At 2,000 cars the model's roads are asked for about what that junction can pass.
- **The scene runs at a third to a half of real time.**
- Runs longer than 20 minutes were not made.

**More cars than 2,000** (the user, after the first clip: "we might a little more cars, as the scene looks a
little sparse at the moment. analyze feasability"). Measured, seed 1, 8 minutes each, SUMO, 80 policy cars:

| Cars | Per km of lane | Contacts | Cars that stood over 30 s (policy / SUMO) | Mean speed, minute 1 to minute 8 | Share of real time |
| --- | --- | --- | --- | --- | --- |
| 2,000 | 18.6 | 0 | 0 / 0 | 43.6 to 42.9 mph | 0.37 |
| 2,250 | 20.9 | 0 | 2 / 1 | 42.4 to 40.5 mph | 0.34 |
| 2,500 | 23.2 | 0 | 7 / 11 | 40.7 to 38.1 mph | 0.33 |

- The policy cars that stood were all waiting at one give-way lane (`w148356720_0`), up to 83 s.
- At 2,500 slow lines stand in three places by minute 8, not only before the funnel.
- The start places fit 2,553 cars at most (30 m between cars at the start), and the viewer's slider ends at 2,500.
- Two thirds of the lane length (71.5 of 107.8 km) is the plain return loops. Of 2,000 cars about 600 are on the
  model's own roads at a time and about 1,400 on the loops.
- A free-flowing freeway lane holds about 24 cars a km at capacity, so 2,500 is near the most that can keep moving.
  Fuller than that is stop-and-go traffic.
- These are 8-minute runs on one seed. The 2,000-car scene went on slowing to minute 20, and the fuller scenes were
  not run that long.

The level was left at 2,000. `--total 2250` or the slider gives the fuller scene.

**Pictures of a run** (in its folder under `outputs/live-loop/sandbox-check/`, not in the repository): a map of
every car at each minute coloured by speed, standing cars in red and policy cars ringed; six charts of every car's
values, policy cars against SUMO's; and the speed over time of the cars that did worst.

## What was checked in the viewer

- **2,000 cars, 6 minutes, headless, scripted flight** (the detailed car): 2,000 cars drawn in every record, 80 of
  them policy cars, no contact, 40 frames a second, traffic at 0.34 of real time. Six stills were saved and looked
  at: cars on the roads, a pin over each policy car.
- **From a fresh clone** (a scratch copy of this branch with no `outputs/` folder, headless, block cars, 300 cars,
  3.5 minutes): the first start failed on a network file the viewer reads, which is now built on first start. The
  second start built its networks and ran. A scripted move of the share to 50%, 100% and 0% gave scenes of 150, 300
  and 0 policy cars, 300 cars drawn in each, no contact. Traffic ran at real time at 10% and 0%, at 0.57 of real
  time at 50% and at 0.27 at 100%. One still of each was saved and looked at. That copy had no Python environment
  of its own and used the test machine's, so the install step (`pip install -r requirements-ci.txt`) was not run
  there. The packages the sandbox loads (numpy, gymnasium, pettingzoo, traci, sumolib, Pillow) are all in that
  list.
- **The desktop window, opened on the test machine** (the user: "try opening it on my computer and seeing the
  actual window"): the first start showed the controls and a black picture. Started straight into the free camera,
  the camera stood at the model's origin inside the roads. It now starts 60 m up beside the I-10 main lanes. The
  second start showed the scene: 2,000 cars, pins over the policy cars, 41 frames a second in the window, traffic
  at 0.38 of real time, no contact (a picture of the window was taken and looked at).
- **The window's slider** was not moved by hand. Its logic was exercised with the window hidden (steps of 10, the
  slider stands on the step nearest the scene's share, a move sends the new share), and the share change was
  driven by script in the fresh-clone run.

## What was measured at 600 cars (first version, December 9)

| Run | Same cars throughout | Contacts | Teleports | Cars standing over 30 s (at each minute mark) | Policy / SUMO mean speed at the end |
| --- | --- | --- | --- | --- | --- |
| 600 cars, 80 policy, seed 1, 10 min | Yes | 0 | 0 | 0 | 48.8 / 49.1 mph |
| 600 cars, 80 policy, seed 3, 5 min | Yes | 0 | 0 | 0 | 49.2 / 50.3 mph |
| 1,200 cars, 100 policy, seed 2, 5 min | Yes | 0 | 0 | 1 at the last mark | 42.0 / 44.3 mph |

These runs had SUMO's three driver types without the per-car spread, and routes with equal odds.

## Not done, and limits

- One seed at the final settings. The merge weight of 1.5 rests on one merge in one run.
- The share slider above 10% at 2,000 cars was not run. 100% and 0% were run at 150 cars for one minute.
- The window's sliders and the camera keys were not tried by hand.
- The window's status text still gives speeds in km/h.
- From high above, cars are too small to see at 1280 x 720. Fly down to a road to see them.
- Nothing after `6687641` is merged to `main`.
