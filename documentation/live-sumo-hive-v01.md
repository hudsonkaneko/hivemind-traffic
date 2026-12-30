# Live Isaac Sim view on the SUMO base (v01)

December 11, 2026. Milestone M6 of `documentation/sumo-base-plan-v01.md`. It builds on the integration viewer
([live-integrated-v01.md](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/live-integrated-v01.md), PR 124): same viewer, same window, same role colours. It is still a
kinematic replay of SUMO's poses drawn in Isaac Sim, not physics.

Hudson's requirements (December 11): the Isaac Sim view must be usable live, not only as an offline replay. Keep
the share slider (it tells the traffic server to reassign cars). Use a PointInstancer with one prototype per role
for the live role colours. Use OpenUSD variant sets to switch between recorded runs at 0/50/80/100% share for demo
replays, including 2,000-car runs.

## What it is

`--scene la-sumo-hive` runs the hivemind stack on SUMO's own driver (`traffic/live_sumo_hive.py`). The scene is
built the way `experiments/goal_legs_run.py --driver sumo` builds it:

- the LA sandbox, with every car one of SUMO's own drivers
- a share of the cars are hivemind cars, with goal legs (`setRoute` plus SUMO's own lane changing)
- a behaviour layer on top, `traffic.sumo_hive:IntentAhead` by default (the main thread's default layer).
  `--behaviour module:Class` picks another one, and `none` runs route following only.

**Drivers (since PR 130).** SUMO's cars use the approved baseline (`traffic/driver_traits.py`, `baseline-v3`): fitted
human traits, random start places, and 65 mph mainline limits (fast drivers reach about 78 mph). Hivemind cars are
the one uniform AV type (`driver_traits.AV`). A car taken on gets the AV type, and a car let go gets its own human
traits back. `--drivers NAME` picks another trait set, and `--human-hive` keeps human traits on hivemind cars. With
this baseline, 600 cars at 50% ran at 3.1x real time for 2 minutes in the cloud, with 0 collisions.

**The share slider works in the running scene.** Every car is already a SUMO car, so a new share only changes which
cars the layers command. No new SUMO run is started:

- A car that stays hivemind keeps its goal and route.
- A car that is let go drives on as a plain SUMO car.
- A car that is taken on gets goals once it has room to reach its lanes (see below).
- The layer is released (`release()` puts back every per-car SUMO setting) and built again for the new set.

A change from 50% to 80% at 600 cars took 0.5 s. A new scene takes about 40 s to build. The hivemind cars are a
nested prefix of one seeded order of cars, so raising the share keeps every car that was hivemind.

This is not the same draw as `goal_legs_run.hive_cars`, which uses `random.sample` per share. So live 50% is a
different set of cars than a sweep run at 50% with the same seed.

**Taking a car on mid-run.** A SUMO car can be 30 m before a split, in the lane for the other branch. Given its
first goal there, it did a 9 m/s² emergency stop at the end of its lane (600 cars, seed 1, 50% to 80% at 30 s). The
cause is that `GoalSequence` falls back to the least-short draw when no goal gives notice. A car taken on now waits
until it has the goal rule's notice before the next split (1,000 m plus 500 m per lane to cross). At 600 cars,
87 of 180 had to wait, and all but 3 were taken on within 2 minutes. PR 127's `GoalRule` fixes the fallback order
itself; the live scene should switch to it once that PR lands.

**Roles in a frame:** 0 SUMO (grey), 1 hivemind (orange), 2 asking for a gap (red, the layer's `jobs`), 3 opening
one (green, `helping`). The viewer draws these with the PointInstancer that PR 124 added: four prototypes, with
per-car proto indices written only when a role changes. With usd-core it took 1.6 ms a frame at 600 cars and
4.5 ms at 2,000. The window's full/proxy detail toggle now switches all four prototypes. Before, it skipped the
asking and helping cars.

## Speed (cloud, 4 cores, seed 1, 3 simulated minutes, unpaced)

Step plus frame plus JSON, as the server does it. Real-time factor is the mean.

| Cars | Share | ms per step (mean / median / p95) | Real-time factor | SUMO | Layer | Goal legs | Frame |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 600 | 50% | 34.5 / 29.9 / 43.3 | **2.9x** | 20.1 | 0.6 | 4.1 | 8.7 |
| 600 | 100% | 39.5 / 31.9 / 47.7 | **2.5x** | 21.1 | 1.2 | 7.1 | 9.0 |
| 1,000 | 50% | 68.0 / 58.0 / 86.1 | **1.5x** | 41.7 | 1.2 | 7.5 | 15.5 |
| 1,400 | 50% | 98.1 / 84.0 / 125.3 | **1.0x** | 60.8 | 1.8 | 10.2 | 22.5 |
| 1,400 | 100% | 111.8 / 92.3 / 136.7 | **0.9x** | 64.2 | 4.4 | 16.7 | 23.6 |

The old live scene on the Python rule driver ran 600 cars at 50% at about **0.1x** ([live-integrated-v01.md](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/live-integrated-v01.md)). That
makes this about **29x faster** at 600 cars, so 600 and 1,000 cars run live with no buffer. At 1,400 cars it is at
real time with no headroom. Hudson's PC has 16 cores, but SUMO is single-threaded, so expect a gain from its faster
cores, not from the core count. This still needs measuring there.

These numbers are for the old SumoHive layer. The layer costs 1 to 4 ms either way, so IntentAhead should not
change the table much.

- **Start-up hitch.** The first step routes every hivemind car's first goal, which took 4.7 s at 600 cars and 50%,
  and 20.6 s at 1,400 cars and 100%. The window shows nothing until it is done.
- **The over-the-socket check.** The server ran 600 cars paced at 1.00x for 90 simulated seconds, with 43 ms steps
  and a client like the viewer reading every frame. A share change from 50% to 80% was applied in the running scene.
  All four roles appeared, and there were 0 collisions and 0 teleports.

## Share replay (OpenUSD variant set)

Live, the simulation decides which cars are hivemind. For the demo, recorded runs at several shares are switched
instead:

1. `experiments/record_share_runs.py` runs the SUMO-base scene at each share, with the same seed, unpaced. It writes
   one `share-P.frames.jsonl.gz` and one `share-P.json` per share.
2. `scripts/build_share_replay.py` (pure OpenUSD) writes `share-replay.usda`. Its prim `/World/Traffic/Replay`
   carries the variant set `share` (`share_000`, `share_050`, ...). Each variant references one run layer
   `share-P.usdc`, which holds a PointInstancer with the same four role prototypes. Positions, orientations, proto
   indices and invisible ids are time-sampled, at 10 time codes per second. Each car keeps one slot for the whole
   run, so interpolation never blends two cars. A car off the road is hidden.
3. `live_isaac_viewer.py --replay share-replay.usda` loads it in place of a server. The share slider picks the
   nearest recorded run, a variant switch recomposes one prim, the clock loops, and `--play-speed` sets the
   playback rate. Nothing is simulated, so a 2,000-car run plays like a 600-car one.

Checked here: runs at 600 cars, 60 s, 0/50/100% (0 collisions in each) built into three layers of 3.6 MB each,
at 5 frames a second. Switching the variant changes the roles drawn: at 30 s, 0% has 600 grey cars, 50% has 300
grey and 300 orange, and 100% has 594 orange, 3 red and 3 green. Size grows with cars times seconds. A 2,000-car,
5-minute run is about 60 MB per share. `tests/test_share_replay.py` covers the variant set, the role switch,
interpolation, hiding and orientation.

## Links between hivemind cars (December 12)

The live view draws which hivemind cars are linked, as arcs of glowing beads that run from the sender to the
receiver. On by default in `--scene la-sumo-hive`; `--links tight` leaves out the violet ones, `--links off` hides
them all, and the server's `--no-links` stops reading them.

| Colour | Kind | Meaning |
|---|---|---|
| cyan | follow | the car drives the short time gap behind a hivemind leader (time gap at 0.8 s and real gap within 1.2 s) |
| violet, smaller | closing | allowed the short gap behind a hivemind leader but not that close, or catching up to join a line (`ChainForm`) |
| red, fast | braking | the leader of a linked pair brakes harder than 2.5 m/s2, shown for 1 s |
| pink | report | a car changed route on the shared road speeds; the arc comes from the slowest hivemind car on the way it left, shown for 6 s |

View only. `traffic/hive_links.py` reads SUMO (`getLeader`, `getAcceleration`), the step's snapshot, the goal legs and
the state the layers already keep; it sends no command and writes to no layer. `tests/test_hive_links.py` runs the
same 150-car scene for 60 s with the links read and not read and requires every car's place, heading and speed at
every step to be equal. `experiments/sumo_sweep.py` imports none of the changed files. Cost at 1,000 cars and 80%:
0.5 ms a step next to SUMO's 60 ms (cloud), and 18 KB more in a 78 KB frame.

What a link is. The layers hold no messages: close following asks SUMO who the leader is and shortens the gap if it
is a hivemind car. A link here is that relation, drawn in the direction data would flow on a real link. The red kind
marks the moment a shared-braking link would carry; the loop sim has no shared-braking mechanism. The pink kind names
a plausible reporter; the shared speed of a way is a mean over every hivemind car on it. Do not present the picture
as logged messages.

Counts (1,000 cars, 80%, seed 1, first 4 minutes): 110 to 210 cyan, 430 to 520 violet, braking 0 to 1 at a time.
Report links need a rerouting layer (`traffic.sumo_reroute`, on `sumo-base-hivemind`, not on main yet), and
`--behaviour` now takes a stack: `traffic.sumo_follow:CloseFollow+traffic.sumo_reroute:RerouteSolo`.

First render in Isaac Sim (Hudson's PC, 600 cars, 80%, commit 798bb1d): beads at roof height over the right cars,
33 to 37 FPS beside a running sweep, but every bead 1 m in radius (per-frame `scales` were not drawn), violet washed
out to white (emissive x 8), and the violet kind buried the cars. Since then: a bead's size is its prototype
(`LINK_RADII`), the glow is lower, violet shows every other bead, and the viewer logs `links` (counts, bead radii,
camera) to viewer.jsonl every 10 s. That version is not yet seen in Isaac Sim.

### Braking and accelerating down a line (December 13)

A tight (cyan) link turns red while its own leader is braking and green while it is accelerating; a link that is not
tight turns red only for braking harder than 2.5 m/s2. Each link shows its OWN leader, read every step (0.1 s), so
along a line of cars the colour moves from the head to the tail as each car in turn reacts. That is the sim's timing:
nothing is animated ahead of the cars. With a layer that makes followers brake earlier on the link, the red will be
seen to run down the line faster; in release v4 (no link controller) it runs at the pace of each driver's own sensing.

Against flicker: a car's acceleration is its speed change per step smoothed over 0.4 s; braking starts at 1.5 and
ends at 0.7 m/s2, accelerating starts at 1.0 and ends at 0.4, a state lasts at least 1 s, and nothing is shown in a
scene's first 40 s. Measured on the v4 arm (TightFollow + RerouteSolo + ChainFormEase, 1,000 cars, 80%, seed 1,
minutes 1 to 4, cloud): about 370 cyan, 20 to 40 red and 15 to 37 green at a time, 0.05 colour changes per link per
second, 1.5 ms a step. Green is a yellow-green; the old viewer's green "helping" role is a car colour, not a line.

## Render settings and sharpness (December 13)

What Isaac Sim 6.0.1 reports for the live view (the viewer writes a `render` event to viewer.jsonl at start and once
while running): RTX real-time path tracing (`RealTimePathTracing`), 64 samples setting, no motion blur, no depth of
field. Until December 13 it ran at 1280x720 with DLSS in performance mode and the denoiser off, which is why stills
were soft and moving cars smeared; options set at start were being reset when the stage was made, so they are now
applied again afterwards. Compared on Hudson's PC at 1920x1080, close to moving cars: DLAA + denoiser on is clean and
44 to 46 FPS; DLAA + denoiser off is heavy speckle and smear at 38 to 40 FPS. So the defaults are now
`--antialias dlaa --denoiser on`. For recordings add `--width 1920 --height 1080 --jpeg-quality 95` (25 to 28 FPS
with the recorder attached, 1,000 cars). `--render-mode` does not take effect on this build, and `--light dusk` does
not show on the LA model (flat grey sky, midday shadows).

## View fidelity checks

Two checks of what the viewer draws against SUMO and the LA model, with no renderer (traffic environment):

- `experiments/view_fidelity_probe.py`: drawn car height against the road deck, pitch on slopes, heading, jumps in
  one step, overlapping cars in a lane, and links whose ends are both drawn.
- `experiments/view_fidelity_lanes.py`: drawn cars against the model's painted lane centrelines, and overlapping car
  bodies across lanes (lane changes).

    python experiments/view_fidelity_probe.py --total 1000 --share 80 --seconds 300 --out outputs/view-fidelity
    python experiments/view_fidelity_lanes.py --total 1000 --seconds 60 --out outputs/view-fidelity-lanes

### Cars hopping along the road at a lane change (December 29)

SUMO keeps one position along a way for all of its lanes and draws a car at that position on its own lane's line in
proportion to the line's length. On a bend the outer lane's line is longer, so one position lands at different
cross-sections on two lanes, and a car that changes lanes (SUMO moves it across half-way through the change, its
position kept) was drawn jumping along the road: up to 4.5 m backwards or forwards on the return loops and on two
curved 10/110 connectors. The live scenes now draw every lane of a way at the cross-section of its middle lane
(`traffic/lane_sections.py`, called by each scene's `frame()` before the road height): cars at one position are
drawn beside each other, as SUMO's model has them, and the shift fades out over the last 20 m of a lane, so a car
is drawn where SUMO draws it where it moves on to the next lane. Only the drawn x and y change; SUMO, the map, the
driving and the sweep numbers do not. Release v8, 600 cars, 50%, seed 1, 5 minutes after a 60 s warm-up:

| Jumps over 0.5 m in one 0.1 s step (1.8 M car-steps, same run) | SUMO's position | drawn now |
| --- | ---: | ---: |
| at a lane change, backwards (over 1.5 m; worst) | 413 (174; 4.4 m) | 0 |
| at a lane change, forwards (worst) | 430 (4.4 m) | 0 |
| at a lane end or junction lane, backwards (worst) | 270 (2.5 m) | 271 (2.5 m) |
| steps where the car moved backwards at all | 31 | 1 |
| 2,000 cars, 80%, 2 minutes: lane-change jumps / steps moving backwards | 1,158 / 190 | 0 / 0 |

What is left is SUMO's own: on very short junction lanes whose length is far above the length of their line
(`:n73_0_0` is 2.06 m long on a 0.68 m line) SUMO draws a car at a fraction of its speed for a step, a stall of up
to about 1.4 m that it makes up on the next lane, and once a car mid-change on the 0.39 m junction lane `:n51_0_0`
was drawn 1.4 m back. `tests/test_lane_sections.py` holds the shift to a bend like the return loops'. Seen in Isaac Sim on Hudson's PC (December 30): one
recorded run drawn by main and by this change, side by side at quarter speed on the south return loop; the cars
that stalled or stepped back at a lane change on main move evenly (backward jumps over 1.5 m 28 -> 0 in 60 s).

## Run it (Hudson's PC)

Live, 600 cars at 50%:

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sumo-hive --launch-server --view free --vehicle proxy --out outputs/live-loop/sumo-hive

Add `--total 1000` for 1,000 cars, or `--buffer 120` above about 1,400 cars.

Share replay at 2,000 cars, 5 minutes per share. Recording takes about an hour in all; a recording run does not need
Isaac:

    .venv-traffic\Scripts\python.exe experiments/record_share_runs.py --total 2000 --seconds 300 --shares 0 50 80 100 --out outputs/share-replay/la-2000
    C:\isaacsim\python.bat scripts/build_share_replay.py --runs outputs/share-replay/la-2000 --out outputs/share-replay/la-2000/usd
    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --replay outputs/share-replay/la-2000/usd/share-replay.usda --view free --out outputs/live-loop/replay

`build_share_replay.py` needs OpenUSD's Python: Isaac's has it, or run `pip install usd-core` in the traffic venv.
`--vehicles outputs/live-loop/sumo-hive/layers/vehicles.usda` uses the live viewer's car layer instead of block
cars, which gives the full car model.

## Checked on Hudson's PC (December 11, afternoon)

Hudson: "isaacsim viewer works fine".

- **Server alone:** 600 cars, 50% share. Steps took 12 to 14 ms, and it ran at 1.00x paced, with 0 collisions.
- **Viewer with block cars:** 61 to 75 FPS at 600 cars and about 59 at 1,682. All four role colours appeared in a
  screenshot.
- **Share changes in the running scene:** 50 to 20 to 100% worked. 100 to 60% failed a step (`KeyError` on cars
  still waiting for goals from the change before). That is fixed in 668fb68, and the test fails without the fix.
- **Asking and helping cars:** only 2 to 6 of 600 at a time, so they were hard to see. They now always carry a pin
  (8290798).
- **Full car at 2,500 cars:** 30 to 35 FPS, with dips to 15 to 17 FPS. The sim ran at 0.55x real time, which is the
  real limit at that size. With the level of detail (41902a1: the nearest 150 cars as the full car, the rest as
  block cars, `--full-cars`), the viewer held 34.6 FPS and the render took 15.7 ms a frame, against about 20 ms
  before.
- **The car model:** a local asset of unverified origin. `/vehicles/` is in `.gitignore`, and Hudson's rule is that
  it is never pushed.

## Not checked

- **The `--replay` mode inside Isaac.** The timeline driving and the variant switch have not been seen on screen.
  The live view has.
- **The 2,000-car replay.** Only a 600-car, 1-minute replay was built.
