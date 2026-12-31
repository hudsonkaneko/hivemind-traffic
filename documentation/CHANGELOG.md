# Change log

This is a curated guide to meaningful changes, not a replacement for Git history.
Dates below use America/Los_Angeles. Existing experiment reports remain the
authority for historical measurements and failures. Release entries state what changed, how it affects tests
and results, what was tested, and the limits.

## 2026-12-30 - The 3D view launcher runs only the latest release

- **Changed:** `view-launcher.cmd` (`tools/view_launcher/launcher.py`) now has four choices: the cars, the hivemind
  share, **City model** and **Detailed car models**. It always starts the hivemind scene on SUMO's own driver
  (`la-sumo-hive`) with the latest release's layers: `LATEST_ARM` in `experiments/sumo_sweep.py` (new, with
  `LATEST_RELEASE`; now `av-v8`, v8), without the AV type. The window's heading shows the release and the title of
  its guide. Removed from the window: the scene list (SUMO only, and the older rule-driver sandbox), the hivemind
  layers list (v3 to v8 and `av-v8-first`), the starting camera (the view's own buttons change it), the command box
  (**Copy command** still copies it) and the Isaac Sim Python box, which now shows only when Isaac Sim is not found
  where the launcher looks (`C:\isaacsim` or `isaac_root` in `hivemind.local.json`). `--print` takes `--cars`,
  `--share`, `--map` and `--blocks`. Choices saved by the old window still load (only those four are read).
- **Effect on tests and results:** none on runs, the sweep or any result; the viewer and its options are unchanged,
  so older releases and the other scenes still run from the command line (`--behaviour`, `--scene`, `--view`). The
  default command is the same as before, character for character. The next release must move `LATEST_RELEASE` and
  `LATEST_ARM` on: `tests/test_view_launcher.py` fails once `documentation/` holds a release guide newer than
  `LATEST_RELEASE`.
- **Tested:** `tests/test_view_launcher.py` (7 tests); the whole suite in a Linux container without PyTorch
  (a stand-in package): 267 passed, 19 skipped, and the 2 that need PyTorch fail the same way on main; repository
  audit clean. The window opened
  under Linux (tkinter, Python 3.12): with Isaac Sim found and not found, and with a choices file from the old
  window; Start pressed with a stand-in Isaac Sim Python that records its arguments got the v8 command with the
  cars and share set in the window. On the 16-core Windows PC with Isaac Sim 6.0.1 (release candidate 7), December
  31: `view-launcher.cmd` opened the window with the release heading, the four choices, Detailed car models ticked
  and no Isaac Sim Python box; Start started exactly the `--print` command (v8 layers, 600 cars, 50%, city model,
  detailed cars), and the view ran 235 simulated seconds at real time with 600 cars (300 hivemind), about 35 frames
  per second, 0 collisions and 0 teleports; closing its window stopped every process it started.
- **Limits:** on Windows, Start was pressed by a script calling the window's own button, not by hand.

## 2026-12-30 - A fresh copy's first smoke passes; the 3D view no longer borrows from a fixed checkout

- **Changed:** `experiments/sumo_sweep.py run` (and so `smoke`, `bench` and the sweep launcher) builds the map's
  shared files once, with the new `prepare` command (`traffic/la_sandbox.shared_files`), before it starts any cell.
  Each cell used to build them on first use, and on a fresh copy cells started side by side read each other's
  half-written `manifest.json` and `network.net.xml`. `scripts/live_isaac_viewer.py` looked for the traffic
  Python, the prepared car and the human car models in a fixed path on the maintainer's PC when the checkout had
  none; it now looks in the checkout, then, for a git worktree, in the checkout the worktree was made from. The
  handoff guide says how to install Isaac Sim, that a new PC gets block cars, and what `python` means in the
  README's commands.
- **Effect on tests and results:** none on any cell: a fresh `smoke` with the change gave the same value in every
  result column as one without it. A fresh clone on the maintainer's PC now draws block cars, as a new PC does;
  worktrees still use the main checkout's models and environment.
- **Tested:** Windows 11, 32 threads, fresh clone of `6858a02`: the first `smoke` without the change failed 15 of
  29 cells (30 at a time); with it, 29 cells, 0 problems, 0 flags. New tests: `run` builds the shared files before
  the first cell and only when a cell is left (`tests/test_sumo_sweep.py`), and the worktree fallback
  (`tests/test_view_launcher.py`). The launcher's default 3D view command ran 97 simulated seconds with block cars.
- **Limits:** two sweeps started at the same moment on an unbuilt map can still collide. The 3D view was checked
  with Isaac Sim 6.0.1 release candidate 7 and warm caches only.

## 2026-12-29 - The live 3D view no longer shows cars hopping along the road at a lane change

- **Changed:** the live scenes (`la-sumo-hive`, `la-sandbox`, `la-sumo`) draw every lane of a way at the
  cross-section of its middle lane (`traffic/lane_sections.py`, called in each scene's `frame()` before the road
  height). SUMO keeps one position along a way for all its lanes but draws it in proportion along each lane's own
  line, so on a bend one position landed up to 4.5 m apart on two lanes, and a car that changed lanes (SUMO moves it
  across half-way, position kept) was drawn jumping backwards or forwards along the road: on the return loops and on
  two curved 10/110 connectors (`w148356684`, `w148356685`). Each car is now moved along its own lane's line to
  the middle lane's cross-section; the shift fades out over the first and last 20 m of a lane, so a car is drawn
  where SUMO draws it where it moves on to the next lane.
- **Effect on tests and results:** view only: x and y of the frame rows. SUMO, the map, the driving, the sweep and
  every result are unchanged. Cars at one position are now drawn beside each other, as SUMO's model has them, up to
  9 m from where SUMO's own drawing put them on the outer lanes of the loops. About 1 ms more per frame at 2,000 cars.
  New `tests/test_lane_sections.py`.
- **Tested:** whole suite passed; repository audit clean. Release v8 layers, 600 cars, 50%, seed 1, 5 minutes,
  SUMO's position and the drawn one in the same run: jumps over 0.5 m in one 0.1 s step at a lane change 843 (174
  backwards over 1.5 m, worst 4.4 m) -> 0; steps in which a car moved backwards at all 31 -> 1; 0 collisions.
  At 2,000 cars, 80%, 2 minutes: lane-change jumps 1,158 -> 0; steps in which a car moved backwards 190 -> 0.
  In Isaac Sim 6.0.1 on the maintainer's PC (December 30): the same 60 s of that run recorded on main and on this
  change (identical cars in all 600 frames) and played back side by side at quarter speed with the city model and
  a fixed camera on the south return loop: backward jumps over 1.5 m 28 -> 0 (worst 4.41 m -> 1.44 m), cars drawn
  moving backwards 3 -> 0, and the cars that stalled or stepped back at a lane change on main move evenly; 25-27
  FPS, no errors.
- **Limits:** left as SUMO draws them: a stall of up to about 1.4 m for a step on
  very short junction lanes whose length is far above that of their line (the car makes it up on the next lane),
  and one car mid-change on the 0.39 m junction lane `:n51_0_0` drawn 1.4 m back. A car crossing from one junction
  lane to another connection's is not covered.


## 2026-12-18 - Release v8: hivemind cars merge while moving

- **Changed:** one new hivemind arm, `av-v8` = `av-v7` with two merging rules ahead of the link
  (`traffic/sumo_merge.py`) and `traffic.sumo_link:LinkBrakeWish` as the link. *Lane changes* (`MergePactOwn`):
  when a car's route needs the next lane and SUMO blocks the change, each hivemind car within 120 m behind it on
  that lane either yields (it keeps to the fastest speed at which SUMO's own lane-change check lets the car in,
  worked out with the braking figure SUMO has for that car, easing off at no more than 2 m/s²) or, if it could not
  be slow enough before it is beside the car, goes by first at its own speed; when the route needs two lanes, the
  lane beyond starts at once; a regular car that asks is given 1.3 times the road SUMO's rule asks for; on the
  roads before a lane that leads nowhere a car asks for each lane its route needs from the moment it is there.
  *Zipper merges* (`ZipperSlots`): from 250 m out, a hivemind car that would reach the merge point too soon behind
  a car from the other road eases off so that it arrives one car and a link gap behind it. Both only send a wish
  to go slower, which `LinkBrakeWish` (v7's link) sends as the lowest of its own braking and the wishes; SUMO's
  driver and every check stay on, no lane change is commanded and nobody is sped up. The 3D view launcher offers
  v8 and starts on it; the sweep launcher has a **Moving merges (v8)** box and a "Dense v8 test" preset; `smoke`
  runs `av-v8`. New `experiments/merge_stops.py` counts full stops in the 3D view's traffic without the view, by
  where they happened, by what was ahead of the car in its lane when it halted (road open, in a queue behind a
  hivemind car, behind a regular car) and as jams (one standing car and the cars it stops). Fixed in the 3D view
  only: the live scene now tells the layers which cars are regular, as the sweep does, so v5's "room for a regular
  car" rule runs there too. Also in the tree, not part of the release and in no default, preset or smoke run, six
  arms that the measurements behind the release can be run again with: `av-v8-first` (`MergePactAll`: the pact
  without the room for a regular car, asking ahead and the car's own figure), `av-v8-room` (`MergePactRoom`) and
  `av-v8-ahead` (`MergePactAhead`), the two steps between it and `av-v8`; and three sets of corrections that were
  measured and left out, `av-v8-pace` (`MergePactPace`), `av-v8-own-pace` (`MergePactOwnPace`) and `av-v8-next`
  (`MergePactDropBack`, `ZipperSlotsLanes`, `traffic.sumo_link:LinkBrakeWishShort`). The 3D view launcher lists
  `av-v8-first` beside v8, marked as not a release.
- **Effect on tests and results:** `av-v8` is a new arm with new cells. No other arm, the junction hold, the
  runner's columns or repeatability changed, so cells of v7 and earlier arms stay valid (`LinkBrakeEase` gained a
  hook for its let-off rate; what it sends is unchanged, and the `av-hive` and `av-v7` cells of the dense check
  reproduce release v7's to the kilometre). run.json `layer_counts` gains the pact, slot and wish counts. In the
  3D view the layers of v5 to v7 now also open for regular cars, as they always did in sweeps. Outputs made before
  this release name the arms differently: their `av-v8` cells are today's `av-v8-first` and their `av-v8-own`
  cells are today's `av-v8` (the layer stack in each cell's `run.json` says which). New `tests/test_sumo_merge.py`
  (the arithmetic, both rules against a fake SUMO, the link sending the lowest wish, a lane drop, a car with two
  lanes to cross and two cars from a ramp in SUMO itself, each correction, and which corrections each arm has)
  and `tests/test_merge_stops.py`; the launcher tests hold the arms and the launchers together.
- **Tested:** whole suite 263 passed, 19 skipped (the skips need the Isaac `pxr` package, tkinter or map files that
  the cloud install lacks); repository audit clean. In SUMO itself: a lane drop (one car at 37 mph beside a line at 60
  mph): without the pact the car stands 27 s and 14 line cars stop, with it the car changes lane after 6 s at 35 mph
  and nobody stops; two cars from a ramp (an asking car, a car beside it, a hivemind car 20 m behind on the wanted
  lane that was made as a gentle regular draw): the asking car stands when the speed is worked out with the AV type's
  figure and is in after 4.4 s with nobody under 33 mph with the car's own. The 3D view's traffic (600 cars, 50%
  share, 18 counted minutes a seed, thirty seeds a build on the 16-core PC, 0 collisions and 0 teleports in every
  run), v7 against v8: full stops 1,705 to 55 (fewer in every seed; a seed's median 57.5 to 0.5, 15 seeds of thirty
  without one), jams 479 to 22, hivemind cars halting with the road ahead open 503 to 18, stops at the I-10 eastbound
  lane drop 1,355 to 11, seconds stood 19,663 to 194, hard brakes over 3 m/s² 6,444 to 4,380, distance +0.3%. The
  steps to it over the same thirty seeds, full stops: `av-v8-first` 618, `av-v8-room` 205, `av-v8-ahead` 67, `av-v8`
  55 (the last step is not told apart on stops, x 0.82, 0.35 to 2.02 in 95% of seeds drawn again; it removes a cause
  shown in SUMO itself, and hivemind cars miss a quarter fewer splits, 172 against 223, x 0.77, 0.66 to 0.90). The
  sweep's traffic on the PC, 80% share, ten seeds at 2,000 cars and three at 1,400 (0 collisions, 0 teleports, `check
  --strict` without problems), v8 against v7 at 2,000 / 1,400 cars: distance +7.8% (every seed; +6.2 to +9.1 in 95% of
  seeds drawn again) / +16.7%, time standing 21.9% against 25.3% / 11.4% against 17.2%, fuel per km -3.8% / -6.1%,
  hard brakes over 3 m/s² per car-step +2.7% (-3.2 to +8.9) / -35%, over 4.5 m/s² per km -26% / -54%, jerk over 10
  m/s³ per car-step +18% (every seed) / +5%, cars per hour through the I-10 lane drop +2.6% (-3.5 to +8.3) / +7%;
  regular cars' missed splits per 100 legs of the measured window 9.8 against 8.7 at 2,000 cars (x 1.13, 0.95 to 1.36)
  and per 100 scored legs 1.7 against 2.7 at 1,400; hivemind cars' missed splits over the whole run x 0.80 (0.74 to
  0.87) at 2,000 cars. Against `av-v8-first` on the same ten seeds nothing in distance, time standing, braking, fuel
  or the lane drop's flow differs (distance +0.8%, -1.6 to +3.1; the bar set before the runs is passed at both
  densities), and regular cars' missed splits lean higher (x 1.20, 0.96 to 1.50). In four further runs at 2,000 cars
  (v7 and v8, two seeds each) every missed split of the measured window was logged with the cars around it, 505 with
  v7 and 478 with v8: the lane the car needed was a queue standing or crawling beside it in 96% of v7's and 97% of
  v8's, and moving traffic, the case the pact acts on, in 3% and 2%; seven in ten are at two short exits (the ends of
  `w519326495` and `w969805084`). Those checks ran under the arm's earlier name, `av-v8-own` (commit d6a7ade); on the
  released code (08ead33) `av-v8` repeats them car for car (thirty seeds of the view's traffic equal in every field of
  every seed, three seeds at 2,000 cars with `legs.csv` and `cars.csv` identical byte for byte), and `smoke` runs 29
  cells with `check --strict` finding 0 problems and 0 flags. Left out after measuring: `av-v8-pace` (more time
  standing than `av-v8-first` in every seed at 2,000 cars), `av-v8-own-pace` (passes; 51 full stops over thirty seeds,
  not told from 55), `av-v8-next` (302 full stops over thirty seeds), and a pact that keeps a yield when a nearer car
  asks (not in the tree: it ends the one line-on-line stand it was traced from and counts 26 full stops over ten seeds
  where v8 has 15). The dense runs scored by road (the 26 runs made again on the released code with every car-step
  booked to the road the car is on; `legs.csv` identical byte for byte, sums by road equal to each run's totals): the
  model's return loops carry 64% of the car-time and 70% of the distance at 2,000 cars. On the real roads alone, v8
  against v7 over ten seeds: speed +6.2% (+4.6 to +7.5), time standing 23.5% against 26.2%, fuel per km -4.2% (each in
  every seed), hard brakes over 3 m/s² per car-step -21% (-30 to -10), over 4.5 m/s² per km -47% (-56 to -34), jerk
  +14%, missed splits a run 236.4 against 236.8. On the return loops: speed +8.7%, hard brakes over 3 m/s² +14% (+4 to
  +24), over 4.5 m/s² per km +54% (+25 to +93), jerk +21%. At 1,400 cars on the real roads (three seeds): speed
  +10.9%, fuel -8.0%, hard brakes over 3 m/s² -30%. Jerk by cause (seeds 1 to 3 at 2,000 cars with every counted
  car-step logged; logged count equal to the ledger's): of +1.09 counted car-steps per 1,000, +0.78 while the pact or
  a slot eases a car, +0.44 at the link's hand-back to SUMO's driver, +0.30 at the link's braking commands and -0.44
  in SUMO's own driving; +0.67 of it above 34 mph, and all of it in hivemind cars. A copy of the link that ramps its
  commands (not in the tree): jerk 6.45 against v8's 9.05 and v7's 7.37 on one seed at 2,000 cars with less distance
  and more time standing, and 27 full stops over ten seeds of the view's traffic where v8 has 15.
- **Limits:** v8 does not end full stops at merges: 18 hivemind stops with the road ahead open in 540 minutes of the
  view's traffic, at the end of the east five-lane loop (a regular car paces a hivemind car that needs two lanes), at
  the I-10 dead-end lane's end (three stands in nine hours, twice with a regular car passing as the lane ran out) and
  on the approach lanes of two zipper merges (SUMO's emergency braking). At 2,000 cars jerk over 10 m/s³ per car-step
  is 18% above v7's in every seed: it is made by the hivemind cars' commands at speed, and a link that ramps them
  brought full stops back and is not in the release. Regular cars miss as many splits as with v7 or more (x 1.13, 0.95
  to 1.36, over ten seeds). Fleet-wide figures are mostly traffic on the model's return loops (64% of the car-time at
  2,000 cars), in this and every release; the sweep has no columns by road and the scorer used here is not in the
  tree; hard brakes read differently by road (fewer on the real roads, more on the loops), and runs with goals on real
  roads only were not made. A missed split is a car that came to a stand at the end of a lane that does not lead where
  it is going, nearly always beside a standing queue in the lane it needed, where the pact, which slows nobody under 7
  mph, does nothing. Stop counts come from the view's traffic (regular cars without goals) and come in jams: report
  thirty seeds. Most of v7's stops were at one place whose shape is partly the looped model's (a dead-end exit lane).
  A car that does come to a stand is not helped; regular cars behind a merging car cannot be asked; shares under 50%
  were not measured; the two zipper merges at n129 where two lanes of the same road join are not covered by the slots.
  SUMO 1.27.1 keeps 2 x sqrt(acceleration x braking) from the driver type a car was made with (`setAccel` and
  `setDecel` on a car do not reach it), which is why the pact reads each car's own figure; the same figure is in the
  car-following of every car of the uniform AV type in every release since v2, hivemind or plain, so that type is not
  uniform in how hard a car reacts to closing on the car ahead. The same cars carry the same draws in every arm, so
  differences between arms are not touched; nothing was changed there. The six arms beside `av-v8` are not releases.
  Do not report them. [How-to](release-v8.md), [the measurements behind it](moving-merge-v8.md).

## 2026-12-17 - Release v7.2: a green dot on lone hivemind cars in the 3D view

- **Changed:** release v7.1 plus one change to the live 3D view, none to driving code: each hivemind car with no link
  drawn carries a small glowing green dot over its roof, which fades out over 0.4 s while one of its links is drawn
  and back in when the car is on its own (entry below). The panel's **Lone-car dots: on / off** button switches
  the dots; `--lone-dots on|off` sets the start (on, so the 3D view launcher shows them).
- **Effect on tests and results:** none on the sweep: every arm, the junction hold and repeatable runs are v7's, so
  v7 cells stay valid. The dot tests are in `tests/test_hive_links.py`.
- **Tested:** whole suite 221 passed, 18 skipped; repository audit clean. The 3D view launcher's default command in
  Isaac Sim (600 cars, city model, headless): 0 collisions, 118 to 196 dots shown at each log line. Frame rate, with
  other programs using the GPU: dots on 37.7 against off 38.4 frames per second, and in a second pair v7.2 25.8
  against v7.1 29.0.
- **Limits:** no sweep was run again (no driving code changed). The dots are one size, too small to see in the
  widest shots; the fade was checked by a test and the view's log, not caught on camera; the dots cost about 2% to
  11% of the frame rate, measured on a busy GPU only; one PC only. [How-to](release-v7.2.md).

## 2026-12-17 - The live 3D view marks lone hivemind cars with a green dot

- **Changed:** in `scripts/live_isaac_viewer.py`, each hivemind car with no link drawn carries a small glowing green
  dot (0.25 m radius, one size at every distance) hovering over its roof. The dot shrinks away over 0.4 s once one of
  the car's links is drawn and grows back over 0.4 s when the car is on its own again, so a link drawn for a single
  frame barely dents it. A car counts as linked by the same rule that draws its
  roof node (not a report, under 60 m), now one function, `linked_cars`, shared by both. With `--links off` every
  hivemind car has a dot. The panel has a **Lone-car dots: on / off** button (desktop window and in-app panel),
  `--lone-dots on|off` sets the start (on by default), the panel text counts the dots, and scripted tests take a
  `dots` step. Dots cast no shadow and never appear or vanish as instances: a hidden dot rides inside its car.
- **Effect on tests and results:** view only. The traffic server, SUMO, the sweep and every result are unchanged.
  New tests in `tests/test_hive_links.py`: dots only over unlinked hivemind cars (never SUMO cars, never a car with
  a drawn link; reports and links over 60 m do not count), the fade out and back in, a new car in a slot starting
  from nothing, the switch, and the panel button reaching the viewer.
- **Tested:** whole suite 221 passed, 18 skipped; repository audit clean; the USD tests in
  `tests/test_hive_links.py`, skipped without `pxr`, pass with it. In Isaac Sim 6.0.1 (`la-sumo-hive`, 600 cars,
  50% hivemind with the v7 layers, city model, kinematic SUMO replay): dots over the lone hivemind cars and none
  over linked ones; the `dots` step switched them off and on; the log counted dots part way through a fade; 0
  collisions.
- **Limits:** at a fixed size the dots are too small to see in the widest shots (hundreds of metres away). No
  still caught a dot part way through its fade; the fade is checked by the test and the log.

## 2026-12-17 - Release v7.1: the textured city in the 3D view, and a 3D view launcher

- **Changed:** release v7 plus the changes since it, none to driving code: the textured city model for the 3D view
  (entry below), the 3D view's links, brake lights and render defaults (PR 148: links drawn as roof nodes and thin
  segments coloured cyan tight, violet closing, red braking, green speeding up; brake lights on every car; DLAA with
  the denoiser on), the clean-install fixes and handoff guide, and the repository cleanup with its audit. New:
  `view-launcher.cmd` and `tools/view_launcher/`, a window separate from the sweep launcher that starts the live
  view. It offers the scene (`la-sumo-hive`, `la-sumo`, `la-sandbox`), the hivemind layers of v3 to v7 or none (the
  sweep's arms, v7 by default), 600 to 2,000 cars, the share, a **City model** tick box (on by default; off draws
  the standard model), detailed cars or blocks, and the first camera; it shows the exact command, refuses to start
  a second view, and warns while a sweep runs. `--print` gives the command without the window.
- **Effect on tests and results:** none on the sweep: every arm, the junction hold and repeatable runs are v7's, so
  v7 cells stay valid. New `tests/test_view_launcher.py` checks the launcher's commands, and that its layers are
  exactly the sweep's arms.
- **Tested:** whole suite 219 passed, 17 skipped; repository audit clean. On the PC (Isaac Sim 6.0.1, RTX
  5070) the window opened and showed the same command as `--print`; its default command, run headless with
  fixed cameras: city model drawn, 600 cars (300 hivemind with the v7 layers), 75 s, 0 collisions, 0 teleports,
  44.6 frames per second on average with the detailed car models.
- **Limits:** no sweep was run again (no driving code changed; the cleanup found identical cells). The launcher was
  checked on one PC (Windows 11, Isaac Sim 6.0.1, RTX 5070), not on a fresh clone, and needs `.venv-traffic`.
  [How-to](release-v7.1.md).

## 2026-12-17 - The live 3D view can draw the textured city model

- **Changed:** new `highway_usd/la_10_110_city/`, a teammate's environment build of the LA model (December 15): the
  same road decks, lane paint, lane graph, spawn points, signs, origin and units as `highway_usd/la_10_110`, with
  procedural PBR textures, a textured sky dome, detailed buildings, landscaping, sidewalks and street paint, and
  about 10,000 trees, lights, signals and street furniture. Barriers, piers, bridge structure and light poles have
  new shapes inside their old envelopes. `scripts/live_isaac_viewer.py --road-model city` draws it (default
  `standard`, the model as before); with it the view's own sky dome is left off, so the model's textured sky lights
  the scene. `PROVENANCE.md` in the new folder lists the source, what was left out (the flattened `.usdc`) and the
  checks.
- **Effect on tests and results:** view only. SUMO, the sweep, the traffic server and every test still use
  `highway_usd/la_10_110`; no cell changes. New `tests/test_road_model_city.py` checks that both models keep the
  same lane graph, signs, origin, units and deck geometry.
- **Tested:** before adding it, every layer compared with the current model: decks and paint have the same points
  and faces, lane graph and signs byte-identical, sim layer the same apart from materials and the sky; no building,
  tree, prop, sidewalk or landscape geometry inside any lane's space (1.63 m either side of the centre, 0.15 to
  4.2 m up). Repository audit clean. Isaac Sim, headless, `la-sumo-hive` with 600 cars, five fixed cameras on each
  model: cars sit on the city model's lanes as on the standard one, the sky and textures show, 57.1 frames per
  second against 57.2 with the standard model (the PC's RTX 5070).
- **Limits:** about 94 MB more in the repository. Frame rate measured at 600 cars only, not at 1,400 or 2,000.
  `--light dusk` dims only the view's own sun with this model (the model's textured sky and sun stay at day
  strength, as the standard model's own lights already did).

## 2026-12-15 - The repository keeps only what the releases use

- **Changed:** main keeps what release v7 runs or documents: the sweep and every arm from v2 to v7 with the no-link
  controls, the launcher, the live 3D view and its traffic server, the LA road model, their tests, the release
  guides, the handoff guide and the notes they cite. 2,056 files of earlier work were removed (reinforcement
  learning, the Python rule driver and its benchmarks, Isaac Lab and physics cars, lidar and cameras, showcases,
  older road models, frozen evidence, the RL-era roadmaps); `tools/removed-paths.txt` lists them, and branch
  `archive/pre-cleanup-main` keeps the tree as it was (commit 17ea4e4). Links from kept notes to removed files now
  point at the same file in that commit. AGENTS.md describes the stripped `main`, points the old demos, evidence
  and plans at the archive branch, and asks for a clean audit before merging. New `tools/repo_audit.py`, run by CI
  and by `tests/test_repo_audit.py`, fails when a tracked file is unreferenced, an import, arm string, path or link
  dangles, or a removed path comes back.
- **Effect on tests and results:** no simulation code changed. Runs on a fresh clone give the same cells.csv as
  main before the cleanup in every result column (337 of 340; the other three are the step time, the commit and an
  input hash that includes netconvert's time stamp), so v7 cells stay comparable. The test suite keeps every test of
  kept code: 200 tests on Windows CI (5,888 before).
- **Tested:** Windows CI: audit clean, 200 passed, 9 skipped. Fresh clone on Linux, each compared with the same run
  on main: smoke (27 runs, every release arm) and the 10 other built-in arms plus the lane-planning and zipper
  layers (300 cars, 2 minutes) identical, 0 collisions, strict check clean; shared-brake test output identical;
  launcher self-test passes; live traffic server runs (300 cars, 0 collisions); every module imports.
- **Limits:** about 130 modules of earlier work stay because the LA sandbox still imports them (its network, demand
  and stepping come from the rule-driver environment), so the sweep still needs torch. Removing them needs a change
  to the sandbox.

## 2026-12-15 - Handoff guide, and a clean install that runs

- **Changed:** `requirements-ci.txt` adds `libsumo==1.27.1` (a fresh install did not have it, so every cell failed at
  once) and pins `sumo-data==1.27.1` (it resolved to 1.29.0 beside the 1.27.1 simulator). On Windows, pip's
  `libsumo` looks for SUMO's DLLs under `sumo-data`, which has none, and failed to load; `traffic/__init__.py` now
  adds the eclipse-sumo wheel's `bin` folder to the DLL search path (Windows only, `SUMO_HOME` untouched). New
  `documentation/handoff.md`, the one start page for running sweeps on v3 to v7: install, machine check, launcher
  and command line, arm table, which `cells.csv` columns to trust, known issues, and suggested density levels (light
  250, onset 500, congested 1,400 as the main setting, 2,000 as a stress row; a recommendation, the matrix is the
  analyst's). Install notes in `release-v3.md`; the v5 guide's missed-exit cause corrected (two queued exit roads);
  branch names in the guides point at `archive/` branches or `main` after the branch cleanup; a README pointer.
- **Effect on tests:** no driving code changed; cells are unchanged. The Windows CI job now runs the libsumo tests
  it used to skip (about 38 more tests run).
- **Tested:** fresh clone of tag v5 (Linux): `smoke` 23 cells, 0 problems; a 12-cell sweep of the v3 to v5 arms
  with `collect` and `check --strict` clean; launcher self-test PASS. Fresh clone with v7 merged: `smoke` 27 cells (every arm through `av-v7`), 0 problems, 0 collisions.
  Windows CI: all tests pass.
- **Limits:** the launcher window was not re-checked on Windows here; the Isaac view was not checked.
  [Handoff guide](handoff.md).

## 2026-12-15 - Release v7: the link lets go of its braking gradually

- **Changed:** new arm `av-v7` = v6 with `traffic.sumo_link:LinkBrakeEase`: when the link stops braking a linked car,
  the car's braking is wound down at 4 m/s³ before SUMO's driver takes over again, instead of being let off in one
  0.1 s step. Like v5 and v6 it can only send a lower speed, with SUMO's checks on. run.json `layer_counts` gains
  `eased_steps`. Launcher box "Eased let-off (v7)" and a "Dense v7 test" preset; `smoke` runs the new arm.
- **Effect on tests:** adds an arm only; every v6 arm, the junction hold and repeatable runs are unchanged, so v6
  cells stay comparable with v7 cells.
- **Tested (PC, 1,400 cars, 80%, 3 seeds, 0 collisions in 9 runs), against v6:** one-step let-offs -89%, sawtooth
  braking (brake, ease, brake again within 1 s) -74% and jerk over 10 m/s³ -38%, all in every seed; hard brakes over
  3 m/s² -6% and over 4.5 m/s² +8% (neither in every seed); distance +1.4%, fuel and standing time within 1.5%.
  At 2,000 cars (12 runs, 0 collisions, release commit): let-offs -93%, sawtooth -82%, whole-fleet jerk -33% and hard
  brakes over 3 m/s² -14%, all in every seed; distance -1.4% (inside the seed spread), gap unchanged. Release smoke
  check: 27 runs, 0 collisions, strict check clean.
- **Limits:** hard braking is still about twice v3's and the hardest brakes (over 4.5 m/s²) did not change. Smoothness counts come from a scratch probe, not the sweep's columns. [How-to](release-v7.md).

## 2026-12-14 - Release v6: no lane changes inside junctions, and lines close up slowly

- **Changed:** a junction lane hold in `traffic/la_sandbox.py` for every arm: cars keep their lane for the last 1.7 s +
  5 m before the ten junctions with lane-change bans (map unchanged; `HIVEMIND_JUNCTION_HOLD=0` switches it off).
  New arm `av-v6` = v5 with `traffic.sumo_link:LinkBrakeSmooth` (a linked car closes on its hivemind leader only as
  fast as it could stop closing at 1 m/s²). `sumo_sweep.py` starts cells with `PYTHONHASHSEED=0`, so repeated runs
  are identical. Launcher box "Slow close-up (v6)" and a "Dense v6 test" preset; `smoke` runs the new arm.
- **Effect on tests:** the hold changes every arm, so cells from v6 are not comparable with cells from v5 and
  earlier: re-run every arm you compare. With the hold, v5 is +6% over v3 in distance at 2,000 cars (+16% without).
  Hivemind runs from earlier releases varied by up to 2.5% in distance between repeats of the same seed.
- **Tested (PC, 3 seeds):** 0 lane changes inside the ten junctions (about 160 to 210 per 2,000-car run before) and 0
  collisions in 51 runs at 1,400 and 2,000 cars and shares 25 to 100%. v6 against v5 on the release build (2,000 cars,
  80%, 3 seeds): hard braking -13% in every seed, same distance and following gap. v5 against v3 with the hold: distance +6.0% (2,000 cars) and +6.2%
  (1,400). Against the no-link control (2,000 cars): hard braking -85% (every seed), distance +4.5%.
  A repeated run is identical. Release smoke check: 25 runs, 0 collisions, strict check clean.
- **Limits:** the hold costs v5 4.3% distance at 2,000 cars (two of three seeds) and adds 17% hard braking; hard
  braking is still more than twice v3's; human cars miss more exits than under v3 at 2,000 cars. Against the no-link control v6
  cuts hard braking 85%, but the control's gap is wider (1.11 s against 0.57 s). [How-to](release-v6.md).

## 2026-12-13 - Release v5: the link brakes early, and lines make room

- **Changed:** new arm `av-tight-brake-room` = v4 (`av-tight-chain`) + `traffic.sumo_link:LinkBrake` (the step a
  hivemind leader brakes, its hivemind follower may be sent a lower speed; SUMO's checks stay on and nothing is handed
  over, so the link can only slow a car) + `traffic.sumo_room:MergeRoom` (a hivemind follower opens its time gap for a
  blocked human car beside it). Halves `av-tight-brake`, `av-tight-room`. Launcher box "Link braking (v5)" and a
  "Dense v5 test" preset; `smoke` runs the new arm. `traffic/sumo_link.py` holds `LinkBrake` only.
- **Effect on tests:** adds arms only; every v3 and v4 arm and the default arms are unchanged.
- **Tested (2,000 cars, 80%, 3 seeds, 0 collisions):** against v4, hard braking -62% in every seed (0.69 against
  1.81 per 1,000 car-steps), distance +3.6% (inside the seed spread), human cars' distance +4.4%, missed splits
  -10%; against the no-link control at the tight gap, hard braking -86%.
- **Limits:** hard braking is still 2.4 times v3's; the hardest brakes (over 4.5 m/s²) did not improve; human cars'
  missed exits stay above v3. Measured at that one condition only. [How-to](release-v5.md),
  [decision record](tight-following-v4.md).

## 2026-12-13 - Release v4: tight following in lines

- **Changed:** new arm `av-tight-chain` (`traffic.sumo_follow:TightFollow`, a 0.4 s setting behind a hivemind car, on
  SUMO's own driver, + v3's rerouting + `traffic.sumo_chain:ChainFormEase`, lines forming with nobody over the
  limit), `av-tight` (no lines) and the no-link control `av-tight-app` (`traffic.sumo_queue:ShortGapTight`, command
  line only). Launcher box "Tight following (v4)" that adds the arm beside `av-hive`, and a "Dense v4 test" preset.
  `smoke` runs the new arm and its control.
- **Effect on tests:** adds arms only; v3's arms and defaults are unchanged.
- **Tested (2,000 cars, 80%, 3 seeds, 0 collisions):** vehicle-km +47.0% against `av-off`, +11.9% against v3 in
  every seed, median gap at speed 0.56 s (1.44 s in v3); no-link control +36.7%.
- **Limits:** hard braking 6 times v3's (1.81 against 0.29 per 1,000 car-steps); measured at that one condition only.
  Not included: the link controller (rear-end collisions in three versions) and making room for a merging car (worse
  than not doing it). [How-to](release-v4.md), [decision record](tight-following-v4.md).

## 2026-12-12 - Chain forming on the SUMO base: hivemind cars catch up and stay in trains

- **Asked:** "i think they should be actively trying to form the chain for hivemind".
- **Found:** SUMO's IDM never closes on a car doing the same speed (the free-road term), so close following's 0.8 s
  gap was only ever reached in queues.
- **Built:** `traffic/sumo_chain.py` (`ChainForm`: wished speed 1.08 x the limit while catching up, raised further
  once near so the car can stay; no speed commands), controls `ChainFormHold` and `FasterAlways`, variant
  `ChainFormEase`, `ChainMeter`; `experiments/chain_clip.py`, `experiments/chain_report.py`; 5 tests.
- **Measured (three seeds, 1,000 cars, 80%):** open-road hivemind time in a chain 8% to 54%, 0 collisions, hard braking
  unchanged; but goals +37.6% against +46.5% for the current hivemind arm, trip time -8.3% against -12.2%, fuel per km
  +2.8% against -3.9%. Chains form and do not help. Not in any release arm.
- **Pitfall:** the runner's `counted` goals depend on a car's wished speed; see the note.
  [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sumo-chain-forming-v01.md).

## 2026-12-12 - Release v3: frozen map, rerouting in the hivemind arm, launcher, car models

- **Changed:** the SUMO build at its frozen commit b7f56df: network `la-sandbox-net-04` (lane-change bans inside the
  n104/n128 family of junctions, posted speed limits); `av-hive` = close following + rerouting; controls `av-app`,
  `av-gap-app`; the sweep launcher (`tools/sweep_launcher/`); the live view runs the same hivemind arm as the sweep,
  draws links between hivemind cars and supports human car models (code only; the models are local files).
- **Effect on tests:** new map and a new `av-hive` (rerouting added), so v3 cells are not comparable with v2 cells.
- **Tested (3 seeds, 80%):** 0 collisions in 24 runs at 1,400 and 2,000 cars; whole-fleet mean speed against
  `av-off` +36.6% / +34.6% / +31.4% at 1,000 / 1,400 / 2,000 cars, fuel per km -10 to -11%; the no-link control
  (`av-gap-app`) +30.5% / +21.3% / +22.8%.
- **Limits:** hard braking about 3 times `av-off`'s and more time standing at 1,400 and 2,000 cars. Not included:
  tight following and chains (release v4). [How-to](release-v3.md).

## 2026-12-11 - Release v2: the hivemind sim on SUMO's own driver

- **Changed:** the SUMO-base build with the live Isaac view and early lane planning; `experiments/sumo_sweep.py`:
  `av-hive` is now close following (`traffic.sumo_follow:CloseFollow`), new control arms `av-gap` and
  `av-gap-queue`, the old stack kept as `av-hive-v01`, default arms `av-off av-hive av-gap`, `vsav_` pairing against
  `av-off` in cells.csv, and a `smoke` command; the live scene's default layer is close following.
- **Effect on tests:** `av-hive` changed meaning (close following instead of the gap-request stack), so `av-hive`
  cells from before v2 are not comparable.
- **Tested:** release smoke check (300 cars, shares 0/50/100, every arm; 0 collisions, 0 teleports, records add up).
  No sweep was run for the release.
- **Limits:** not included: wave smoothing, the split-reflex variants, the shared-braking safety test.
  [How-to](release-v2.md).

## 2026-12-11 - Baseline v4: human-like perception and start places clear of lane ends (default)

- **Asked:** a test of our car against human-like drivers at 50/50; then "yes" to perception errors plus the start
  fix as the baseline, without slower reflexes.
- **Found:** slower human reflexes (action step above 0.1 s) double the humans' missed splits beside AV cars
  (6.5 to 13.1 per 100 legs, 3 seeds); perception errors do not. A start-up collision in seed 3 came from a car
  placed 40 m before its lane's end.
- **Built:** `baseline-v4` (default), `+start2` sets; `baseline-v3` stays selectable.

## 2026-12-11 - Driver sets with human-like perception and reflexes (variants, not the default)

- **Asked:** "we should have perception and reflexes also be human-like"; humans "in optimal condition", not
  distracted or aggressive.
- **Built:** `--drivers baseline-v3p` (SUMO driver-state device on human cars, sized after the Human Driver Model),
  `baseline-v3h` (the same plus a decision every 0.3 to 0.7 s), `baseline-v3e` (Extended IDM cross-check);
  `UniformAV` switches the device off on AV cars; type `<param>` elements in the sandbox demand file.
- **Found:** SUMO 1.27.1's device wraps reaction intervals of 0.8 s and more, so the interval is capped at 0.7 s.
- **Measured:** all-human, 1,000 cars, seed 1, 30 min: 36.3 to 33.3 mph, fuel 8.19 to 8.69 L/100 km, hard braking
  0.14 to 0.95 per 1,000 steps, 0 collisions (`documentation/driver-traits-v01.md`).

## 2026-12-11 - Sweep: cars per hour through the bottlenecks, hivemind and regular apart

- **Asked:** bottleneck cars per hour as one of the target metrics (with trip time per goal, missed exits, fuel per km).
- **Built:** `traffic/bottleneck_flow.py` (five bottlenecks, counted on the road just past each, after the warm-up,
  in 5-minute blocks, with the share of time a queue stands before it); `bottlenecks.json` and `bottlenecks` in
  run.json; `flow_*` columns in cells.csv; `tests/test_bottleneck_flow.py`.
- **First reading:** 1,000 cars, 50% av-off, seed 1: I-10 eastbound lane drop 1,518 cars/h, n104 through 1,254.

## 2026-12-11 - New baseline on the SUMO build: fitted human drivers, uniform AV arms, random starts, 65 mph (default)

- **Asked:** SUMO cars that "act more similar to real drivers"; hivemind cars as "uniform base drivers"; drivers that
  "react at different speeds"; cars that do not "spawn in so uniformly"; "raise the speed limit ... to match the
  actual speed limit"; then "yes" to all of it as the new baseline, reaction times off.
- **Built:** `traffic/driver_traits.py` (trait sets per place slot from IDM fits, `UniformAV` layer, random start,
  network limits), `--drivers` in `experiments/sumo_sweep.py` and `experiments/goal_legs_run.py` (default
  `baseline-v3`; `v2` is the old scene), sweep arms `av-off` and `av-hive`, traits in the input hash,
  `experiments/wave_probe.py`, `tests/test_driver_traits.py`.
- **Measured (one seed, all-SUMO):** at 1,000 cars 40.5 -> 35.2 mph, hard braking 4.15 -> 0.13 per 1,000 car-steps,
  fuel 7.35 -> 8.34 L/100 km; at 1,400 cars 31.6 -> 27.0 mph. No spontaneous waves under any driver set; every
  collision is at junction n104 at walking pace, in both scenes. Earlier numbers are not comparable with new ones.
- **Note:** `documentation/driver-traits-v01.md`.

## Before December 11, 2026

Earlier entries (the reinforcement-learning, rule-driver and physics-car work, October to December 11, 2026)
are in the [change log before the cleanup](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/CHANGELOG.md).
The code and documents they describe were removed from `main` on December 15, 2026, and stay in commit `17ea4e4`
(branch `archive/pre-cleanup-main`).
