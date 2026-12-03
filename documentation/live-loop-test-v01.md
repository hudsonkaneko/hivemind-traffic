# Live loop test v01: the hive-mind policy in an open-ended I-110 scene, with sliders, in Isaac Sim

Branch `2026-12-03-isaac-live-test`, December 3, 2026. The user asked for a branch "responsible for testing if the
policy works in the simulation and runs properly". The criteria were:

- a slider for how many vehicles are on the road;
- a slider for how many of them the policy controls versus SUMO;
- Isaac Sim actually opening on this computer;
- the I-110 road looping, so cars run "perpetually" with "a good density of cars at all times on all parts of the
  road";
- research into how large-scale games instance or reference vehicles to avoid lag, using OpenUSD referencing,
  instancing and payloads.

**What the cars are.** SUMO moves every car. The hive-mind driver `rule:hivemind-v05` decides for our cars every
0.1 s, inside the benchmark's own environment class (HivemindEnv). Isaac Sim draws SUMO's poses, blended between
0.1 s frames. Everything on screen is a **kinematic replay of a live SUMO run, not physics**. This is a test scene,
not a benchmark row:

- no gate, ledger or held-out row is involved;
- no environment file was edited;
- nothing was trained.

## How to open it

From the worktree root:

```powershell
C:\isaacsim\python.bat scripts\live_isaac_viewer.py --out outputs\live-loop\my-run --launch-server --total 100 --ours 10
```

This starts the traffic server (`experiments/live_traffic_server.py`, traffic venv), headless Isaac Sim, and the
window "Live loop test". The window shows Isaac Sim's RTX render and holds the controls:

- **Cars in the scene** (10–250): SUMO cars are added into free gaps or taken off while the scene runs.
- **Cars the policy drives** (0–24): changing it starts a new scene with the same total.
- **New scene**, **Pause / resume**, **Car detail: full / proxy**.
- **Cameras**: Merge (the default), Overview, Follow policy car, Chase.

Policy cars carry a yellow-orange roof marker and underglow; SUMO cars are plain. The text block gives:

- simulated time, real-time factor, step time and viewer FPS;
- cars in the scene, on the road and waiting to enter;
- collisions, teleports, and hard brakes by policy cars;
- how many cars the loop has brought back;
- cars per km per lane on each section.

The traffic server writes the same numbers once per simulated second to `<out>/traffic/health.jsonl`. Closing the
window stops all three processes.

### Why the picture comes through a separate window

Isaac Sim's own window crashes on this workstation about 10 seconds after it opens. The crash is an access violation
in NVIDIA's shader compiler (`nvgpucomp64`, `nvrtum64` or `nvoglv64`). It happened in every case tried:

- an empty stage;
- the stock `isaac-sim.bat`;
- each renderer setting tried: Fabric off, DLSS and frame generation off, PathTracing, RaytracedLighting, RTX effects
  off, async rendering and multi-GPU off.

The software is Isaac Sim 6.0.1-rc.7 and NVIDIA driver 621.01 on an RTX 5070. Headless Isaac Sim renders cleanly.

So by default (`--window desktop`) Isaac Sim runs headless and each rendered frame is captured and sent to
`scripts/live_window.py`, a plain Tk window in the traffic venv. Every frame shown is Isaac Sim's render; the window
draws only the controls.

`--window isaac` uses Isaac Sim's own window and panel. It is there for a machine, or a future driver, where that
window works. Changing the driver is the user's call; this branch did not touch it.

## The loop

The loop is in `traffic/live_loop.py` (`LiveLoopEnv`, a subclass of HivemindEnv; `LiveLoop`, the clock-free scene).

- **Network.** The benchmark's I-110 network, unchanged: sb1–sb5 (4–5 lanes) plus the MLK on-ramp. A lap is about
  750 m.
- **Recycling.** A car within 12 m of the end of sb5 is taken off and put back at the start. It returns on sb1, or
  with probability 0.12 at the start of the MLK ramp, so the merge keeps happening.
  - A SUMO car comes back under a new id.
  - A policy car comes back under its own id a step later and is handed back to the policy once SUMO has placed it.
    It gets the environment's control modes, fresh post-merge trackers and a fresh observation history.
  - SUMO places a returning car only where its insertion check finds room, so the loop never creates an overlap.

  A closed SUMO ring was not used: it would need a return edge, and the environment's lane graph measures every route
  to its last edge.
- **Starting a scene.** The cars are spread evenly over every lane of the whole road and the ramp. Policy cars are
  spread through the traffic. The start speed is 12 m/s or less: SUMO aborts a start above the ramp's 13.4 m/s limit.
  - The auxiliary lane on sb3 (which ends) and the ramp keep their last 40 m clear.
  - If SUMO refuses a packed start, the scene starts with 120, then 80, then 40 cars, and the rest join in free gaps.
  - A sweep of starts gave all cars on the road at 10, 30, 60, 80, 100, 150 and 250 cars. The one exception was a
    200-car start (seed 4), which put 148 on the road and the rest waiting.
- **Raising the total live.** New SUMO cars go into the middle of free gaps.
  - Each takes the slower neighbour's speed (at most 0.9 of the lane limit) and keeps 2 s plus the minimum gap to the
    cars ahead and behind, so nobody brakes for it.
  - A car SUMO has not placed within 2 s is taken back and tried again.
  - At highway speed with a 2 s gap the road holds only about 100 cars. A 1 s gap did not help: SUMO's insertion
    check still refused most places. So if more than 10 asked-for cars have no room, the scene starts again, packed
    at the new total, and the window says so ("115 cars had no room at speed; the scene started again with 200 cars").
- **Lowering the total** removes waiting cars first, then SUMO cars at random.
- **Speed.** At 150 cars with 24 policy cars the environment took 179 ms per 0.1 s step. Three caches on the lane
  graph instance (`cache_lane_graph`) brought this down; it is the live process only, and no file is changed:
  - `allowed(route)` per route;
  - `distances` per lane, route and direction;
  - `occupancy_states` once per step.

  After the caches, steps take about 30 ms at 80 cars / 8 ours, 60–90 ms at 150 / 12, and about 90–115 ms at
  200–250 / 20–24. The last is slightly slower than real time: the window then shows a real-time factor of 0.8–0.9.
  `tests/test_live_loop.py` checks every cached answer against the original over 20 live steps.

## Results

All of the following ran on this workstation on December 3, 2026, in SUMO 1.27.1 with libsumo. Collisions and
teleports are SUMO's own counts.

### Isaac Sim with the window (scripted slider moves, as a person would make them)

The final run is `outputs/live-loop/window-test-06`: 332 s, with eleven window screenshots, each looked at.

| Scene (cars / policy cars) | Seconds | Cars on road | Policy cars on road (min) | Collisions | Teleports | Hard brakes, policy | Min cars/km/lane over the six sections |
|---|---|---|---|---|---|---|---|
| 100 / 10 | 22 | 98–100 | 10 of 10 | 0 | 0 | 0 | 11.7 |
| 200 / 10 (raised live, restarted packed) | 19 | 199–200 | 9 of 10 | 0 | 0 | 0 | 27.3 |
| 200 → 60 / 24 | 42 | 59–160 | 23 of 24 | 0 | 0 | 1 | 3.9 (at 60 cars) |
| 60 / 0 | 15 | 60 | – | 0 | 0 | – | 3.9 |
| 150 / 12, then looping | 230 | 141–150 | 10 of 12 | 0 | 0 | 0 | 11.7 |

In the 230 s loop, 320 SUMO cars and 25 policy cars went round and came back; all 25 policy cars were handed back to
the policy. The viewer ran at 72–85 FPS (median 78), and the scene held real time except at 24 policy cars on 200
cars (0.83).

An earlier run (`window-test-03`, before the last start fixes) looped 120 / 12 for 282 s:

- 371 SUMO and 36 policy cars recycled;
- 0 collisions and 0 teleports;
- every section at 11.7 cars/km/lane or more;
- real time throughout.

"Min cars/km/lane" is the lowest reading per section after the first 3 s. At 60 cars the end section sb5 sometimes
falls to 3.9. At 100 cars and above, every section had cars at every reading.

Two things on screen are not faults of the loop:

- At 150 cars the ramp fills into a queue waiting to merge (up to 74 cars/km).
- One SUMO car braked hard at the ramp end in one run (SUMO's emergency-braking warning).

**What the screenshots show.**

- Merge view: the policy cars (marked) among SUMO cars at 100, 150 and 200 cars.
- At 200 / 24, about one car in eight is marked.
- Chase and follow views: policy cars running in traffic.
- The proxy detail: block cars.
- The sliders follow each scripted move.

**Not checked.** The window's screenshots come from scripted moves, not from a person dragging the sliders.
Dragging sends the same messages.

### Fleet rendering benchmark (the research's first check)

The benchmark is `outputs/live-loop/bench-01/bench.json`, run with `--bench 100,300,600`:

- headless Isaac Sim at 1280×720;
- the full Americano car model;
- synthetic cars moving along the SUMO lanes;
- 240 frames after 60 warm-up frames;
- 600 slots in every mode.

| Fleet mode | 100 cars | 300 cars | 600 cars | USD write per frame at 600 |
|---|---|---|---|---|
| One PointInstancer, two prototypes (the default) | 148 FPS (6.7 ms) | 118 FPS (8.5 ms) | 99 FPS (10.1 ms) | 1.4 ms |
| One prim per car, instanceable references | 96 FPS (10.5 ms) | 45 FPS (22.2 ms) | 26 FPS (39.0 ms) | 12.9 ms |
| One prim per car, plain references | 38 FPS (26.1 ms) | 16 FPS (64.1 ms) | 9 FPS (115.3 ms) | 57.9 ms |

A caveat on fairness: the per-car modes put both a SUMO and a Policy reference under every slot, with one hidden.
That doubles their referenced geometry. The PointInstancer holds each prototype once.

The ordering agrees with the research's (NVIDIA's forum: one array write against N transform writes). The size of the
gap is this machine's measurement.

## OpenUSD in the scene

These are in `scripts/live_isaac_viewer.py`; the layers are written once per run into `<out>/layers`.

- **Payload.** The road (`road.usda`, built from the SUMO lane shapes) is a payload on `/World/Road`. The full car
  model is a payload inside each car prototype.
- **References.** Both prototypes reference `vehicles.usda`, the one layer that holds the cars.
- **Variant set `detail`.** `full` is the SimReady Americano i7 EV with physics switched off in an override; `proxy`
  is a block car. The window's button switches it.
- **Instancing.** The default is a `UsdGeom.PointInstancer` with fixed slots, written each frame as three arrays.
  `invisibleIds` hides the unused slots. The research found it does not work under Fabric on Isaac Sim 5.1, so unused
  slots are also parked 500 m below the road. Whether `invisibleIds` itself took effect on 6.0.1 was not checked. `--fleet-mode instanceable` (scene-graph instancing) and `plain` are kept for comparison.

The research notes are in `documentation/large-traffic-rendering-research-v01.md`.

## Files

| File | What it is |
|---|---|
| `traffic/live_loop.py` | Layout, recycling loop, live total, lane-graph caches, `LiveLoop` |
| `experiments/live_traffic_server.py` | Traffic side: SUMO plus policy paced to the clock, slider commands, `health.jsonl` |
| `scripts/live_isaac_viewer.py` | Isaac Sim side: USD layers, fleet modes, cameras, frame capture, scripted test, `--bench` |
| `scripts/live_window.py` | The desktop window: render, sliders, buttons, screenshots |
| `tests/test_live_loop.py` | Layout, cache equivalence over live calls, loop and total changes (3 tests) |
| `documentation/large-traffic-rendering-research-v01.md` | Research: games, traffic sims, OpenUSD, Isaac Sim |

Outputs stay out of Git in `outputs/live-loop/`:

- `window-test-01` to `window-test-06`;
- `bench-01`;
- `server-test-03` to `server-test-07`.

## Open

- Isaac Sim's own window on this machine (driver or Isaac Sim version: the user's decision).
- Above about 200 cars with 24 policy cars, the scene runs at 0.8–0.9 of real time. The policy's per-step cost
  (environment observations for 24 cars) is the limit, not rendering.
- The loop puts returning cars back at the start of sb1 or the ramp. It does not model upstream traffic, so the
  inflow is whatever leaves sb5.
