# Live loop test v02: the LA I-10/I-110 model, its loops, and the policy on its Adams on-ramp

Branch `2026-12-03-isaac-live-test`, December 3, 2026. This follows v01 (`live-loop-test-v01.md`). v01 ran on the
older I-110 MLK corridor. On being shown the LA model's source folder, the user said "u should've been using that
model the whole time...". That is right: on November 18 the user made the LA model the primary model for simulation.
v02 moves the live test onto it.

The model is `highway_usd/la_10_110`, the repository's copy of the LA I-10/I-110 package, built from OpenStreetMap
(ODbL). It was read only; no file of it was changed.

**What the cars are.** Everything drawn is a **kinematic replay of live SUMO runs, not physics**.

- On the Adams on-ramp corridor, the hive-mind driver `rule:hivemind-v05` decides for our cars every 0.1 s. It does
  this inside the benchmark's own environment class (HivemindEnv), and SUMO drives the rest of the corridor's cars.
- On the rest of the model, SUMO drives every car.

This is a test scene, not a benchmark row:

- no gate, ledger or held-out row is involved;
- no environment file was edited;
- nothing was trained.

## How to open it

From the worktree root:

```powershell
C:\isaacsim\python.bat scripts\live_isaac_viewer.py --out outputs\live-loop\my-run --launch-server --total 1500 --ours 24
```

`--scene la` is the default. The window and its controls are v01's:

- **Cars in the scene** goes up to 2,500.
- **Cars the policy drives** goes from 0 to 24.
- **Merge** looks at the Adams on-ramp. **Overview** and **Loops** use the model's own cameras. **Follow policy car**
  and **Chase** follow our cars.

Two other scenes:

- `--scene la-sumo` is the same model with SUMO driving every car, including the marked ones.
- `--scene i110` is v01's corridor.

## The LA network with its loops

`traffic/la_loop_network.py` builds one SUMO network from the model's lane graph (`lanegraph.json`):

- **Size.** One edge per way: 149 ways and 341 lanes.
- **Coordinates.** The model's own ENU metres, so SUMO positions are model positions, with the deck height.
- **Lanes.** The model counts lanes from the left and SUMO from the right; lane `k` of an `n`-lane way is SUMO lane
  `n-1-k`.
- **Connections.** Lane by lane, from the lane graph's successors.

The model routes every freeway carriageway that leaves the mapped area around an elevated loop and back in. There are
four loops: NW 4,307 m, NE 3,517 m, SW 3,103 m and SE 2,776 m, each 5 lanes. The largest strongly connected set of
ways is 117 ways with 296 lanes. Every car drives only on that set, and its route is lengthened with random successor
roads before it runs out. No car leaves, and on the whole model no car is recycled or teleported.

netconvert built the network with 16 warnings:

- speed reductions at four sharp joins;
- steep grades on short edges, where the lane graph's deck heights step.

These were not changed.

`traffic/la_live.py` holds the scenes:

- **`LaLive` / `LaLoop`: the whole model in SUMO.**
  - A scene's cars are spread evenly over every circulating lane, 30 m apart.
  - Live raises go into free places; lowering the total removes cars at random.
  - SUMO refuses a few start places near junctions (6 of 1,500 at seed 1), and those cars are dropped.
- **`LaPolicyLoop`: the policy on the model, the default.** Two SUMO runs are drawn as one scene:
  - *Corridor.* v01's live loop (`LiveLoop`) on hivemind-train row 20, `A1-adams-16of16`. Its network is the
    benchmark's `la-110-sb-adams-onramp`: southbound CA-110 at the Adams on-ramp, cut from this same lane graph in
    model coordinates. The policy drives our cars there. A car at the corridor's end returns to its start, as in v01.
  - *Background.* `LaLive` on the whole model.
  - *Drawing.* Background cars are not drawn while they are on the corridor's eight ways (six through, two ramp), so
    the corridor shows the policy run only.
  - *Car counts.* The total is split by lane length. The corridor is 2.5% of the circulating lane length, with at
    least 20 cars more than ours.

**What the combined scene does not do.** The two runs do not exchange cars:

- A background car reaching the corridor disappears there and reappears beyond it.
- Our cars go round the corridor, not round the model's loops.

Making our cars drive the whole model would need the environment to handle a road other than sb1–sb5. That layout is
hard-coded in the pinned environment files (`highway_flow_env.py`, `highway_population_env.py`, `i110_merge_env.py`),
so it was not attempted.

## Results

All of the following ran on this workstation on December 3, 2026, in SUMO 1.27.1.

### SUMO only, the whole model (`LaLive`, no window)

1,500 cars were placed and 1,494 were on the road. Over 300 s:

- 0 collisions, 0 teleports and 0 emergency stops;
- 6.6 ms per step.

At 300 s there were 17.3 cars/km/lane on the interchange and 11.5 on the loops.

### Combined scene, no window (`LaPolicyLoop`, 1,500 cars, 24 ours, seed 1, 120 s)

| Time | Cars | Collisions | Teleports | Hard brakes, ours | Ours recycled | Corridor cars/km/lane | Interchange | Loops | Step |
|---|---|---|---|---|---|---|---|---|---|
| 30 s | 1,504 | 0 | 0 | 0 | 15 | 12.5–22.7 (ramp 41.5) | 9.6 | 15.2 | 91 ms |
| 60 s | 1,504 | 0 | 0 | 2 | 30 | 13.7–21.9 (ramp 57.0) | 10.0 | 15.0 | 90 ms |
| 120 s | 1,504 | 0 | 0 | 19 | 59 | 10.5–18.8 (ramp 103.7) | 11.2 | 14.4 | 107 ms |

All 59 of our recycled cars were handed back to the policy. Changing the total to 800 and then 2,000 left 800 and
2,000 in the scene. Restarting at 1,000 / 6 gave 995 cars with 6 ours.

Two things to watch:

- **The ramp filled (before the ramp cap below).** The Adams ramp reached 103.7 cars/km at 120 s, a standing queue.
  v01's MLK ramp did the same at 150 cars (74 cars/km). With every car SUMO-driven, the ramp jammed as well: 22 of
  23 ramp cars stood still at 150 s. So the cause is the loop's 12% return to the ramp, not the policy.
- **Speed.** A step takes 90–107 ms at 24 of our cars: about real time, slightly under at times. The corridor
  environment runs through TraCI (libsumo holds only one SUMO per process, and the background has it). The cost is
  the policy's observations, as in v01.

### Isaac Sim with the window

The final run is `outputs/live-loop/la-window-03`: 347 s of scripted slider and camera moves, with seven window
screenshots, each looked at. An earlier run (`la-window-02`) found two faults:

- the Merge camera still showed the model's interchange camera, not Adams;
- the Adams ramp became a standing queue (109 cars/km).

Both are fixed in la-window-03.

| Scene (cars / ours) | Seconds | Cars on road | Collisions | Teleports | Hard brakes, ours | Real-time factor | Step |
|---|---|---|---|---|---|---|---|
| 1,500 → 2,000 / 24 | 44 | 1,452–1,928 | 0 | 0 | 0 | 0.72–0.93 | 114–140 ms |
| 2,000 / 6 | 25 | 1,929–1,936 | 0 | 0 | 10 | 1.00 | 51–56 ms |
| 2,000 / 24, looping | 183 | 1,928–1,955 | 0 | 0 | 0 | 0.74 | 104–141 ms |

In the last scene, 99 of our cars went round the corridor and were handed back to the policy. Densities held at:

- interchange: 12–15 cars/km/lane;
- loops: 19–21;
- corridor: 12.5–19.

The viewer drew at 38–46 FPS.

**What the screenshots show.**

- Merge: the Adams on-ramp joining southbound CA-110 on the model's deck, with marked policy cars among SUMO cars, at
  1,500 / 24, 2,000 / 6 and 2,000 / 24.
- Chase and follow: policy cars driving on the model's 3-lane deck.
- Overview: the model.
- The sliders follow each scripted move.

**Not as wanted.**

- **Speed.** At 24 of our cars the scene ran at about 0.74 of real time in the window run, against 0.9–1.0 without
  the window. The policy's step (environment observations for 24 cars through TraCI) is the limit. At 6 cars of ours
  it held real time.
- **Ghosting.** Right after a scene change, the 0.1 s blending draws a few cars smeared for a moment (screenshot
  `d-merge-2000-6`, 19 s into a new scene).
- **SUMO's ramp cars.** With the ramp capped at 8 cars and every car SUMO-driven, all 8 ramp cars stood at the ramp
  end at 50, 100 and 150 s: SUMO's yield rule there rarely finds a gap. With 24 cars of ours, 1 of 8 stood at 50 and
  100 s and 8 of 8 at 150 s. This is a 150 s headless check, not a graded result.

**The ramp cap (`traffic/live_loop.py`).** A returning car goes to the ramp with probability 0.12 only while the ramp
holds fewer than 8 cars, counting both cars on it and cars waiting for it. Otherwise it goes to the start of the
main road. This is a scene setting and changes nothing in the environment. It applies to `--scene i110` too.

## Files

| File | What it is |
|---|---|
| `traffic/la_loop_network.py` | The LA model's lane graph as one SUMO network, its circulating set, route extension |
| `traffic/la_live.py` | `LaLive`/`LaLoop` (the whole model in SUMO) and `LaPolicyLoop` (the policy on the Adams corridor inside it) |
| `traffic/live_loop.py` | `LiveLoop(row=...)`: the corridor scene can use another benchmark row (`LA_ROW` = 20) |
| `experiments/live_traffic_server.py` | `--scene la` (default), `la-sumo`, `i110` |
| `scripts/live_isaac_viewer.py` | The LA model as the road payload, its cameras, the Adams merge view, `--test @file` |
| `tests/test_la_live.py` | Lane order, the circulating set, the built network, a whole-model run, the combined scene |

The LA corridor networks (`outputs/highway-flow-rl/v12/la-corridors-exact-01`) are kept out of Git. This worktree
uses a copy from the policy worktree.

## Addendum: the policy-share slider (December 3, 2026)

The window has a third slider, **Policy share of the section it drives (%)**. The policy drives only on the Adams
corridor. That section keeps the same number of cars at any share: its share of the lane length, 20 to 160
(`LaPolicyLoop.corridor_cars`). The slider sets how many of those cars the policy drives.

- **The policy's limit.** It has at most 24 cars, the benchmark's slot count in the pinned environment. At 2,000 cars
  the section holds 51, so the share stops at 47% (24 of 51), and the window says so. 100% is possible only while the
  section holds 24 cars or fewer, which happens at about 945 cars in the scene or fewer.
- **Live readout.** A stats line gives the section's mean speed now, overall and for policy and SUMO cars apart. It is
  a live reading for watching, not a measured result.
- **Run `outputs/live-loop/la-share-02`.** 2,000 cars, share 0 → 25 → 50%. It gave 0, 13 and 24 policy cars, with the
  section at 51 cars throughout, 0 collisions and 0 teleports. Each move sent one command and both sliders followed.
- **Faults found and fixed.**
  - The window echoed the reported share back, so 50% became 45%.
  - The car-count slider did not follow a share move.
- **Still wrong.**
  - Moving cars smear in the window. Denoiser off (the default now) does not remove it, and FXAA
    (`--antialias fxaa`) does not either; the cause is not found.
  - Everything shown is a kinematic SUMO replay, not physics.

**What it is not.** This is a demonstration, not the paper's measurement. A paper needs a share sweep run offline on
fixed traffic patterns, with SUMO-only and non-cooperative baselines and whole-traffic measures. It has not been
planned or run.

## Addendum, December 3, 2026: pins over the policy's cars

The user: "take a new screenshot of the center part of the sim with markers indicating which cars are driven by the
policy".

- `scripts/live_isaac_viewer.py --markers METRES` puts a pin over every car the policy drives: a ball of that
  radius on a pole, in the policy's colour. Off by default (0).
- Run `outputs/live-loop/la-markers-01` (kinematic SUMO replay, headless Isaac Sim, `--markers 2.5`): 2,000 cars,
  24 driven by `rule:hivemind-v05` among the 51 on the Adams section, four screenshots of the centre, 0 collisions,
  0 teleports. The pins render yellow because the colour is emissive.
- Moving cars still show the short streak noted above.
