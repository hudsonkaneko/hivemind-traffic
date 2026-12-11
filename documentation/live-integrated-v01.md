# Live Isaac Sim view of the integration stack (route layer + cooperation)

December 11, 2026. This builds on the LA sandbox viewer (`documentation/la-sandbox-v01.md`). It is the same
kinematic SUMO run drawn in Isaac Sim, not physics.

## What it is

`--scene la-integrated` runs one share-sweep cell with no end (`experiments/share_sweep.Cell`, used through
`traffic/live_integrated.py`). The cell uses everything `share_sweep.py cell` uses:

- the same placement and nested choice of hivemind cars
- the `hive` arm
- the route layer and the cooperation layer (`share_sweep.COOP`), with the softer following bound that the route
  layer installs
- goal legs, the safety counts and quiet mode

The only thing left out is the per-leg burden, which only reads. `run_cell` now steps the same `Cell`. A 150-car
cell at 50% gave the same per-car samples, policy-car logs and actions before and after this change.

The viewer colours each car by its role:

| Colour | Car |
| --- | --- |
| Grey | SUMO car |
| Orange | hivemind car |
| Red | hivemind car asking for a gap |
| Green | hivemind car opening a gap for one |

The stats panel shows how many cars are asking and helping right now, and the buffer level.

## Run it (Hudson's PC)

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-integrated --launch-server --view free --vehicle proxy --out outputs/live-loop/integrated

The defaults are 600 cars at 50% hivemind (`--total`, `--share`). The window's sliders start a new scene, the same
way a new sweep cell would.

**Live** (above): every 0.1 s update from SUMO is drawn as soon as it arrives. Between updates, cars glide at the
render rate. The blend uses the measured time between arrivals, so motion stays smooth when the sim runs slower
than real time. It just plays in slow motion.

**Buffer ahead** (for a demo at real-time speed): add `--buffer 120`. The server runs as fast as it can, and the
viewer keeps every frame. It starts playing at 1x once 120 simulated seconds are buffered. If playback catches up
with the server, it waits ("buffering") until the buffer refills. `--play-speed` changes the playback rate. The
free camera and all views work as usual. Only the traffic is from earlier. Memory use is about 200 MB for 10
simulated minutes at 600 cars.

How long the buffer lasts: it fills at the sim's speed and drains at 1x. If the sim runs at a fraction r of real
time, P seconds of buffer gives about P / (1 - r) seconds of real-time playback before playback has to pause and
refill. At 600 cars and 50% hivemind the sim runs at roughly 0.1x, so a 5-minute demo needs about 50 minutes of
filling. Start the viewer that long before the demo, or lower `--total`. At 150 cars, 50%, the cloud's 4 cores ran
at 1.0x real time, so no buffer is needed there.

## Checked here (cloud, no Isaac Sim)

- The server ran `la-integrated` at 150 cars and 50% for 3 minutes of simulated time. A test client received 1,888
  frames with all four roles present. A share change to 30% started a new scene. There were 0 collisions.
- `tests/test_live_integrated.py` covers the roles, the blend and the buffer's preroll, playback, stall and reset
  on a new scene.
- Not checked: the Isaac Sim render itself. The four car prototypes and the buffer gauge have not been seen on
  screen yet.
