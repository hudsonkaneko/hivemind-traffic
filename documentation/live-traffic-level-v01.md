# The live scene at 1,500 cars, and how to run it from a fresh checkout (v01)

December 7, 2026. Branch `2026-12-03-isaac-live-test` (the same commits are pushed as `2026-12-03-la-live-loop`).
All SUMO (kinematic, not physics). Development runs outside the study ledger: no benchmark row, no held-out row,
nothing trained, no gate or environment rule changed.

## What the user asked

After the lane-change rule what-if (`ramp-make-room-whatif-v01.md`) the question was "Lower the live scene from
2,000 to 1,500 cars?". The user: "Yes, 1,500 cars. i also need a video made of the current progress once you are
done with that for a check in. make sure to be commiting changes too so my teammates can access the most updated
model and simulation application".

## In short

- **The LA scene now starts at 1,500 cars with 24 of them the policy's** when no count is given
  (`scripts/live_isaac_viewer.py`, `experiments/live_traffic_server.py`), and
  `experiments/live_merge_check.py run` measures at 1,500. The sliders still go to 2,500.
- **Measured with driver v15-ramp on 16 seeds no run had used (41 to 56):** the lane the Adams ramp joins is
  under 30 mph on 2 seeds instead of 9, and the delay of every car through the merge area falls by two thirds.
- **It costs hard braking by our cars: 251 steps against 77.** At 1,500 cars the main road runs at 50 to 60 mph
  beside a 45 mph ramp. On 2 of the 16 seeds a ramp car of ours loses its gap, brakes to a stop at the end of
  the ramp and waits there (18 s on seed 44) while main-road cars of ours brake at 4.5 m/s² for it. That is the
  next thing to fix in the driver; it is not fixed here. (Fixed afterwards by driver v16-ramp:
  `ramp-stall-driver-v01.md`.)
- **A teammate's checkout can now start the app:** the viewer looked for the traffic environment's Python and the
  prepared car at the maintainer's paths only. It now looks in the checkout first (section 3).

## 1. What changed in the code

| File | Change |
|---|---|
| `experiments/live_traffic_server.py` | `DEFAULTS` and `defaults(scene, total, ours)`: 1,500 / 24 on the LA model, 80 / 8 on `i110`, when `--total` or `--ours` is not given |
| `scripts/live_isaac_viewer.py` | the same level when not given; `traffic_python()` and `simready_vehicle()` find the traffic Python and the prepared car in the checkout before the maintainer's |
| `experiments/live_merge_check.py` | `run --total` is 1,500 by default (it was 2,000; every run before this note was at 2,000 unless its note says otherwise) |

Before, with no count the app started at 80 cars with 8 the policy's (the older corridor's level), and every run
on the LA model passed 2,000 by hand. Nothing else of the scene changed: the same network, zipper merge node,
SUMO driver profiles and policy driver (`rule:hivemind-v15-ramp`).

## 2. What it measured

`experiments/live_merge_check.py run --total 1500` and `--total 2000`, driver v15-ramp, 24 cars ours, seeds 41 to
56, 180 s each (`outputs/live-loop/traffic-level/t1500-s*`, `t2000-s*`). The measures are those of
`ramp-commit-driver-v01.md` section 4.

| | 2,000 cars | 1,500 cars |
|---|---|---|
| Seeds with the joined lane under 30 mph | 9 of 16 | 2 of 16 (43, 48) |
| Joined lane, last 160 m, mean of seeds | 32.1 mph | 45.3 mph |
| Delay of every car through the merge area | 6,610 s | 2,194 s |
| Main-road car through the area, mean (90th) | 31.4 (38.5) s | 26.3 (29.4) s |
| Ramp car through the area, mean (90th) | 26.8 (31.7) s | 23.2 (29.6) s |
| Ramp passes under 11 mph | 20 of 173 | 9 of 188 |
| Ramp passes under 20 mph | 60 | 27 |
| Lowest speed of a ramp pass | 5.5 mph | 0 mph (stopped, seed 44) |
| Queue starts | 6 | 3 |
| Hard-braking steps (4.5 m/s² or more), ours | 77 | 251 |
| Steps at 3 m/s² or more, ours | 988 | 1,534 |
| Hard-braking steps, SUMO's cars | 1,296 | 682 |
| Collisions | 0 | 0 |

- These 16 seeds are harder at 2,000 cars than the earlier sets (9 jam seeds against 6 on seeds 25 to 40).
- **Where our hard braking is at 1,500 cars:** 178 of the 251 steps are on the main road before the merge, 40 on
  the main road's junction lane, 33 on the ramp and its junction lane. Seeds 44, 42 and 50 hold 152 of the 251.
- **Seed 44, 136 to 168 s** (decision log `outputs/live-loop/merge-why/why1500-s44`): a ramp car of ours 110 m
  from the conflict point at 38 mph slows for a gap 8 s away, changes its gap five times in 7 s (to gaps 12 s
  away and back), is down to 16 mph 30 m out, then has no gap at all and is held: it brakes at 4.5 m/s² and stops
  3 m into the junction, 6 m short of the conflict point. Stopped there, the only gap it finds is behind the next
  main-road car, 8 to 12 s away each time, and it waits 18 s. Main-road cars of ours arriving at 51 to 60 mph
  brake at up to 4.5 m/s² (one from 57 to 8 mph) with the stopped car beside the conflict point. The ramp car
  behind it stops too.
- Read: at 1,500 cars the stream is fast and its gaps are 2 to 3 s. A ramp car that arrives slowly cannot get
  into them, and v15-ramp's fallback when it has no gap is to stop. v15-ramp was worked out on 2,000-car runs,
  where the stream is slow and a slow entry works. Not fixed here.

## 3. Running the live app from a fresh checkout

What the repository holds: the LA road model (`highway_usd/la_10_110`), the drivers, the environment, the app
(`scripts/live_isaac_viewer.py`, `scripts/live_window.py`, `experiments/live_traffic_server.py`). What it does not
hold: Isaac Sim, the prepared car asset, anything under `outputs/`.

1. **The traffic environment** (Windows x64, Python 3.11; `documentation/clean-clone.md`):

   ```powershell
   py -3.11 -m venv .venv
   ```

   ```powershell
   .venv\Scripts\python.exe -m pip install -r requirements-ci.txt
   ```

   ```powershell
   .venv\Scripts\python.exe -m pip install libsumo==1.27.1
   ```

   The live scene runs SUMO in process through libsumo and has no fallback (`traffic/live_loop.LiveLoop`,
   `backend='libsumo'`); `requirements-ci.txt` does not install it. The maintainer's traffic environment has
   libsumo, sumo-data, sumolib and traci at 1.27.1. **Not checked on a fresh machine:** that these three
   commands are enough.
2. **The corridors** (SUMO networks cut from the model; written under `outputs/`, a few seconds each). Checked on
   December 7 into a fresh folder: both build from the repository alone and the Adams network is byte for byte
   the one in use.

   ```powershell
   .venv\Scripts\python.exe scripts\build_la_10_110_corridors_exact.py
   ```

   ```powershell
   .venv\Scripts\python.exe scripts\build_la_live_corridors.py
   ```

   The whole-model network (`outputs/live-loop/la-net-02`) and the zipper copy of a corridor are built on first
   use.
3. **The app**, with Isaac Sim's Python (Isaac Sim 6.0.1 here, at `C:\isaacsim`):

   ```powershell
   C:\isaacsim\python.bat scripts\live_isaac_viewer.py --out outputs\live-loop\my-run --launch-server
   ```

   It starts the traffic server with the traffic environment's Python, found in this order:
   `HIVEMIND_TRAFFIC_PYTHON`, `traffic_python` in `hivemind.local.json` (`documentation/portable-demos.md`), the
   checkout's `.venv-traffic`, the checkout's `.venv`. Without the prepared car (a local asset under
   `vehicles/sim_ready/`) the cars are drawn as blocks. `--markers 2.5` puts a pin over each policy car.
   **Not checked:** a start on a machine other than the maintainer's.
4. **Measuring without the viewer:**

   ```powershell
   .venv\Scripts\python.exe experiments\live_merge_check.py run --name try-s1 --seed 1
   ```

## 4. The check-in video

`outputs/live-loop/checkin-2026-12-07/highway-sim-checkin-2026-12-07.mp4` (not in the repository; sent to the user
on December 7). 2 min 10 s, 1280 x 720, 30 frames a second, 27 MB. **A kinematic replay of a live SUMO run, not
physics**, and it says so on every frame.

- **The run:** the app started with no car count, so at its new level (1,500 cars, 24 the policy's, driver
  `rule:hivemind-v15-ramp`, zipper merge node), seed 1, headless Isaac Sim 6.0.1, `--markers 2.5`. 147 simulated
  seconds in 265 s of wall time (0.57 to 0.63 of real time on this workstation). The app's own counts at the
  end: 0 collisions, 0 teleports, 3 hard-braking steps by policy cars in 35,003 decisions, no policy car stopped
  on a free road.
- **What is in it:** a title card (7 s); the Adams on-ramp joining southbound CA-110 from simulated time 0:20 to
  1:15; a chase camera behind one policy car, 1:27 to 1:44; the whole interchange, 1:44 to 1:59; the on-ramp
  again, 2:01 to 2:26; a results card (11 s) with section 2's table and the stopped ramp car as the thing not
  solved. The yellow markers are the 24 policy cars.
- **What it does not show:** a jam or the stopped ramp car of seed 44. This run had neither, and one run of
  seed 1 is not a measurement; the results card carries the 16-seed numbers for that reason.
- **How it was made:** `scripts/record_live_frames.py` saved the frames the viewer sends to its window (11,431
  frames at about 43 a second), the viewer's scripted test changed the view
  (`[[150,"view","follow"],[185,"view","overview"],[215,"view","merge"],[265,"end",0]]`), and for each video frame
  the saved frame whose simulated time fits was picked, so the playback is at real time though the app ran
  slower. The viewer blends car positions between SUMO's 0.1 s steps, so the motion is smooth. Captions and
  cards were drawn with Pillow and the frames encoded with ffmpeg (x264). Watched before sending as a sheet of
  stills every 5 s and a strip at 1 s steps around the merge: ramp cars come down the ramp and join moving
  traffic. Cars show some smear from the renderer's anti-aliasing, which blends earlier frames.

    ```powershell
    C:\isaacsim\python.bat scripts\live_isaac_viewer.py --out outputs\live-loop\my-run --launch-server --markers 2.5 --view merge --no-window-process --test '@steps.json'
    ```

    ```powershell
    .venv\Scripts\python.exe scripts\record_live_frames.py outputs\live-loop\my-run-frames
    ```

## Files

- Code: the three files of section 1. Tests: `tests/test_live_merge.py` (the scene's level, the traffic Python's
  lookup).
- `scripts/record_live_frames.py`: saves the viewer's frames for a recording (section 4); test `tests/test_record_live_frames.py`.
- Runs (untracked): `outputs/live-loop/traffic-level/` (32 runs of 180 s), `outputs/live-loop/merge-why/why1500-s44`,
  `outputs/live-loop/checkin-2026-12-07/` (the video and the run it shows).
