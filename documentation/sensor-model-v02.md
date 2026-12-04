# Cheap sensor model and fleet tracker, v02

December 4, 2026. Follows documentation/sensor-model-v01.md and documentation/sensor-tracker-v01.md. Everything
here is offline: the RTX lidar recordings calib-01 and calib-02 (kinematic replays of SUMO on the LA model) and the
saved whole-model SUMO poses of bench-04 (300 steps, 1,993 cars). No SUMO benchmark, ledger or driver run was made.
Settings were chosen on calib-01 and checked on calib-02; both are reported. All numbers are measured on this
machine unless marked as assumed.

## What changed

| Piece | File | Change |
|---|---|---|
| Sweep | traffic/sensor_model.py | Sensing cars swept in groups of 128; ray directions from a bin table; the shadow running maximum only on crowded bins; output sorted by sensing car, then seen car. Same answer as v01 on all 300 bench steps (every pair, hits, span, expected returns; range to 1e-6 m). |
| Occlusion sectors | traffic/sensor_model.py | `scan(..., sectors=N)` adds `free_range_m` (sensing cars × N): the range to the nearest car face in each sector, or `range_m` when the sector is open. Cars only; no walls, signs or terrain. |
| Point errors | traffic/sensor_model.py | `Detection.bearing_sigma_rad` adds a bearing error; `detect` returns `measured_bearing`. Range error as before. |
| Slow draws | traffic/sensor_model.py | `Detection.slow_weight`, `slow_steps`: each pair's detection draw mixes a draw held for `slow_steps` with the per-step draw (Gaussian copula), so a miss lasts longer without changing how often a car is detected. Stateless and repeatable as before. |
| Parallel sweep | traffic/sensor_pool.py (new) | `SweepPool(workers)`: the same `scan` on 1–8 processes, split by groups of sensing cars. Same output as `scan`. |
| Tracker v2 | traffic/sensor_tracker.py | `FleetTrackerV2`: a Kalman filter per track, constant acceleration with the acceleration fading (10 s when seen, 1 s on memory), measurement noise growing with range (0.1 m + 0.0025 rad × range), a gate in standard deviations, and no backward motion (a track's velocity is not allowed to point against its heading). Outputs add `ax`, `ay`, `pos_sigma_m`, `speed_sigma_ms`. Optional `det_range_rate`. `FleetTracker` (v1) is unchanged; association is faster, with the same result. |
| Radar | traffic/sensor_radar.py (new) | `range_rate(...)`: a Doppler range rate per detected pair, with noise. **Assumed sensor**, not fitted: all-round, 160 m, 0.1 m/s. |
| Sharing | traffic/sensor_share.py (new) | `share_tracks(tracks, ego_x, ego_y)`: each of our cars adds the confirmed tracks of our cars within 300 m and drops duplicates within 2.5 m. Messages are assumed instant and lossless. |
| Fit v03 | outputs/sensor-model/fit-v03/detection-fit-v03.json | Fit v02's detection curve, plus range error 0.02 m, bearing error 0.0025 rad and slow draws (weight 0.85, 10 steps). Kept at documentation/evidence/sensor-model-v02/detection-fit-v03.json. |
| Evaluation | experiments/sensor_tracker_eval.py, sensor_model_bench.py, sensor_share_eval.py (new) | Tracker v2, radar, model noise, braking-leader speed error, time to first known, the `noise` fit, a replay bench on saved poses, and the sharing evaluation. |

The API is backward compatible: every new argument defaults to the v01 behaviour, and a v01 or v02 fit file loads
unchanged (tested).

## Speed

Replay of bench-04's saved poses (300 steps, about 1,993 cars, every car sensing and tracking), wall-clock per
0.1 s step, other work running on the machine. `outputs/sensor-model/bench-04/replay-final.json`.

Two runs of the same bench. Run A (`replay.json`) had a quieter machine. Run B (`replay-final.json`, the final
code) ran while another worker and the tail of the sharing evaluation were using the machine, so v01 itself was
10% slower there. Run A's tracker predates the last tracker fix (backward motion), which changed accuracy, not
cost. Mean ms per step, 95th percentile in brackets.

| Variant | Sweep | Detection draws | Tracker | Total A | Total B |
|---|---|---|---|---|---|
| v01 sweep + v01 tracker (before) | 119.5 / 132.0 | 3.1 / 3.9 | 30.4 / 32.5 | **153.0** (159.6) | **168.5** (183.7) |
| v02 sweep, 1 process + v01 tracker | 52.2 / 59.0 | 5.8 / 6.6 | 26.0 / 25.7 | 84.0 | 91.2 |
| v02 sweep, 1 process + v02 tracker | 48.8 / 57.7 | 5.7 / 6.7 | 18.4 / 20.4 | 72.9 (77.1) | 84.8 (101.0) |
| v02 sweep, 2 processes + v02 tracker | 30.1 / – | 5.4 / – | 17.3 / – | 52.8 | – |
| v02 sweep, 4 processes + v02 tracker | 17.6 / 24.5 | 5.4 / 6.9 | 17.5 / 21.7 | **40.5** (44.2) | **53.1** (58.6) |
| v02 sweep, 8 processes + v02 tracker | 12.4 / 15.7 | 5.4 / 7.0 | 17.5 / 21.8 | **35.4** (38.9) | **44.5** (49.8) |
| same, with 72 occlusion sectors | 13.3 / 16.4 | 5.6 / 7.1 | 17.9 / 21.5 | 36.8 (43.1) | 44.9 (49.8) |

(Sweep, draws and tracker given as run A / run B.) Every v02 sweep matched v01's on all 300 steps in both runs.

The goal was well under 50 ms at about 2,000 sensing cars. Against v01 the work per step fell by 3.4–3.8 times
with 8 processes. On a quiet machine 8 processes give about 35 ms and 4 about 40 ms. With other work on the
machine, 8 processes give about 45 ms (95th percentile just under 50), so the goal holds only with the pool and
some headroom. One process does not meet it (73–85 ms). The tracker (17–22 ms) is now the largest single part and
runs in one process. Detection draws went from 3 to about 5.5 ms because of the point errors and slow draws of fit
v03. The occlusion sectors cost about 1 ms.

## Accuracy

The score (experiments/sensor_tracker_eval.py) runs the tracker on the recorded lidar detections and, separately,
on the cheap model's detections of the same scenes, and compares both against the true SUMO cars. "Before" is the
v01 tracker with fit v02; "after" is tracker v2 with fit v03. Memory 1 s unless stated.

### Braking cars: speed error along the heading (m/s)

A braking car: true deceleration of at least 1.5 m/s² over 0.4 s. A leader: within 80 m ahead, within 5 m to the
side, heading within 30°. Signed error is tracked speed minus true speed (positive = the tracker thinks the car is
faster than it is, the dangerous side). Median signed / median absolute / 95th percentile absolute.

| Recording | Detections | Who | Before (v1 tracker) | After (v2 tracker) | v2 + radar (assumed) |
|---|---|---|---|---|---|
| calib-01 | lidar | braking cars | 0.77 / 0.82 / 2.91 | 0.22 / 0.50 / 2.49 | 0.04 / 0.13 / 1.53 |
| calib-01 | lidar | braking leaders | 0.80 / 0.84 / 2.69 | 0.20 / 0.54 / 2.52 | 0.03 / 0.14 / 1.27 |
| calib-01 | model | braking cars | 0.72 / 0.75 / 2.41 | 0.22 / 0.38 / 2.41 | 0.04 / 0.11 / 1.03 |
| calib-01 | model | braking leaders | 0.75 / 0.78 / 2.65 | 0.35 / 0.48 / 1.90 | 0.03 / 0.12 / 1.27 |
| calib-02 | lidar | braking cars | 0.69 / 0.74 / 2.85 | 0.22 / 0.41 / 2.80 | 0.03 / 0.11 / 1.46 |
| calib-02 | lidar | braking leaders | 0.62 / 0.64 / 2.78 | 0.23 / 0.28 / 3.12 | 0.01 / 0.08 / 0.35 |
| calib-02 | model | braking cars | 0.68 / 0.75 / 2.83 | 0.24 / 0.40 / 2.88 | 0.04 / 0.10 / 1.25 |
| calib-02 | model | braking leaders | 0.57 / 0.58 / 2.49 | 0.19 / 0.26 / 4.48 | 0.01 / 0.07 / 0.40 |

Lidar rows with tracker v2 are `tracker-v02-tracker-only.json`; model rows with tracker v2 are
`tracker-v02-after.json` (fit v03). Number of sightings: 162–237 braking-leader sightings per row, so the 95th
percentiles rest on about 10 sightings each.

What it says:

- **The lag (problem b) is mostly gone at the median:** about 0.7–0.8 m/s too fast becomes about 0.2 m/s on both
  recordings, with the lidar's own detections and with the model's. A synthetic leader braking at a steady
  2 m/s² is tracked 0.04 m/s too fast (v1: 0.6); at a 4 m/s² onset the error is 0.5 m/s (v1: 1.19) for about the
  first second (tests/test_sensor_tracker.py, `braking_run`).
- **The tails did not improve.** The 95th percentile stays about 2.5–3 m/s, and calib-02's braking leaders with
  the model's detections got worse (2.49 to 4.48; on lidar detections 2.78 to 3.12). These are a few cars in
  queues whose point jumps between cars or faces; a filter that follows acceleration follows those jumps too.
- **A range-rate channel removes almost all of it** (median 0.01–0.04 m/s, braking-leader 95th percentile
  0.35–1.27 m/s). This radar is assumed (all-round, 160 m, 0.1 m/s noise), not fitted to anything.
- `within_2_sigma` (share of sightings whose error is within twice the tracker's own `speed_sigma_ms`): 0.69–0.91
  without radar, 0.84–1.00 with it. The stated uncertainty is too small for a quarter of braking-leader sightings
  without radar; a driver using it should not treat 2 sigma as a bound.

All cars (not only braking), median absolute / 95th percentile: calib-01 lidar 0.32 / 2.33 before, 0.25 / 2.40
after; calib-02 lidar 0.27 / 2.39 before, 0.22 / 2.60 after.

### Cars known, by range (problem c)

Share of cars in each range band that the sensing car has a confirmed track on, memory 1 s.

| Recording | Source | 0–20 | 20–40 | 40–60 | 60–80 | 80–100 | 100–120 m |
|---|---|---|---|---|---|---|---|
| calib-01 | lidar, v1 tracker | .989 | .870 | .860 | .775 | .633 | .445 |
| calib-01 | model v02 fit, v1 tracker (before) | .961 | .775 | .883 | .831 | .716 | .520 |
| calib-01 | lidar, v2 tracker | .989 | .870 | .856 | .772 | .633 | .436 |
| calib-01 | model v03 fit, v2 tracker (after) | .962 | .766 | .874 | .801 | .654 | .463 |
| calib-02 | lidar, v1 tracker | .972 | .838 | .889 | .677 | .446 | .282 |
| calib-02 | model v02 fit, v1 tracker (before) | .970 | .781 | .908 | .793 | .603 | .349 |
| calib-02 | lidar, v2 tracker | .972 | .837 | .888 | .678 | .449 | .282 |
| calib-02 | model v03 fit, v2 tracker (after) | .970 | .771 | .901 | .758 | .535 | .280 |

Model minus lidar, points, at 60–80 / 80–100 / 100–120 m (same tracker):

- calib-01: before +5.6 / +8.3 / +7.5; after +2.9 / +2.1 / +2.7.
- calib-02: before +11.6 / +15.7 / +6.7; after +8.0 / +8.6 / −0.2.

The model's excess knowledge far away is about a third of what it was on calib-01 (where it was chosen) and about
half on calib-02, but calib-02 still has 8–9 points too many at 60–100 m.

What caused it: not the point errors (adding them moved known share by at most 1–2 points) but how the misses are
spread in time. The lidar misses a car in long runs: of its missed scans, 58% (calib-01) and 70% (calib-02) are in
runs longer than 1 s; the v02 fit gave 44% and 57%. A tracker with 1 s of memory bridges short gaps, so the model
"knew" more. The slow draws make misses last longer at the same detection rate. The chance of a miss right after a
miss at 60–120 m is now 0.85–0.93 for the model against 0.83–0.90 (calib-01) and 0.87–0.96 against 0.86–0.95
(calib-02) for the lidar. Per-scan detection share is unchanged (calib-01 0.594 model vs 0.622 lidar; calib-02
0.580 vs 0.592).

Still wrong: at 20–40 m the model knows 6–10 points fewer cars than the lidar on both recordings (queues where the
model's 2.5D shadow hides a car the real lidar sees past). Not fixed.

### Point jitter (noise fit)

`sensor_tracker_eval.py noise` compares how much each car's measured point moves between consecutive scans,
along and across the line of sight, by range band. Without errors the model's across jitter was close to zero; the
lidar's grows about 0.0023 rad × range. Chosen on calib-01: range 0.02 m, bearing 0.0025 rad. Squared difference
of the jitter profiles, with / without errors: calib-01 0.0069 / 0.262, calib-02 0.0197 / 0.250.

### Other effects of v2

- Ghost tracks (on no car) at 1 s memory: calib-01 lidar 1.2% (v1) and 1.6% (v2), model 2.0% and 2.3%; calib-02
  lidar 1.1% and 1.1%, model 1.2% and 1.5%. Slightly more with v2.
- Position error: unchanged (median 0–0.08 m, 95th percentile 0.64–0.80 m).
- First known after coming within 80 m (median; share later than 1 s): calib-01 lidar 0.3 s, 35%; model 0.1 s,
  20%. calib-02 lidar 0.6 s, 30–33%; model 0.1–0.15 s, 15–21%. The model still finds new cars sooner than the
  lidar does; the tracker change does not alter this.

## Late detection of mainline cars from the ramp (problem a)

Not measured offline: the calib recordings have few ramp cars and no labelled ramp-to-mainline pairs, and the cause
in the driver runs (sd-01) was not measured. What v02 gives a driver for it:

- `free_range_m` per sector, so a car can treat a sector it cannot see into (shortened by a car in it) as possibly
  occupied rather than as empty;
- `pos_sigma_m` and `speed_sigma_ms` per track, so a gap can be judged with margin;
- sharing (below), so a ramp car can use a mainline car of ours that sees the stream.

None of these has been tried in the driver.

## Sharing tracks between our cars

experiments/sensor_share_eval.py on bench-04's saved poses (whole LA model, 1,993 cars, 300 steps, first 20 not
scored), fit v03, tracker v2, `outputs/sensor-model/share-01.json`. A random share of the cars is ours; each of
ours senses and tracks; with sharing it also takes the tracks of our cars within 300 m. Scored: the other cars
(not ours) on the same deck within 60 m and 120 m of each of our cars (a sample of 200 of ours per step), known if
its nearest track is within 2 m of its outline (the same rule as the calib score). Messages are assumed instant
and lossless.

| Our share (cars) | Known within 60 m, own / shared | Within 120 m, own / shared | Tracks on no car, own / shared | Fusing time per step |
|---|---|---|---|---|
| 5% (100) | .974 / .990 | .753 / .904 | 1.2% / 1.6% | 4.4 ms |
| 25% (498) | .978 / .9995 | .755 / .998 | 1.2% / 3.0% | 238 ms |
| 50% (996) | .977 / 1.000 | .757 / 1.000 | 1.3% / 5.3% | 1,719 ms |

- With even 5% of cars ours, sharing raises the cars known within 120 m from 75% to 90%; at 25% nearly every car
  is known by some car of ours.
- Ghosts grow with the share (5.3% of fused tracks at 50%): a received track a few metres off its car is kept as
  a second car. The 2.5 m duplicate rule is too tight for tracks on memory.
- **The fusing is too slow above about 100 cars** (238 ms at 498 cars, 1.7 s at 996): it offers every track of
  every sender to every receiver within 300 m. It needs a per-area merge (fuse once per grid cell, then hand each
  car its cells) before it can be used at scale. Not done.
- The absolute levels are not comparable with calib-01/02 (a different scene, every car rather than hero cars,
  dense freeway traffic).

## Limits

- Everything is the cheap model or recorded lidar on kinematic SUMO replays: no physics, no weather, no ground or
  walls in the occlusion. The radar and the messages are assumptions, not fitted to anything.
- Braking-speed tails (95th percentile 2.5–4.5 m/s without radar) are not fixed and got worse on one row.
- The model knows too few cars at 20–40 m and, on calib-02, still too many at 60–100 m.
- The tracker's stated uncertainty is too small for about a quarter of braking-leader sightings.
- `det_range_rate` updates the state only, not the covariance (an approximation).
- The speed goal needs a process pool (4–8 workers). One process is about 73 ms.
- Track sharing is too slow above about 100 of our cars and adds ghosts as the share grows.
- Fit v03 lives in gitignored outputs until copied to documentation/evidence.
- The hive-mind benchmark hashes traffic/sensor_model.py and traffic/sensor_tracker.py; any run after this change
  has a new code hash.

## What traffic/sensor_driver.py would need (not changed here)

None of this has been run in the driver; each is a change for the driver's owner to make and measure.

1. `_sense`: `self._tracker = T.FleetTrackerV2()`, and in `look()` pass `ego_x=bx[egos], ego_y=by[egos]` to
   `update` (the range-aware noise needs them; without them v2 falls back to a fixed noise).
2. `SETTINGS['fit']`: fit v03, once it is copied to `documentation/evidence/sensor-model-v02/detection-fit-v03.json`.
3. `look()`: pass each car's true height instead of `np.zeros(len(names))` when the state has one. With zeros,
   cars on other decks hide and are seen.
4. The track dict (`acceleration=0.`): use the track's acceleration along the lane,
   `tracks['ax'][k] * ux[k] + tracks['ay'][k] * uy[k]`, when `'ax' in tracks`.
5. Leader speed with a margin: `speed - k * tracks['speed_sigma_ms'][k]` (k about 1; 2 sigma is not a bound, see
   above), and `pos_sigma_m` added to the gap a merge needs. Keep `sensed` with both so `sensing.json` can report
   them.
6. Optional radar: in `look()`, `det_range_rate=sensor_radar.range_rate(bx[seen['ego']], by[seen['ego']],
   vx[seen['ego']], vy[seen['ego']], bx[seen['target']], by[seen['target']], vx[seen['target']],
   vy[seen['target']], seed, step - back_steps, stable[seen['ego']], stable[seen['target']])`. This is an assumed
   sensor and should be reported as such.
7. Optional, for late ramp detection: `S.scan(..., sectors=72)` and treat a merge-side sector whose `free_range_m`
   is short of the gap check's reach as possibly occupied.
8. Optional sharing: `share_tracks(tracks, bx[egos], by[egos])` in place of `tracks` before building each car's
   list. Only with a small share of our cars until it is made faster.
9. `SweepPool` only for whole-model runs (thousands of sensing cars); for a few dozen of our cars the plain `scan`
   is faster than sending the poses to processes.

## Reproduce

```
PY=.venv-traffic/Scripts/python.exe
$PY experiments/sensor_tracker_eval.py noise --run outputs/sensor-model/calib-01
$PY experiments/sensor_tracker_eval.py score --run outputs/sensor-model/calib-01 --memories 1 --tracker v2 --tag=-v02-tracker-only
$PY experiments/sensor_tracker_eval.py score --run outputs/sensor-model/calib-01 --tracker v2 --noise --fit outputs/sensor-model/fit-v03/detection-fit-v03.json --tag=-v02-after
$PY experiments/sensor_tracker_eval.py score --run outputs/sensor-model/calib-01 --memories 1 --tracker v2 --noise --radar --fit outputs/sensor-model/fit-v03/detection-fit-v03.json --tag=-v02-radar
$PY experiments/sensor_model_bench.py replay --poses outputs/sensor-model/bench-04/poses.npz --out outputs/sensor-model/bench-04/replay-final.json --fit outputs/sensor-model/fit-v03/detection-fit-v03.json --baseline-model <copy of v01 sensor_model.py> --baseline-tracker <copy of v01 sensor_tracker.py> --workers 4 8 --occlusion
$PY experiments/sensor_share_eval.py --poses outputs/sensor-model/bench-04/poses.npz --fit outputs/sensor-model/fit-v03/detection-fit-v03.json --out outputs/sensor-model/share-01.json
```

The same for calib-02. The v01 copies used for the bench are in the session's scratchpad, not the repository;
`git show cc97e6e:traffic/sensor_model.py` and `git show cc97e6e:traffic/sensor_tracker.py` give them (identical, checked).
