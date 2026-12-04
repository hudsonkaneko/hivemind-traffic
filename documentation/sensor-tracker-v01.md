# Sensor tracker v01: memory for what a car has sensed

Branch `2026-12-03-isaac-live-test`, December 3, 2026. The user: "do avs usually get object permanence", then
"Yes, build tracker".

**What this is.** Every result here is a kinematic replay of SUMO traffic on the LA model
(`highway_usd/la_10_110`). No physics, no policy and nothing trained. No driver uses the tracker yet.

## The result in short

- A car now keeps a track of each car it has detected and carries it for 1 s when a scan misses it or another car
  hides it.
- On the RTX lidar's own detections, on the recording the settings were not chosen on, the share of nearby cars
  the hero car knows about rises from 59.2% (detected in this scan) to 68.7%, with 1.1% of its tracks on no car.
- Memory is worth less than I said earlier. I estimated that five scans would catch about 99% of cars at 60–80 m
  if misses were independent from scan to scan. They are not: a car the lidar misses is missed again in the next
  scan 83–95% of the time. Measured, 0.5 s of memory lifts 60–80 m from 51.6% to 63.1%.
- A track on memory can be trusted for about a second. After that, fewer than two in three are still on their
  car.
- The detection fit gained a range term and held misses (fit v02). Both were fitted on the first recording only
  and checked on the second.
- With memory, the cheap model still knows more cars at 60–100 m than the lidar does (79% against 68%, and 60%
  against 45%). The cause is not found.

## The pieces

| File | What it does |
|---|---|
| `traffic/sensor_tracker.py` | The tracker: for every sensing car in one pass, predict, associate by position, update, start, remember |
| `traffic/sensor_model.py` | `Detection` gains `range_slope` (a range term in the detection curve) and `hold_steps` (a pair's detection draw is held for several steps) |
| `experiments/sensor_tracker_eval.py extract` | For every (hero car, car, scan): where the lidar measured the car, where the cheap model puts it, where it was |
| `experiments/sensor_tracker_eval.py score` | Runs the tracker on the lidar's detections and on the model's, for five memory times, and scores it against the truth |
| `experiments/sensor_calibration.py fit` | `--form range` (now the default) fits the range term; `--reuse` takes the sightings of an earlier fit; `--hold` writes the hold into the fit |
| `experiments/sensor_model_bench.py` | Now also times the tracker with every car tracking |
| `tests/test_sensor_tracker.py` | 11 tests |

## The tracker

Each sensing car has its own list of tracks. A track is a point with a speed. Each 0.1 s step:

- **Predict.** Every track moves by its speed.
- **Associate by position only.** A detection goes to the nearest predicted track of the same sensing car within
  4 m (the September tracker's value, `traffic/lidar_tracking.py`), nearest pairs first. A track seen once has a
  7 m gate. The tracker never reads which car a detection came from.
- **Update.** The position moves 0.7 of the way to the detection. The speed takes 0.2 of the miss.
- **Start.** A detection with no track starts one at the sensing car's own speed. On its second detection its
  speed becomes the move between the two, and it is reported from then on.
- **Remember.** A track with no detection keeps moving at its last speed. It is dropped after 1 s without one.
  Each track says how long it has been running on memory, so a driver can trust it less.

What it assumes:

- The sensing car knows its own position and speed exactly.
- A detection is one point: the nearest return's range along the bearing of the car. No outline, heading or size.
- A track on memory moves in a straight line.

Not in it: reasoning about what is hidden. A track in plain view that gets no detection is kept as long as one
behind a truck.

## How it was scored

The two calibration recordings (`outputs/sensor-model/calib-01` and `calib-02`): three hero cars each, 900 lidar
scans each, 32,860 and 37,480 sightings of a car within 130 m on the same deck.

- **Settings were chosen on the first recording** (the two smoothing numbers, the speed on the second detection,
  the memory time, the hold). **The second recording is the check.** Two of its three hero cars drive the same
  stretches as in the first, as noted in `sensor-model-v01.md`.
- **Lidar detections:** a car with 3 or more returns on it, measured at the nearest return's range.
- **Model detections:** a draw from the fitted curve, measured at the model's nearest range.
- **Known:** a reported track lies within 2 m of the car's outline.
- **On no car:** a reported track within the sensor's 120 m with no car within 2 m of it.

## Results on the lidar's detections

| Measure, 1 s of memory | First recording (settings chosen here) | Second recording (check) |
|---|---|---|
| Detected in this scan | 62.2% | 59.2% |
| Known to the tracker | 74.0% | 68.7% |
| ... of which on memory | 13.1% | 10.4% |
| Tracks on no car | 1.2% | 1.1% |
| Times a car's track changed | 97 | 108 |
| Position error, 95th percentile | 0.68 m | 0.71 m |
| Speed error, median | 0.55 m/s | 0.45 m/s |
| Speed error, 95th percentile | 2.78 m/s | 2.79 m/s |

Second recording, by memory time:

| Memory | Known | Tracks on no car | Track changes |
|---|---|---|---|
| none (a missed scan drops the track) | 55.8% | 0.0% | 597 |
| 0.5 s | 65.4% | 0.4% | 171 |
| **1 s** | **68.7%** | **1.1%** | **108** |
| 2 s | 71.6% | 3.0% | 97 |
| 3 s | 73.0% | 5.3% | 106 |

Second recording, by range, 1 s of memory:

| Range | Detected in this scan | Known |
|---|---|---|
| 0–20 m | 95.4% | 97.2% |
| 20–40 m | 77.5% | 83.8% |
| 40–60 m | 85.5% | 88.9% |
| 60–80 m | 51.6% | 67.7% |
| 80–100 m | 22.1% | 44.6% |
| 100–120 m | 11.4% | 28.2% |

### How long memory can be trusted

Tracks running on memory that are still on their own car, by how long they have gone without a detection (run with
3 s of memory to see the whole curve):

| Time on memory | First recording | Second recording |
|---|---|---|
| up to 0.5 s | 95.8% | 95.7% |
| 0.5 to 1 s | 77.9% | 82.2% |
| 1 to 2 s | 51.3% | 61.0% |
| 2 to 3 s | 23.3% | 39.1% |

That is why the memory is 1 s. The car is usually still there; the track has left it. A straight line at the last
speed does not follow a car that brakes, speeds up or turns. Changing the two smoothing numbers moved these shares
by a few points only.

### Misses come in runs

Share of scans in which the lidar misses a car, second recording:

| Range | Any scan | After a miss | After a detection |
|---|---|---|---|
| 0–20 m | 4.6% | 84.6% | 0.8% |
| 20–40 m | 22.6% | 93.0% | 2.1% |
| 40–60 m | 14.5% | 90.1% | 1.4% |
| 60–80 m | 48.2% | 86.1% | 12.4% |
| 80–100 m | 78.0% | 89.8% | 36.8% |
| 100–120 m | 88.7% | 95.1% | 41.4% |

A hidden car stays hidden and a car at the edge of the lidar's reach stays there, so a second look soon after
rarely finds what the first missed.

## Fit v02: what changed in the sensor model

Scoring the tracker showed two faults in the cheap model's detections. Both fixes were fitted on the first
recording alone.

**1. A range term.** Fit v01 turned expected returns into a detection chance. At the same expected returns the
lidar detects fewer cars far away, so v01 was about 9 points too generous beyond 80 m. v02 adds the range to the
curve (−0.034 per metre on the logit).

| Measure | Fit v01 | Fit v02 |
|---|---|---|
| Brier score, first recording (fitted on it) | 0.104 | 0.092 |
| Brier score, second recording (not refitted) | 0.083 | **0.076** |
| Second recording, 80–100 m: lidar 22.1%, model says | 30.8% | 26.4% |
| Second recording, 100–120 m: lidar 11.4%, model says | 20.4% | 11.4% |
| Second recording, 20–40 m: lidar 77.5%, model says | 64.4% | 70.8% |

The second recording's own fit of the same form would score 0.074.

**2. Held misses.** v01 drew every scan independently, so its misses did not come in runs and memory looked better
than it is. v02 holds each pair's draw for 2 steps. On the first recording that brought the model's miss-after-miss
and miss-after-detection shares to within a few points of the lidar's in every range band (summed squared
difference 0.008, against 0.177 with independent draws). How often a car is detected does not change.

The v02 numbers are in `documentation/evidence/sensor-model-v01/detection-fit-v02.json`. The v01 file is unchanged.

## The cheap model against the lidar, both through the tracker

Second recording, 1 s of memory, fit v02:

| Range | Lidar: known | Cheap model: known |
|---|---|---|
| 0–20 m | 97.2% | 97.0% |
| 20–40 m | 83.8% | 78.1% |
| 40–60 m | 88.9% | 90.8% |
| 60–80 m | 67.7% | 79.3% |
| 80–100 m | 44.6% | 60.3% |
| 100–120 m | 28.2% | 34.9% |
| All | 68.7% | 72.1% |

The single-scan detection rates are close (58.3% against 59.2%), and so are the miss runs. Yet through the tracker
the model knows 12 to 16 points more cars at 60–100 m. The cause is not found. Two candidates:

- The model's measured point has no error, so its detections always land on their track. The lidar's point at long
  range rests on three or four returns.
- A draw held for exactly 2 steps gives detections in pairs, and a pair is what confirms a track.

At 20–40 m the model knows 6 points fewer, which is the queue fault recorded in `sensor-model-v01.md`.

## Speed

Every car sensing and tracking on the whole LA model, 1,993 cars, SUMO only, 300 steps
(`documentation/evidence/sensor-tracker-v01/bench.json`):

| Part | Mean per 0.1 s step |
|---|---|
| SUMO | 11 ms |
| Sensor sweep | 115 ms |
| Detection draws | 2 ms |
| Tracker | 29 ms |

The tracker holds about 40,600 reported tracks, 9,800 of them on memory. Sensing and tracking together take about
147 ms, which is over the 100 ms step when all 2,000 cars sense. The sweep is the cost to cut.

## Limits

- **One check recording, mostly the same roads.** Both recordings are 30 s at 2,000 cars, three hero cars each.
- **Settings chosen by hand on the first recording.** Five numbers. They were not searched widely.
- **The model overstates what is known at 60–100 m** once memory is added (above).
- **No reasoning about what is hidden**, and no curved or braking prediction on memory.
- **Perfect odometry.** The sensing car's own position and speed carry no error.
- **A point per car.** A driver will need the gap and the lane, not only a point.
- **The September tracker was not run.** It clusters raw returns; this one takes one point per car. The two were
  not compared.

## Not done yet

- The driver reading only its tracks.
- The driver's results on sensors against today's ground-truth driver.
- A map preview for each car.
- The full car in the lidar scene.
- Cutting the sweep's cost below the step.
