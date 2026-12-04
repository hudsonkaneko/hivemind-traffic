# Sensor model v01: a cheap sensor for every car, fitted to an RTX lidar on hero cars

Branch `2026-12-03-isaac-live-test`, December 3, 2026. The user, on the ideas in
`policy-everywhere-and-gains-v01.md` section 7: "i like the ideas from 3 both the calibration to fit into simulate
lidar and the cheap model and the performance savings. start working on that."

**What this is.** Every result here is a kinematic replay of SUMO traffic on the LA model
(`highway_usd/la_10_110`). No physics, no policy and nothing trained. No driver uses the sensor model yet.

## The pieces

| File | What it does |
|---|---|
| `traffic/sensor_model.py` | The cheap sensor: for each sensing car, which cars a roof lidar would see, how many returns to expect from each, and whether each is detected |
| `experiments/sensor_calibration.py record` | SUMO on the whole LA model: records the cars around three hero cars every 0.1 s |
| `scripts/sensor_calibration_capture.py` | Isaac Sim, headless: replays the recording with an RTX lidar on each hero car and saves every scan's returns |
| `experiments/sensor_calibration.py fit` | Counts the lidar's returns on each car, compares them with the model's answer for the same moment, and fits the model's numbers |
| `experiments/sensor_calibration.py fit --use FIT.json` | The same comparison on another recording, scored with a saved fit and without refitting |
| `experiments/sensor_model_bench.py` | Times the model with every car sensing on the whole model |
| `tests/test_sensor_model.py` | 8 tests of the geometry, occlusion, decks, range and repeatable random draws |

## The model

Each sensing car has a ring of 720 azimuth bins (0.5°, the lidar's horizontal step). Each bin is a vertical fan of
32 beams from −15° to +10°. Those are the angles read back from the RTX lidar.

- **Cars are boxes:** length × width × height. In each bin the cars are taken nearest first.
- **Occlusion by height.** The sensor is on the roof, 1.8 m up. A nearer car hides only what lies below the sight
  line that clears its whole roof, so a car behind a car of normal height still shows its upper part. A taller
  vehicle hides more.
- **Range and decks.** A ray ends at 120 m. Cars more than 2.5 m above or below are on another deck of the
  interchange; they are neither seen nor in the way.
- **Output per seen car:**
  - the bins it fills;
  - the lidar returns to expect (beams landing on it, summed over its bins);
  - the nearest range;
  - a detection draw from the fitted curve. The draw is repeatable and does not depend on which other cars are
    present.

Not modelled:

- the road itself (barriers, deck edges, crests);
- weather;
- reflectivity;
- anything that is not a car.

## The calibration run (`outputs/sensor-model/calib-01`, evidence in `documentation/evidence/sensor-model-v01/`)

- **Recording.** 2,000 cars on the whole model, seed 1, 20 s warm-up, then 30 s. Three hero cars were picked at the
  busiest spots at least 500 m apart (59, 40 and 40 neighbours). 0 collisions, 0 teleports.
- **Lidar.** The September work's light profile (`scripts/cooperative_lidar_drive.py`): Example_Rotary cut to 32
  emitters, 7,200 Hz firing, 10 rotations a second, world-frame output. It sits 1.8 m above the road at the middle of
  the hero car.
- **Capture.** 900 complete scans (300 per hero), about 13,000 valid returns per scan.
- **Sightings.** 32,860 (hero, car, scan) cases within 130 m on the same deck. A car counts as detected by the lidar
  with 3 returns or more on it, the tracker's minimum (`traffic/lidar_tracking.py`).

### What the calibration changed in the model

The first version treated cars as walls of unlimited height. The lidar disagreed twice, and both were model faults:

| Version | Model blind but lidar detects | Brier score of the fitted detection |
|---|---|---|
| Walls of unlimited height | 5,417 sightings; the lidar detected 37% of the cars the model called fully hidden | 0.247 |
| Height, sight line over the near roof edge | 464 | 0.154 |
| Height, sight line over the whole roof (final), on the first capture | 772 | 0.143 |
| Final model on the corrected capture (below) | 807 | **0.104** |

### A capture fault found on the way

One hero drove into a queue, and the lidar stopped seeing the stopped cars beside and ahead of it. The cause was in
my capture script, not the lidar: cars drawn as shared USD instances (`instanceable`) dropped out of the render once
their position stopped changing. Each car's position on the stage was right, but a top-down render showed empty road
(`instanced-cars-missing.png`). Without instancing, the queue is drawn (`plain-cars-drawn.png`). The capture was
re-run without instancing, and the final numbers come from that run.

### The fit (final model, corrected capture)

- **Returns.** Median lidar returns per expected return: 0.78. Correlation of log returns: 0.92.
- **Detection curve.** Half the cars are detected at 2.05 expected returns (after the 0.78 scale), slope 1.81 on log
  returns.

| Model expects | Sightings | Lidar detects |
|---|---|---|
| under 0.5 returns (model blind) | 7,705 | 10.5% |
| 0.5 to 2 | 1,765 | 29.7% |
| 2 to 3 | 1,954 | 22.0% |
| 3 to 5 | 4,685 | 57.1% |
| 5 to 10 | 4,170 | 87.7% |
| 10 to 30 | 6,757 | 96.8% |
| 30 or more | 5,824 | 99.4% |

| Range | Sightings | Lidar detects | Model's mean probability |
|---|---|---|---|
| 0–20 m | 4,981 | 97.0% | 90.5% |
| 20–40 m | 6,600 | 79.5% | 63.5% |
| 40–60 m | 5,967 | 80.5% | 77.6% |
| 60–80 m | 4,667 | 59.7% | 61.2% |
| 80–100 m | 4,589 | 37.8% | 43.8% |
| 100–120 m | 4,081 | 21.3% | 32.6% |

The lidar's reach is the main limit: with 32 beams, a car beyond 80 m gets one or two returns, and fewer than half
are detected.

The fitted numbers are saved in `documentation/evidence/sensor-model-v01/detection-fit.json` and load with
`Detection.load`.

## Held-out check (`outputs/sensor-model/calib-02`, evidence in `documentation/evidence/sensor-model-v01/held-out/`)

A second recording, made after the fit was saved, scored with the saved numbers as they are. Nothing was refitted
and the model was not changed.

- **Recording.** Same settings, seed 2: 2,000 cars, 20 s warm-up, 30 s. 0 collisions, 0 teleports. Hero cars
  `sumo_249`, `sumo_1048` and `sumo_1450` (54, 37 and 37 neighbours).
- **Capture.** Same lidar and block cars, 900 complete scans, 37,480 sightings.
- **How independent it is.** The traffic is a different draw, but the busiest spots are the same places. Two of the
  three hero cars start within 20 m and 26 m of a hero car of the first recording and drive the same stretches. Only
  `sumo_1450` drives a stretch the fit has not seen (548 m from the nearest earlier hero).

| Measure | First recording (fitted on it) | Second recording (saved fit, not refitted) |
|---|---|---|
| Brier score of the detection probability | 0.104 | **0.083** |
| Brier score of a constant rate, for scale | 0.235 | 0.242 |
| Correlation of log returns | 0.92 | 0.96 |
| Lidar detects, all sightings | 62.2% | 59.2% |
| Model's mean probability | 59.7% | 56.7% |
| Model blind but lidar detects | 807 (10.5% of the model-blind) | 845 (8.6%) |

The second recording's own fit would be 0.82 returns per expected return, midpoint 2.28, slope 2.55, with a Brier
score of 0.081. The saved fit's 0.083 is close to that, so the saved numbers are kept.

By hero car, second recording:

| Hero car | Stretch | Sightings | Lidar detects | Model's mean probability | Brier score |
|---|---|---|---|---|---|
| `sumo_1450` | not seen by the fit | 10,580 | 48.6% | 48.0% | 0.046 |
| `sumo_1048` | same as a first-recording hero | 7,359 | 56.4% | 59.0% | 0.083 |
| `sumo_249` | same as a first-recording hero, ends in a queue | 19,541 | 65.9% | 60.5% | 0.103 |

By range, second recording:

| Range | Sightings | Lidar detects | Model's mean probability |
|---|---|---|---|
| 0–20 m | 6,268 | 95.4% | 92.9% |
| 20–40 m | 8,762 | 77.5% | 64.4% |
| 40–60 m | 5,705 | 85.5% | 76.4% |
| 60–80 m | 5,715 | 51.6% | 53.4% |
| 80–100 m | 4,596 | 22.1% | 30.8% |
| 100–120 m | 4,334 | 11.4% | 20.4% |

Where the saved fit is off, in both recordings:

- **Beyond 80 m the model is too generous** by about 9 points: it says 30.8% and 20.4% where the lidar detects
  22.1% and 11.4%. The fitted curve looks too flat at one or two expected returns (the second recording's own slope
  is 2.55 against the saved 1.81).
- **At 20–40 m the model is too strict** by 13 points. 644 of the 845 model-blind detections are in this band, and
  727 of the 845 belong to the hero car that ends in the queue (586 of 807 for the hero car at the same place in the
  first recording). So the fault is tied to cars standing close together in a queue. The cause is not found.

## Speed

| What | Measured |
|---|---|
| Cheap model, all 1,993 cars sensing every 0.1 s step (SUMO only) | 116 ms per step: 0.058 ms per car. Each car sees 21 others on average; 32,000 detections a step |
| RTX lidar, 1 hero car, about 400 block cars on the LA model (12 steps) | 121 ms per step |
| RTX lidar, 3 hero cars, same scene (300 steps) | 158 ms per step, 0.63 of real time |
| RTX lidar, 3 hero cars, second recording, about 420 block cars (300 steps) | 172 ms per step, 0.58 of real time |

So each added lidar cost about 18.5 ms per step here, against 0.058 ms per car for the cheap model: roughly 300
times cheaper. The one-lidar figure comes from a 12-step run, so the ratio is rough.

Extrapolated, not measured:

- 24 lidar cars: about 0.5 s per 0.1 s step.
- 2,000 lidar cars: about 37 s per step.

The cheap model's 116 ms is itself over the 100 ms step when all 2,000 cars sense. It is many small NumPy steps over
580,000 rays; single precision or the GPU are the obvious next gains. The driver's own cost per car is far larger
than the sensor's.

## Limits

- **Block cars, not the full car model.** With the full car asset on the stage, the RTX lidar returned empty scans
  (0 elements in 1,797 packets). The log shows PhysX rejecting the car's vehicle parts once the timeline plays; that
  is a lead, not a confirmed cause. The block car is 4.6 × 1.8 m and 1.5 m high, with a narrower cabin above 1.07 m.
  The model's box is 4.8 × 1.8 × 1.5 m. The full car's shape would change the return counts.
- **One held-out recording, mostly the same roads.** The held-out check above uses new traffic, but only one of its
  three hero cars drives a stretch the fit had not seen. Both recordings are 30 s at 2,000 cars.
- **Model blind, lidar detects (10.5% and 8.6%).** Most are at 20–40 m and at the hero car in the queue.
  Unexplained. One candidate is the block car's narrow cabin letting sight lines pass that the model's full-height
  box blocks.
- **Too generous beyond 80 m.** See the held-out check. The saved fit was kept as it is, since refitting on the
  second recording would use up the check. Fit v02 (`sensor-tracker-v01.md`) later added a range term, fitted on
  the first recording alone: it scores 0.076 on the second recording against v01's 0.083.
- **Cars only.** One size, no trucks, and no hiding by the road's own structure.
- **Range error is not fitted.** The model's range noise stays at zero.
- **Detection rule.** "Detected" is 3 returns on the car, not a run of the September tracker.
- **Step alignment.** A scan read after step k matches the poses of steps k to k+1. That was checked by trying
  offsets −2 to +1; offset 0 put the most returns on cars.
- **Viewer instancing not checked.** The live viewer draws its fleet with a point instancer, a different mechanism
  from the instancing that failed here. Its screenshots showed standing ramp cars, but the same check has not been
  run on it.

## Later work

`sensor-tracker-v01.md`: a tracker with memory on top of this model, and fit v02 (a range term and held misses).

## Not done yet

- The full car in the lidar scene.
- The September tracker run on the hero cars' scans.
- A map preview for each car.
- The driver reading only its sensor list.
- The driver's results on sensors against today's ground-truth driver.
