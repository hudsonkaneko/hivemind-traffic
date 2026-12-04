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

## Speed

| What | Measured |
|---|---|
| Cheap model, all 1,993 cars sensing every 0.1 s step (SUMO only) | 116 ms per step: 0.058 ms per car. Each car sees 21 others on average; 32,000 detections a step |
| RTX lidar, 1 hero car, about 400 block cars on the LA model (12 steps) | 121 ms per step |
| RTX lidar, 3 hero cars, same scene (300 steps) | 158 ms per step, 0.63 of real time |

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
- **In-sample.** The fit and the agreement figures use the same 30 s recording. No second recording has checked them.
- **Model blind, lidar detects (10.5%).** Most are at 20–40 m (593 of 807). Unexplained. One candidate is the block
  car's narrow cabin letting sight lines pass that the model's full-height box blocks.
- **Cars only.** One size, no trucks, and no hiding by the road's own structure.
- **Range error is not fitted.** The model's range noise stays at zero.
- **Detection rule.** "Detected" is 3 returns on the car, not a run of the September tracker.
- **Step alignment.** A scan read after step k matches the poses of steps k to k+1. That was checked by trying
  offsets −2 to +1; offset 0 put the most returns on cars.
- **Viewer instancing not checked.** The live viewer draws its fleet with a point instancer, a different mechanism
  from the instancing that failed here. Its screenshots showed standing ramp cars, but the same check has not been
  run on it.

## Not done yet

- The full car in the lidar scene.
- A second recording as a check.
- The September tracker run on the hero cars' scans.
- A map preview for each car.
- The driver reading only its sensor list.
- The driver's results on sensors against today's ground-truth driver.
