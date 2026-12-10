# GPUDrive's released driver on the LA merge corridor: test v01

December 9, 2026, branch `2026-12-03-isaac-live-test`. **No training. The weights are unchanged.** Kinematic runs:
GPUDrive's bicycle model moves the one tested car and SUMO moves the others. Nothing here is physics.

The user: "i need you to do a test that gpudrive can work on our highway merge. convert whatever u have to in order
to make it accept our input. make sure it uses sensors. test it on both a highway strip and a merge lane."

## Result

**It does not work, on either scene, with any input conversion tried.** 0 of 103 drives pass.

| Scene | Drives at road speed | Reached the end | Passed | How they ended |
| --- | ---: | ---: | ---: | --- |
| Highway strip (middle lane of CA-110 southbound, 877 m) | 49 | 10 | 0 | contact 22, left the lanes 17 |
| Merge lane (the Adams ramp onto CA-110 southbound) | 48 | 0 | 0 | left the ramp 48, the longest after 2.1 s |
| Alone at 10 m/s (22 mph), both scenes | 6 | 0 | 0 | left the lanes 6 |

**Checked with slack (5 more drives, not counted above).** The drive normally stops when one corner leaves the
lanes, which on a one-lane ramp is strict. Letting it go on until a corner is 3 m outside: at road speed the car is
3 m off the ramp within 2.6 s in all 3 drives, so it does not come back. At 22 mph it gets down the ramp and onto
the main road in both drives, up to 4 m from its lane's middle: one reaches the end after making a SUMO car brake
in an emergency, the other hits a car at 31.7 s. So the ramp failure is not a near miss of the rule.

What the car does, measured:

- **Full throttle.** Its choice is the largest acceleration in 90% of steps on the strip. The speed limiter added
  for this test held it to the limit in 87% of steps.
- **No lane keeping.** It drifts across lane lines without correcting. Offline, its top choice stays "full throttle,
  straight" with the car 1.5 m off the lane's middle, 3 degrees off its direction, or with the goal up to 10 degrees
  to the side. Alone at 22 mph it still leaves its lane.
- **No following.** Offline, with a stopped car 12 m ahead at 60 mph, its top choice is still full throttle.
- **Steering in 30 degree steps.** One step at 60 mph turns the car 16.5 degrees in 0.1 s, about 8 g sideways.
- **On the ramp** it drives straight where the ramp bends 3 to 4 degrees and is out of the lane within 2.1 s. With
  the road edge drawn at the lane's side it swerves at once (its top choice is 90 degrees of steering).

Why, as I read it (inferred from the released settings, `config.json` beside the weights): the driver was rewarded
for reaching a goal (+1) and penalised for a collision (-0.75) and for leaving the road (-0.75), on recorded scenes
of 9 s. Nothing rewarded staying in a lane, holding a speed or keeping a gap. It reacts to road edges and to a goal
far off to the side, and to little else.

## What was converted

New code: `traffic/gpudrive_la.py`, `experiments/gpudrive_la_test.py`, `experiments/gpudrive_la_film.py`,
`tests/test_gpudrive_la.py`. The frozen driver is the November port (`traffic/gpudrive_pretrained.py`), whose input
layout I checked again against GPUDrive's simulator source (`src/sim.cpp`, `gpudrive/datatypes/observation.py`).

| Conversion | What it does | Tried |
| --- | --- | --- |
| Road pieces | Lane middles, lines between lanes and outer edges, thinned as GPUDrive does (area threshold 0.1), pieces of at most 20 m (my choice). No edge between the ramp and the lane it joins. | always |
| Moving goal | A point a fixed distance ahead of the car on its lane, moved every step. November used one fixed goal at the road's end. | 30, 40, 60, 100 m |
| Sensors | Nearby cars from the cheap sensor model (fit v02) and tracker; a track becomes a standard 5.0 by 1.8 m box. The car's own pose and the road map are taken as known. | sensors and, to compare, true positions |
| Shoulder | The road edge shown to the driver is moved out from the lane's side. The pass check still uses the lanes. | 0, 0.5, 1, 2 m |
| Steering size | The direction and step count stay the driver's; one step asks for at most 3 m/s2 sideways. | on and off |
| Speed limiter | Holds the lane's limit, at most 60 mph. | on |

The sensors were not the problem: over 40 sensor drives the tracker held 92% of the true cars within 50 m, 0.6 m
from their true place and 0.2 m/s from their true speed, and the drives with true positions failed the same way.

## The pass rule (fixed before the first run)

All of: reaches the end; no contact (full outlines); no corner outside the lanes; mean speed at least 15 m/s;
wholly inside one lane for 80% of the drive; no SUMO car brakes in an emergency. For the merge also: never on the
main road before the ramp joins it.

## Limits

- One released checkpoint (`daphne-cornelisse/policy_S10_000_02_27`, 10,000 scenes). Newer GPUDrive drivers trained
  with human-likeness rewards exist; none was tested.
- One corridor, seeds 1 to 3, 900 cars an hour in each lane. The ramp car was alone on the ramp.
- I could not run GPUDrive's own simulator or Waymo scenes here, so I did not see this driver succeed on its own
  kind of road. The port's network output was matched to upstream in November; its inputs are matched by reading the
  source, not by a side-by-side run.
- About 135 s of SUMO wall time in 108 short drives, outside the study ledger (uncharged development checks).

## Run it

```
python experiments/gpudrive_la_test.py --scene strip --out outputs/gpudrive-la/strip-s1 --seed 1
python experiments/gpudrive_la_test.py --scene merge --out outputs/gpudrive-la/merge-s1 --seed 1 --shoulder-m 1 --steering lateral --goal-ahead-m 30
python experiments/gpudrive_la_film.py outputs/gpudrive-la/films/film.mp4 outputs/gpudrive-la/strip-s1:1:10 outputs/gpudrive-la/merge-s1:4
```

It needs the weights in `outputs/gpudrive-i110/v01/upstream` (kept local, not in Git) and the Adams corridor network.
