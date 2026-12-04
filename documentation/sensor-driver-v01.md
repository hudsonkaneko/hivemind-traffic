# Sensor driver v01: the hive-mind driver deciding from each car's own tracks

Branch `2026-12-03-isaac-live-test`, December 3, 2026. The user: "Yes, build driver".

**What this is.** SUMO only, no physics, nothing trained, no held-out row. First three uncharged code checks on
two development rows; then, on December 4, one charged comparison with v05 on 140 development rows (step sd-01,
344.9 s, below).

## The result in short

- `rule:hivemind-v05-sensors` is today's driver (`rule:hivemind-v05`) with its knowledge of other cars replaced by
  what each car's tracker holds. It drove both rows to the end with no collision and no emergency.
- The machinery changes nothing by itself: handed the true state, it drives exactly as v05 does (the same trace
  on both rows).
- On these two rows the sensor driver made the same merges at the same times as v05. What differed was comfort:
  its requests were jerkier, and the environment's guard overrode it in 2 and 1 episodes where it overrode v05 in
  none.
- While driving, a car knew 89% and 86% of the background cars within 120 m. About 2% of its tracks were on no car.
- A car needs its sensors running before its first decision. Without a warm-up, a ramp car committed to a merge at
  0.1 s ahead of a car it had not yet confirmed, and cut in.
- **Over 140 development rows (step sd-01) it is clearly worse than v05:** 73 rows pass against 114, no
  collision, but 2 emergency brakings with cut-ins (v05 none), 26 stops (v05 2), 9 of them on a free road, and the
  guard overrode it in 73 episodes (v05 0). The gap is smallest with 12 of 16 cars ours (27 of 40 against 34) and
  largest at the I-110 lane end (4 of 20 against 13). Why is not measured yet.

## How it works (`traffic/sensor_driver.py`)

Today's driver reads the simulator through the environment object it is handed, in about 30 places. Here each of
our cars is handed a copy of that object whose list of cars is what the car knows:

| Who | What the car knows |
|---|---|
| Itself | Its true state (its own odometry and place on the map) |
| Our other cars | Their true state, as they would report it by message |
| Every other car | Only its own tracks: the cheap sensor model (fit v02), then the tracker with 1 s of memory |

A track is a point with a speed. To become something the driver can read it is:

- placed on the nearest lane of the map, which gives a lane and a position along it;
- given a front bumper: a car length ahead of the point when the car is ahead (the point is its rear), at the point
  when it is behind, half a length when beside;
- given an assumed length (5 m), zero acceleration, and the commonest known route through its lane;
- dropped when it lies on one of our own cars (that car reports itself) or more than 3 m from any lane.

From that list the driver works out everything it did before: the cars ahead and behind in its lane and the
neighbouring lanes, the merge context, the cars it projects onto its path, the lane-change check, and the
acceleration limit it is given.

## What still comes from the simulator's truth

- **The environment's guard.** The pinned environment enforces its following limit and refuses unsafe lane changes
  from the true state, whatever the driver asks. So this measures the driver's decisions on sensed data. It does
  not measure safety on sensors alone.
- **The environment's merge speed target.** It is worked out from the true merge gaps, and the driver reads it as
  its target speed. Replacing it needs the environment's own per-car memory; not done.
- **Our own cars**, by message, with no delay or loss beyond what the call protocol already models.
- **Other drivers' habits** (how hard a background car brakes, its time gap): SUMO's usual values are assumed.
- **Plans our cars share** through the one driver object, as today.

## The checks (`experiments/hivemind_check.py`, uncharged, development rows only)

Rows: `hivemind-train` 120 (Adams on-ramp, 8 of 16 cars ours) and 160 (I-110 lane end, 8 of 16 ours).

| Check | What ran | What it showed |
|---|---|---|
| 01 | Row 120; v05, the truth-fed machinery, the sensor driver | Truth-fed equals v05. Sensor driver ran. Two faults of mine found, below |
| 02 | Rows 120 and 160, limit fault fixed | Truth-fed equals v05 on both. The cut-in on row 120 remained |
| 03 | Rows 120 and 160, warm-up added | Truth-fed equals v05 on both. No cut-in. The table below |

Check 03:

| Measure | Row 120, v05 | Row 120, sensors | Row 160, v05 | Row 160, sensors |
|---|---|---|---|---|
| Collisions, emergencies, cut-ins | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 | 0, 0, 0 |
| Ramp car merged at | 11.7 s | 11.7 s | 26.3 s | 26.3 s |
| Our 8 cars' last decisions, summed | (reference) | 0.7 s sooner | (reference) | 0.2 s later |
| Episodes where the guard overrode the driver | 0 | 2 | 0 | 1 |
| Recorded gates failed | merge quality | merge quality, comfort or control | merge quality | merge quality, request jerk |
| Background cars within 120 m known | all (truth) | 88.8% | all (truth) | 86.4% |
| Tracks on no car | none | 2.1% | none | 1.8% |
| Steps the driver's limit differed from the true one | 0 | 6 of 2,431 | 0 | 2 of 3,081 |
| Lane changes asked that the true check refuses | 0 | 0 of 0 | 0 | 0 of 1 |

Both rows fail the merge-quality gate under v05 as well, so neither row can show the sensor driver passing or
failing the benchmark. The added failures are comfort gates. The likely cause is that a tracked car's speed and
gap jump from scan to scan and the driver's requests follow them; that is a reading of two rows, not a measured
cause.

### Two faults of mine the checks found

- **The acceleration limit.** I first rebuilt the driver's limit from the environment's published formula. The
  truth-fed run showed the formula above the environment's real limit in 42% of steps, so the sensor driver was
  being told it could accelerate harder than v05 is told. Now only the following bound is exchanged for the sensed
  car ahead; the rest of the environment's limit stands.
- **Cold start.** An episode begins with cars already on the road and, in my first version, empty trackers. A
  track needs two detections, so at 0.1 s the ramp car on row 120 saw no stream car, committed to merge, and cut in
  ahead of a car it confirmed 0.1 s later. Now each episode's sensing starts 1 s early: the cars are moved back
  along their headings at their speeds and scanned from there. That is an assumption about the second before the
  episode, not a recording of it.

## The scored comparison: step sd-01

The user, December 4, 2026: "Yes, run it", to "Should I run it with a 650 s cap?". SUMO only, no physics, no
held-out row. Ledger phase `hivemind-14`, charged **344.9 of 650 s** (282 episodes, 16 workers, below normal).
`rule:hivemind-v05-sensors` and `rule:hivemind-v05` once each on `hivemind-train` rows 40-179: the Pasadena and
Adams ramps with 4, 8 and 12 of the 16 cars ours and the I-110 lane end with 8 of 16, 20 seeds each.
Report: `experiments/sensor_driver_report.py`; evidence in `documentation/evidence/sensor-driver-v01/sd-01/`.

**v05 was run again** because the environment and driver code changed after its saved runs (step d2-02). On the
84 rows both steps ran, all 84 traces are the same, so the changes did not change v05's driving.

**Result: the sensor driver is clearly worse than v05.**

| Measure (grading option 1) | v05 | Sensor driver |
|---|---|---|
| Rows passing, of 140 | 114 | 73 |
| Patterns passing (road and seed, every share), of 60 | 42 | 15 (better in 5, worse in 32) |
| Collisions | 0 | 0 |
| Emergency braking | 0 | 2 (rows 110 and 117, each with a cut-in) |
| Cut-ins | 3 | 8 |
| Stops / stops on a free road | 2 / 0 | 26 / 9 |
| Episodes where the guard overrode the driver | 0 | 73 |
| Later ramp cars, seconds under 2 m/s | 216.0 | 365.9 |
| Seconds on the road, all vehicles, against v05 | | +164.5 (ours -79.1, human drivers +243.6) |

| Rows passing | v05 | Sensor driver |
|---|---|---|
| 4 of 16 ours | 35 of 40 | 21 |
| 8 of 16 ours | 45 of 60 | 25 |
| 12 of 16 ours | 34 of 40 | 27 |
| Adams | 55 of 60 | 36 |
| Pasadena | 46 of 60 | 33 |
| I-110 lane end | 13 of 20 | 4 |

The loss is smallest with 12 of 16 ours, where most neighbours report by message, and largest with 4 of 16.

**Gate failures, rows:** v05 rolling_merge_quality 39. Sensor driver rolling_merge_quality 58,
per_car_route_comfort_or_control 32, raw_request_jerk 17, native_emergency_or_missing_accounting 2.

**What the cars knew** (each episode's `sensing.json`, summed): 88.9% of background cars within 120 m known;
22.2% of tracks on memory; 2.4% of tracks on no car; 16,713 track-steps off the road map; the sensed following
limit above the true one in 566 of 337,267 car-steps and below in 53; 29 lane changes asked (all at I-110), none
refused by the true check.

**Why: first look at the saved runs** (no new simulation; script not committed, numbers here):
- **Ramp cars see the stream late.** Of 133 ramp cars that waited for a human car under both drivers, the sensor
  driver first knew one more than 1 s later than v05 for 50 (within 1 s for 80; mean 1.9 s later). In row 88 v05
  knew the stream car from 3.9 s, the sensor car from 9.8 s: it crept on toward the line and then stopped hard,
  though both merged at 17.8 s. This fits the extra stops, merge-quality and comfort failures and the cut-ins.
  Not shown: why the sighting is late (occlusion or angle at the ramp is the likely reason).
- **Following a braking car.** The guard overrode the sensor driver in 382 car-steps (v05 0): 275 for following,
  90 unattributed, 17 comfort, 2 grade. In 256 of the 275 following overrides the car ahead was known as a track
  and in 253 the car was already braking, at gaps of 14 to 39 m: it braked too little. Likely reason, not checked:
  the tracker's smoothed speed lags a braking car (speed error up to about 2.8 m/s at the 95th percentile).
- **Not the main cause:** tracks on no car (2.4%); the stops traced were real stream cars seen late. The true
  check refused none of the 29 lane changes asked.

## Limits

- **Development rows only**, one seed set, merge roads only; nothing held out.
- **The guard and the merge target are truth** (above). With half or more of the 16 cars ours, much of what a car
  needs also arrives by message.
- **Merge rows only.** A task that names a scripted car by its id (passing, following) is not covered.
- **Flat sensing.** The corridor is sensed as one deck with no road structure in the way.
- **The cheap model overstates what is known at 60–100 m** once memory is added (`sensor-tracker-v01.md`).
- **Cost.** A copied environment and two extra context builds per car per step; the two-row check took 20 to 24%
  longer per sensor episode than v05's. Not optimised.
- **`experiments/hivemind_pool.py` gained two driver names** on this branch. The hive-mind branch has the same
  file; a merge will need both sets of names.

## Not done yet

- Fixes for the two causes above (treat unseen stream as possibly occupied on a ramp; a faster or more cautious
  estimate of a braking leader), in uncharged code checks first.
- The environment's merge speed target from sensed gaps.
- The same driver on the whole LA model (it needs the whole-model environment from
  `policy-everywhere-and-gains-v01.md`).
- A map preview for each car, and the full car in the lidar scene.
