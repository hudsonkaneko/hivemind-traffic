# Sensor driver v01: the hive-mind driver deciding from each car's own tracks

Branch `2026-12-03-isaac-live-test`, December 3, 2026. The user: "Yes, build driver".

**What this is.** SUMO only, on two development rows of the hive-mind benchmark. No physics, nothing trained, no
held-out row, nothing charged. These are code checks: they show the driver runs and what it does on two rows. They
are not a result about how well it drives.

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
- Not measured yet: how it scores against v05 over many rows. That is a charged run and needs the user's yes.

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

## Limits

- **Two rows.** Nothing here says how often the sensor driver passes where v05 passes.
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

- The scored comparison against v05 over the development rows with fewer of our cars (4, 8 and 12 of 16).
- The environment's merge speed target from sensed gaps.
- The same driver on the whole LA model (it needs the whole-model environment from
  `policy-everywhere-and-gains-v01.md`).
- A map preview for each car, and the full car in the lidar scene.
