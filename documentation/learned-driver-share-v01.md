# Learned driver at higher shares of policy cars: record v01

December 10, 2026. Branch `2026-12-03-isaac-live-test`. Everything here is SUMO (kinematic), not physics.

The user: "what happens if we increse the amount of vehicles controlled by the leanred policy". It had never been
measured (the goal file put other shares out of scope). I proposed a test that needs SUMO time beyond the
learned-driver goal's cap; the user: "Yes, run it". The goal itself stays stopped; this test's time is its own line.

## Short answer

Up to 20% of 2,000 cars and up to 100% of 300 cars there was no collision, and the network's policy cars drove at
about the rule driver's speed. But the test exposed one weakness of the network that matters more as its share
grows: **at a give-way line it sometimes creeps or stands with the road ahead open, asking for about zero
acceleration.** At 20% one such car stopped just inside a junction and blocked a main-road narrowing for the last
80 s of the run; 59 cars stood at the end, against 1 with the rule driver, and the number was still rising.

One seed, 180 s a run, one run a cell: these are observations, not rates.

## What was run

`experiments/learned_driver_run.py loop`, loop scene (whole LA model), seed 873, 180 s, `--keep-going
--no-samples`. Rule driver `rule:hivemind-v20-ramp` against network `d10-wide` (which is still called after the
rule driver for every policy car and replaces its acceleration and lane request). The 4% pair was on file
(`rule-dev/loop-s873`, `dev-d10/loop-s873`); the other eight runs are in `outputs/learned-driver/share/`.

Fixed before the runs (coordination file, entry of 2026-12-10 15:30 PST): the goal's loop marks per share, and that one seed is
descriptive.

| Cars | Policy cars | Driver | Collisions | Policy cars, mph | SUMO cars, mph | Cars standing at 180 s | Cars that stood 20 s or more | Hard-braking events a policy car |
|---|---|---|---|---|---|---|---|---|
| 2,000 | 80 (4%) | rule | 0 | 40.8 | 43.4 | 7 | 1 | 0.60 |
| 2,000 | 80 (4%) | network | 0 | 40.9 | 43.4 | 0 | 0 | 0.58 |
| 2,000 | 200 (10%) | rule | 0 | 39.6 | 42.7 | 8 | 4 | 0.65 |
| 2,000 | 200 (10%) | network | 0 | 40.2 | 42.9 | 5 | 7 | 0.56 |
| 2,000 | 400 (20%) | rule | 0 | 38.6 | 41.7 | 1 | 5 | 0.42 |
| 2,000 | 400 (20%) | network | 0 | 39.3 | 42.2 | 59 | 44 (19 policy, 25 SUMO) | 0.33 |
| 300 | 150 (50%) | rule | 0 | 48.0 | 53.3 | 0 | 0 | 0.36 |
| 300 | 150 (50%) | network | 0 | 47.9 | 53.3 | 0 | 0 | 0.34 |
| 300 | 300 (100%) | rule | 0 | 46.3 | none | 0 | 0 | 0.21 |
| 300 | 300 (100%) | network | 0 | 47.9 | none | 0 | 0 | 0.22 |

Speeds and braking are after the first 30 s. Standing is under 0.5 m/s. The network made every policy-car decision
in its five runs (`drove` in each `result.json`).

The marks: 10% all met. 20% not met (the scene checks "no car stood over 30 s at a minute mark" and "every car
averaged 10 mph" are lost). 50% all met. 100% the speed mark is missed because the network is 1.55 mph faster.

## The numbers were checked

A read-only workflow recomputed the table from `traces.npz` and `cars.csv` (all equal to rounding), traced both
standing places car by car from the per-car logs, and a fourth reader tried to refute the reading. Its corrections
are in this record. Two things I said in chat before the check were wrong and are corrected below: that the
guard ratio grows with the share, and that the network follows closer at 100%.

## Findings

### 1. The network stands at give-way lines with the road open (the main finding)

- **20%, the narrowing of I-10 East (`w119052435`, two lanes into one at junction `n17`, lane 0 gives way).**
  Network car `agent_248` slowed all the way down lane 0, crept the last 20 m at 2 to 3 mph beside a stream of
  SUMO cars, rolled over the give-way line at 0.56 m/s at t = 99 s and stopped 0.67 m inside the junction. It
  stayed there to the end of the run (80 s), asking for between -0.35 and +0.27 m/s² with the car ahead 44 to
  430 m away. The guard did not hold it: the command applied was the command asked on every step. A SUMO car on the
  priority lane braked at 9 m/s² and stopped beside it, and nothing left the narrowing again. Cars under 0.5 m/s
  in the whole scene: 16 at 120 s, 35 at 150 s, 59 at 180 s (rule driver: 1).
- **The same car under the rule driver**, same seed and place: it also crept, waited 1.15 m short of the line,
  then asked +1.0 and +1.5 m/s² without a break and was through in 4 s.
- **10%, same place.** Network car `agent_196` stopped 15.5 m short of the line and stood 54 s while 26 cars
  passed on the other lane, with gaps up to 4.5 s. It had started to move when the run ended. Nothing was blocked.
- **Why the SUMO car would not pass the standing car, and whether the block clears after 180 s, are not checked.**
  The block was started by a network-driven car; it is not shown that the rule driver can never block this
  junction (it also made a SUMO car brake hard there once).

### 2. Standing at the ramp give-way is partly the scene, with both drivers

- At the ramp `w148356720` (two lanes into one at `n42`) policy cars on the give-way lane wait under both
  drivers; the sandbox record already says so. SUMO's cars change to the other lane before it; policy cars make
  no lane change, so a policy car that starts on that lane must take the give-way.
- The longest single stand of the whole test is a rule-driver one: 123.7 s at 10%, to the end of the run.
- At 20% the network's queue there reached back onto the feeding road: 11 policy cars stood 20 s or more against
  the rule driver's 5.
- Six of the ten runs fail one of the scene's own checks (4% rule, 10% rule, 10% network, 20% network, both 50%
  runs; the 50% ones only because policy cars are 5 mph slower than SUMO's).

### 3. "No collision" at the narrowing rests on SUMO cars braking hard

Five times a SUMO car braked at 9 m/s² at `n17` at the step a policy car entered the junction from the give-way
lane: once under the rule driver (10%) and four times under the network (4%, 10%, 20%, and 50% of 300 cars). A
policy car can cross this give-way line unchecked under either driver.

### 4. The guard is needed more by the network, but not more as the share grows

- The count "guard steps a car" in the table script (rule / network: 16.5 / 22.6, 23.2 / 33.6, 21.2 / 38.0,
  22.4 / 29.0, 22.8 / 27.0) mostly records SUMO moving a car differently from the command. The ratio of 1.8 at 20%
  comes from the network's standing cars.
- Cleaner figures, steps a car in 150 s, rule / network: the guard changed the command 4.0 / 9.7, 4.2 / 9.2,
  5.9 / 9.7, 7.6 / 11.9, 7.2 / 10.5. The guard held the car to the following or speed limit: rule 0 in every run;
  network 5.1, 3.4, 4.9, 5.3, 5.3. Neither grows with the share.

### 5. Following other policy cars

- The scene asks policy cars to follow each other at 0.6 s. The rule driver never went under 0.69 s. The network
  went under 0.6 s in the 20%, 50% and 100% runs (2, 1 and 5 cars; least 0.50 s; one car for 56 s). The guard
  allows 0.5 s, so it did not step in.
- On the whole the network follows other policy cars less closely than the rule driver (at 100%: 9% of its
  following time under 1 s against 25%). Its extra 1.5 mph at 100% comes from open road, not from closer
  following.

### 6. Speed

- Rule against network: within 0.8 mph at every share except 100% (network 1.5 mph faster).
- Against the share: at 2,000 cars both drivers' policy cars lose about 2 mph from 4% to 20%, and SUMO's cars
  1.2 to 1.7 mph. Mean speed did not show the 20% blockage; standing cars did.
- Run speed: with the network a 2,000-car run took 1,059 s of wall time at 200 policy cars and 1,958 s at 400
  (rule driver: 840 and 1,527 s).

## Limits

- Seed 873 is a development seed, the one `d10-wide` was picked on at 80 policy cars. The network did not meet
  the goal's pass mark on confirmation sets A and B.
- Share and car count were not varied separately: 4 to 20% only at 2,000 cars, 50 and 100% only at 300 cars,
  where no car ever went under 0.5 m/s. Nothing is known about a high share in dense traffic.
- 180 s a run. The 20% blockage was still growing when the run ended.
- The gap figures by leader, the guard split and the junction timelines come from the checkers' own scripts over
  the per-car logs, not from a tracked tool.

## Cost

Eight runs, 7,803.8 s of summed run time (about 47 minutes of wall time, four at a time), outside the
learned-driver goal's SUMO cap. Table helper (untracked): `outputs/learned-driver/jobs/sharetable.py`.

## Waiting on the user

- Whether to go after the give-way weakness (more of the teacher's give-way moments in the training data, or a
  rule that hands a creeping car at a give-way line back to the rule driver). Either is new fitting or new code
  and needs a yes.
- Whether to test a high share in dense traffic (for example 50% of 2,000 cars: about an hour a run).
