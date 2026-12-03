# Hive-mind showcase v01: the first four films

Written by Claude (the "hivemind mappo solver" session) on December 1, 2026, on branch
`2026-11-29-hivemind-mappo`. It reports Phases A to C of the
[showcase plan](hivemind-showcase-plan-v01.md).

**Status: four films made, watched and recorded. Every one is a kinematic replay of saved SUMO runs. Nothing was
driven with physics, nothing was trained, and no new result was run.**

**User request (December 1, 2026):** "Yes, start", in answer to "Start the first four scenes (record and render,
Phases A to C)?"

**Correction (December 2, 2026): the films do not show what their titles say.** The user watched them: "the
syncronized merge doesn't even show. the following distance doesn't even show cars following closely." The
recordings agree. The "close" cars are 19 to 20 m apart, four car lengths, and never more than two are closed
up. The ramp cars enter at 8.7 to 13.9 m/s, 15 to 32 m behind the car ahead, and nothing on screen marks a
message. "Each scene's check holds" below is true of the numbers, and the checks never asked whether a viewer
can see the behaviour. Why, and what the driving would have to do, is in
[hivemind-showcase-driving-v01.md](hivemind-showcase-driving-v01.md). The films are kept as a record and are not
portfolio pieces as they stand.

In this document "our cars" are the cars the driver controls, a "helper" is the car of ours that makes room for
another, and a "request" is one car asking the cars around it for that room.

## The short version

- **Four films of 30 seconds each** are in `outputs/hivemind-mappo/showcase-01/films/` (videos stay out of Git).
- **Each shows one saved row twice or three times:** the same road, traffic and seed under different drivers.
- **Each scene's check holds.** The checks were written in the plan before any filming.
- **Every number on screen is read from the saved runs or measured from the recording being shown.** None is
  typed in, and a test holds the words to the numbers.
- **Every film says on screen that it is a kinematic replay and not a physics drive.**
- **The rows were picked because they show the idea clearly.** Each scene's notes below give the average and
  what the feature costs.
- **Watching the frames found four rendering faults,** all fixed before the films were made. They are listed
  below because the renderer is shared with the main session.
- **Cost:** 233.1 s of SUMO for ten recorded re-runs, each giving its saved trace (uncharged, not a result),
  and Isaac Sim rendering on the GPU: 34 clip renders of about a minute each and about 20 short tests.

## The films

| Scene | Film | Size | Row | Shown |
|---|---|---|---|---|
| S1 | `hivemind-s1-synchronized-merge-with-communication-kinematic-replay.mp4` | 8.9 MB | `hivemind-train` row 31: Adams ramp, seed 7,400,112, all 16 cars ours | Driver v05 beside driver v06 |
| S2 | `hivemind-s2-close-following-and-the-lead-car-braking-hard-kinematic-replay.mp4` | 5.0 MB | `v15-development` row 61: I-110 cruise, seed 6,952,005, 8 cars, all ours | Expert v12 above close following with a braking test, and the same with messages lost |
| S4 | `hivemind-s4-the-radio-fails-kinematic-replay.mp4` | 15.2 MB | `hivemind-val` row 1: Pasadena ramp, seed 7,401,002, all 16 cars ours | Driver v06 with every message arriving, with messages lost, and with a helper's radio dying |
| S5 | `hivemind-s5-a-cooperative-lane-change-where-a-lane-ends-kinematic-replay.mp4` | 4.5 MB | `hivemind-val` row 56: I-110 where the on-ramp lane ends, seed 7,401,003, all 16 cars ours | Expert v12 above driver v05 |

Each film's hash, its clips' hashes, how each clip was drawn, the exact words on screen and what was watched are
in `documentation/evidence/hivemind-showcase/S1.json`, `S2.json`, `S4.json` and `S5.json`.

## S1. Synchronized merge with communication

**What the film shows.** Four ramp cars (orange) and a stream of our other cars (blue) at the Adams ramp.

- **Left, driver v05.** The ramp cars wait while the line passes and enter one by one after it.
- **Right, driver v06.** The merge order is agreed early and the helpers commit to it. Three of the four ramp cars
  enter a gap that a helper opened. By about 23 s the ramp is empty while v05's cars are still entering.

| | v05 | v06 |
|---|---|---|
| Requests made and completed | 4 and 0 | 4 and 3 |
| Merges finished at | 20.9, 23.1, 25.7, 27.8 s | 6.2, 13.6, 18.4, 23.5 s |
| Speed crossing the line | 2.1, 5.7, 8.2, 9.5 m/s | 13.9, 12.5, 9.8, 8.7 m/s |
| Slowest a ramp car goes | 1.1 m/s | 4.3 m/s |
| Seconds a ramp car spends under 5 m/s | 14.9, 13.5, 9.9, 7.2 | 1.4, 0, 0, 0 |
| Seconds on the road, all 16 cars | 500.7 | 477.0 |

**The check (all six lines hold under v06):**

| Line | Value |
|---|---|
| At least two ramp cars merge through a gap a helper opened | 3 |
| No ramp car drops under 2 m/s | 4.3 m/s |
| Every ramp car crosses its line at 8 m/s or more | 8.7 m/s |
| No car brakes harder than 2 m/s² for a request | 1.38 m/s² |
| No collision, emergency braking, stop or cut-in | None |
| All 16 cars spend less time on the road than under v05 | 23.7 s less |

**What the notes must say.**

- **It is a picked row.** Over the 120 development rows v06's later ramp cars merged 3.4 s sooner each. On fresh
  rows the variants that ran gained 0.8 s or nothing.
- **The other cars pay part of it.** On this row the four ramp cars leave the road 41.1 s sooner in all and the
  other twelve cars 17.4 s later in all.
- **This row fails the benchmark's merge gate under v06** and passes it under v05. The gate fails v06 on its
  check of the approach speed, which was reviewed and kept (see
  [hivemind-gate-question-v01.md](hivemind-gate-question-v01.md)).
- **v06 is not the track's driver.** Over the benchmark it did not beat v05, which stays the track's driver
  (see [analysis v02](hivemind-mappo-analysis-v02.md)).

## S2. Close following, and the lead car braking hard

**What the film shows.** Eight of our cars on I-110, seen from the side, in three bands.

- **Top, expert v12, with no messages between cars.** Each car keeps the spacing it starts with: 58 to 81 m
  behind the car ahead, which is 2.2 to 3.0 s at 26.8 m/s. This run has no braking test.
- **Middle, close following.** Cars that tell each other their braking follow at 2.5 m + 0.6 s. Three pairs
  close up. From 45 s the first car of each pair (orange) brakes at up to 4.5 m/s², from 26.8 m/s down to
  about 12 m/s, and each pair brakes together. The two cars that drive alone do not brake and pull ahead.
- **Bottom, the same with 3 in 10 status messages lost.**

| | Close following | With 3 in 10 status messages lost |
|---|---|---|
| Mean headway at the short gap | 0.77 s over 193.8 car-seconds | 0.83 s over 169.8 car-seconds |
| Lowest headway | 0.70 s | 0.74 s |
| Smallest gap in the braking test | 12.6 m | 12.9 m |
| Contact | None | None |

**The check (all three lines hold):** a mean headway of 0.8 s or less for at least 100 car-seconds (0.77 s over
193.8); no contact and a smallest gap above 10 m when the lead car brakes hard (12.6 m); the same with 30% of
status messages lost (12.9 m).

**What the notes must say.**

- **It costs time.** The car ahead drives a little under its target while the car behind closes up. Over plan
  v01's 30 rows our cars finished 139.5 s later in all. On this row the braking run spends 32.2 s more on the
  road than v12's steady run, and that includes the braking test itself.
- **The top band is not the same test.** Expert v12's saved run has no braking test, so the film compares
  spacing, not braking.
- **These runs fail today's gate,** on its comfort and jerk checks. Any car closer than 1.5 s also fails it by
  construction.
- **0.4 s was not run.** The safety arithmetic has no room for it.
- **These driver ids sit on driver v04,** which is fine for a cruise row with no merge.

## S4. The radio fails

**What the film shows.** The Pasadena ramp under driver v06, three times.

- **Every message arrives.** Three requests are agreed and two completed.
- **3 in 10 messages lost and the rest 0.4 s late.** No request is agreed. The ramp cars wait for the line and
  merge without help.
- **A helper's radio dies 6.5 s after it agrees.** The helper goes on holding the gap and its ramp car merges
  as before.

| | Every message arrives | Messages lost and late | A helper's radio dies |
|---|---|---|---|
| Requests agreed and completed | 3 and 2 | 0 and 0 | 3 and 1 |
| Merges finished at | 4.5, 10.4, 15.4, 22.7 s | 4.5, 17.4, 19.6, 21.8 s | 4.5, 10.4, 15.3, 22.9 s |
| Collisions and emergency braking | None | None | None |
| Benchmark gate on this row | Passes | Fails (merge quality) | Passes |

**The check (both lines hold):** no collision and no emergency braking in either fault clip; with the helper
silent mid-merge, every merge time is within 0.5 s of the run without the fault (the largest difference is
0.2 s).

**What the notes must say.**

- **The helper still sees its ramp car.** In the simulator the helper reads that car's state after the radio
  dies. The clip shows that the hold does not depend on the request staying alive. It does not show that a real
  car would know.
- **Losing the messages loses the benefit, not the safety.** With messages lost the ramp cars finish 11.5 s
  later in all than with every message arriving, and the row fails the gate's merge-quality check.
- **On this row the cooperation costs the other cars more than it gains the ramp cars.** With messages lost
  the other twelve cars finish 18.4 s sooner in all, so all 16 cars spend 6.9 s less on the road without the
  cooperation than with it.
- **One row.** The fault settings were tested on this row only (plan v02, Phase 1).

## S5. A cooperative lane change where a lane ends

**What the film shows.** I-110 south where the on-ramp lane ends, seen from the side. The white car and one
other car are in the ending lane and must move over.

- **Top, expert v12, with no messages.** The cars in the next lane (two of them orange) drive past. One sits
  alongside the white car at about 12 s. The white car changes lane at 27.3 s, and the other car is still in
  the ending lane at 1.7 m/s when the clip ends.
- **Bottom, driver v05.** The cars ask for room and the orange cars agree and hold back. The white car changes
  lane at 9.6 s and the other car at 24.7 s.

| | Expert v12 | Driver v05 |
|---|---|---|
| The white car changes lane at | 27.3 s | 9.6 s |
| The other car changes lane at | 35.7 s (after the clip ends) | 24.7 s |
| Slowest of the two | 0.5 m/s | 7.5 m/s |
| Seconds the other car spends under 5 m/s | 11.5 | 0 |
| Requests agreed and completed | None made | 3 and 2 |
| Seconds on the road, all 16 cars | 602.6 | 595.3 |

**The check (all four lines hold under v05):** a request completes (2 do); the merging cars never drop under
5 m/s (7.5 m/s); no safety event; every merging car finishes sooner than under expert v12 (17.7 s and 11.0 s
sooner).

**What the notes must say.**

- **The row was picked by the plan's rule:** among the six I-110 rows of the validation set with every car
  ours, the rows where v05 passes, a request completes and every merging car finishes sooner than under v12.
  Two rows meet it; this one gains 28.7 s in all and the other 10.9 s.
- **The other cars pay part of it.** The two merging cars leave the road 21.4 s sooner in all and the other
  fourteen cars 14.1 s later in all.
- **Both drivers pass the benchmark's gate on this row.**
- **The wider result:** on the first held-out set v05 passed 66 of 80 rows to expert v12's 56, and on fresh
  rows 68 of 100. The end goal's pass marks are not met (see [analysis v02](hivemind-mappo-analysis-v02.md)).

## How the films were drawn

- **Record.** `experiments/hivemind_showcase.py record` ran each saved episode once more with positions
  recorded. Each of the ten gave its saved trace exactly.
- **Render.** Isaac Sim drew each clip with the project's replay renderer,
  `scripts/render_i110_merge_replay.py`, which places every car where SUMO recorded it. The renderer is the
  main session's file and was not edited. `experiments/hivemind_render.py` starts it with the render settings
  this track needs and writes down what it set.
- **Compose.** `experiments/hivemind_film.py` builds each film from its clips with ffmpeg. It reads the words
  from the saved runs, checks that every line fits, and refuses to compose otherwise.
- **The renderer's own check passed for every clip:** the cars' placed positions equal the recorded ones
  (largest difference 0.0 m), and the video decodes to 300 frames.

| Scene | Camera | Drawn with |
|---|---|---|
| S1 | Fixed, over the Adams ramp on the 3D road model | The denoiser off; the renderer's three passes a pose |
| S4 | Fixed, over the Pasadena ramp on the 3D road model | The denoiser off; the renderer's three passes a pose |
| S2 | Follows one car from the side, 100 m away and about 70° up; road drawn from the SUMO network | Twelve passes a pose |
| S5 | The same, following the white car; the white car is the prepared car model | Twelve passes a pose |

### Four faults found by watching the frames

1. **Trails behind every car.** The first S4 clips showed each car as a streak of about fifteen earlier frames.
   Isaac Sim was in its real-time path-tracing mode, whose denoiser blends frames over time. With that
   denoiser off the cars are solid and the picture has a little grain. The same trails appeared at the Adams
   ramp once more passes were used, so both fixed-camera scenes are drawn with it off.
2. **A car that turned half white.** In the first side-on clips the car about 32 m behind the centre showed a
   white side. Sunlight was bouncing off the road and the car's side into a camera 55° up. Raising the camera
   to about 70° removed it.
3. **Frames with every car drawn twice.** Two of the five side-on clips each had one to three such frames in
   a row. With twelve passes a pose instead of three, a scan of every frame of the five clips finds none.
4. **Frames one step behind their time.** With the renderer's three passes a frame shows the poses of 0.1 s
   earlier. Measured on the S2 braking clip: the distances between cars in seven frames fit one scale
   (8.5 pixels a metre) only against the recording one step earlier. With twelve passes they fit the frame's
   own time. S1 and S4 keep three passes, so their frames trail by 0.1 s, and the films' clocks allow for it.

Two framings were also replaced. The first S5 and S2 clips looked back at the cars from ahead, which left the
helping cars a few pixels wide; the side-on camera shows them at the same size as the car they help. The S5
clip was moved to run from 1.0 to 30.9 s so the end of the drawn road stays out of view.

**For the main session, whose renderer this is:** nothing to act on. If its own films use a fixed camera over
the road model, faults 1, 3 and 4 may apply to them.

## What was watched

- **Every clip:** contact sheets at each merge, lane-change or braking time, compared with the recording's
  positions at those times.
- **Every film:** frames at four or more episode times after composition, with the captions and the clock.
- **By measurement:** the distances between cars in the S2 braking clip against the recording (fault 4), and a
  scan of every frame of every clip for doubled or repeated cars.

The times and what was seen at each are in the scenes' evidence files, under `film.watched`.

## What these films do not show

- **A physics drive.** Every car is placed where SUMO recorded it.
- **The average.** Each row was picked, and each scene's notes say what the average is.
- **That cooperation is free.** In S1, S4 and S5 the other cars pay part or all of what the merging cars gain.
- **A learned policy.** Every driver here is a rule. MAPPO changed nothing in plan v01.
- **Scenes S3 and S6,** which are not built.

## Decisions for you

- **SC-6, a portfolio page.** Recommended next: one page with these four films, their captions, the wider
  numbers and what did not work. It needs no runs.
- **SC-1, the next scenes.** S3 (a human driver near the line) needs two tests built and about 100 s of SUMO,
  charged. S6 (a close-following line opening a gap for a ramp car) needs building and may not look right at
  these ramps.
- **SC-5, the films' home.** They are in `outputs/hivemind-mappo/showcase-01/films/` and out of Git. Where
  they are kept is yours to say.
- **H-13, pushing.** Nothing of this track since `8065fc8` is pushed.

## Where the numbers come from

- **Checks and saved runs:** `experiments/hivemind_showcase.py check S1 S2 S4 S5`;
  `documentation/evidence/hivemind-showcase/`.
- **Words on screen:** `experiments/hivemind_film.py words <scene>`, from the same saved runs. The S2 spacing
  under v12 and the braking times are measured from the recordings shown.
- **Who gains and who pays:** each car's last time on the road in the scenes' saved runs.
- **The averages:** [showcase plan](hivemind-showcase-plan-v01.md), [plan v02](hivemind-mappo-plan-v02.md) and
  [analysis v02](hivemind-mappo-analysis-v02.md).
