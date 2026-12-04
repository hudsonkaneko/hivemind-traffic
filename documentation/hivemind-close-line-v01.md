# Hive-mind showcase: the close line

Written December 3, 2026 (the runs are from the night of December 2). The user: "Yes, build it", in answer to "Build
the close line first, about 8 m apart at 60 mph, with up to 200 s of SUMO checks?". This is piece 1 of
[what the driving would have to do](hivemind-showcase-driving-v01.md).

**Everything here is a staged demonstration in SUMO.** The cars were placed by hand, not drawn from a seed. No run
is a benchmark result, and nothing was driven with physics.

## The short version

- **Eight of our cars now hold 7.9 m apart at 60 mph in SUMO.** That is 1.6 car lengths, and the line is 94 m long
  from the first car's nose to the last car's tail. The first films had pairs 19 m apart.
- **The line holds through the braking check and through one radio stopping.** No collision, no emergency braking
  and no stop in any run.
- **Three of the seven SUMO runs failed first.** Each showed a fault in how my close-following driver sat on top of
  the main driver. All are fixed, and the fixed runs are the ones reported.
- **165.0 of the 200 s of SUMO time is used.** My runner stops when under 45 s is left, so three planned checks
  did not run in SUMO then: messages arriving late, 10% of messages lost, and every radio stopping at once. They
  ran later, on the merge piece's allowance: two hold, and with 10% of messages lost the line takes 17.7 s to form
  again after the braking, where its line asks for 15 s (below).
- **No earlier driver changed.** An earlier close-following episode, run once more with today's code, gives the
  trace it gave before.
- **The film is made.** The user judged one still picture first and answered "Yes, film it". The film is 52 s: three
  clips drawn from the saved runs, with no new SUMO run.

## What the cars did

![The close line in SUMO, drawn to scale](../outputs/hivemind-mappo/close-line-01/sheets/close-line-moments.png)

The drawing is to scale, from the recordings. The picture file is not in Git; `python -m
experiments.hivemind_line_sheet` draws it again from the runs.

| Check | What happened | Lines |
|---|---|---|
| Steady, 10 to 20 s | Gaps 7.88 to 7.91 m, every car at 60 mph | Hold |
| The first car brakes from 60 to 30 mph | Smallest gap 6.0 m, at 31 mph. Steady again 10.5 s after the braking | Hold |
| The fourth car's radio stops | The car behind it brakes at 1.55 m/s² at most and slows to 52 mph. The gap is what sensors alone allow after 3.6 s and 42 m by the end | Hold |
| The line with cars beside it, 25 s | The line as above. The cars beside it sit 51.4 to 52.2 m apart | Hold |

**The braking check, in more detail.**

- **The first car's braking builds; it is not a step.** The driver's own comfort limit lets a request change by
  0.3 m/s² a decision. The first car reaches its hardest braking, 4.5 m/s², after 1.5 s and holds it for 1.5 s.
- **The braking eases from car to car:** 4.50, 4.42, 4.33, 4.25, 4.17, 4.10, 4.02 and 3.95 m/s².
- **The gap follows the speed down.** The rule's gap is 2.5 m plus 0.2 s of travel, so it is 7.9 m at 60 mph and
  5.2 m at 30 mph. The smallest gap seen was 6.0 m.
- **The stopping line holds exactly.** At every moment, had the car ahead braked as hard as it can and the car
  behind 0.1 s later, they would have stopped 2.5 m apart or more.

**The radio check, in more detail.**

- **The four cars ahead of the silent car notice nothing.** It still hears its own leader.
- **The car behind it opens the gap; the three behind that stay with it.** All four brake between 1.48 and
  1.55 m/s², and the other six gaps of the line stay 7.4 to 7.9 m.
- **The line ends as two lines of four,** 42 m apart, each 7.8 to 7.9 m inside.

**Every staged run fails the benchmark's own gate, as expected.**

- The seven followers' headway is 0.29 s, under the gate's 1.5 s floor.
- A staged episode is 45 s, so no car reaches the road's end, which the gate also asks for.
- The cars beside the line pass the gate's headway check, at 1.9 s.

## What was built

All of it is this track's own code. Each addition is off unless a row carries a staged scene or a driver name asks
for it.

- **Staged traffic** (`traffic/hivemind_stage.py`). A scene names rows of cars, each in one lane, with a speed and a
  gap. It is written in the benchmark's own file format.
  - SUMO would not place a car 8 m behind another at 60 mph, so the line's cars are written with SUMO's insertion
    checks off. Every other car is placed with them on.
- **Two staged rows** (`hivemind-stage`), on the benchmark's 60 mph cruise road: the line by itself for 45 s, and
  the line with four of our cars in the lane on each side for 25 s.
- **Driver names `rule:hivemind-v05-close02` and its check variants.** Driver v05 with:
  - a 0.2 s gap behind a talking car of ours;
  - 0.1 s allowed for the radio and the brakes, where 0.3 s was. That is the "about 8 m apart at 60 mph" the user
    approved;
  - the four corrections in the next section.
- **Status messages that arrive late or not at all,** for the checks, in this track's environment class.
- **The check runner** (`experiments/hivemind_line.py`). Each check's lines are in its code, written before the
  check ran. It counts every run's SUMO seconds and refuses to start once the allowance could be passed.
- **The control loop run offline** (`experiments/hivemind_line_offline.py`): the same functions in the same order,
  without SUMO.
- **The film** (`experiments/hivemind_line_film.py`) and the two pictures (`experiments/hivemind_line_sheet.py`).
- **316 track tests pass.**

## What went wrong first, and what each fix is

| Run | What the cars did | The cause | The fix |
|---|---|---|---|
| 1 | Every follower braked at 4.5 m/s² in the first second. The gaps opened to 12 to 22 m and never closed | Each car's limit at its first decision came from the observation made at the reset, before the close rule was attached. That observation used the ordinary 1.5 s rule | A staged scene starts with the close rule on and one status message already delivered to every car |
| 1 | After that, every car drove 2 m/s under its target and only the last one closed up | Each car slowed for the car behind it. That works for a pair and stalls a line | Only the line's first car slows, for whichever car is furthest behind its place |
| 1 and 4 | A car braked at 2 to 3 m/s² with nothing wrong, each time it reached a join between two stretches of road | At a join the main driver lists the car two ahead as a vehicle crossing the path, 20 to 30 m away, and brakes for it by the 1.5 s rule | A close follower leaves out the cars ahead of its own leader in its lane |
| 3 | When a radio stopped, the car behind braked at up to 3.7 m/s² and fell to 34 mph. The gap opened to 80 m | Once the leader was silent, the main driver's own speed target took over. That target is made for the 1.5 s rule: 3.6 m/s for a car 8 m behind another | While the gap reopens, the close rule's gentle command governs |

Two more weaknesses showed in the offline loop before any SUMO time was spent on them.

- **A quiet radio was answered too soon.** The rule braked at 1.5 m/s² at the second lost message. With 10% of
  messages lost that happens about twice in three seconds somewhere in a line of eight, and the line slowly fell
  apart. The braking now grows over 0.5 s of silence.
- **A gap took too long to come back after a disturbance.** The follower now pulls harder toward its gap and its
  leader's speed (0.5 and 3, where the pairs of Phase 2 had 0.2 and 2).

## The rule for a radio that stops

- **Before:** the moment a leader's messages were more than 0.2 s old, the bound for a silent leader applied in
  full. At a 7.9 m gap that is braking at 4.5 m/s² at once.
- **Now:** the car opens the gap braking no harder than 1.5 m/s² for the radio's sake, and that grows over 0.5 s.
- **What stays in full:** the close bound, which is worked out from the measured gap and speeds. A leader that
  really brakes is answered as it is with the radio on.
- **What it costs:** for a few seconds the car is closer than its sensors alone would allow. In the radio check
  that lasted 3.6 s. Under the earlier rule it would last about 2.3 s (offline loop), with braking at 4.5 m/s².

## The SUMO time

| Run | What | Seconds | Outcome |
|---|---|---|---|
| 1 | Braking | 18.6 | Failed: the start |
| 2 | Braking | 21.4 | Every line holds |
| 3 | One radio stops | 20.8 | Failed: the main driver's target |
| 4 | One radio stops | 23.8 | Failed: the road join, across the break |
| 5 | One radio stops | 23.7 | Every line holds |
| 6 | The line with cars beside it | 29.0 | Every line holds |
| 7 | An earlier episode again | 27.7 | The same trace as before |
| | | **165.0 of 200** | |

- **The time is the user's allowance for this piece.** It is not charged to the study's ledger, as a code check is
  not. No benchmark row and no held-out row ran.
- **Run 7** is `rule:hivemind-v04-gap06-brake` on `v15-development` row 61, the braking clip of the first
  close-following film. Its trace is `24933eb2530d`, as step `p2-05` saved it.

## The three checks that did not fit, run in SUMO later

The first allowance stopped these. They ran on December 3 on the next piece's allowance (the user: "Yes, start it",
up to 600 s for the merge into this line), before any run of the merge: four runs, 84.9 s. Each is one staged run of
row 0, judged by the lines below, fixed in code before it ran. Until then the numbers here were the offline loop's;
they are kept beside SUMO's.

| Check | SUMO | The offline loop had given |
|---|---|---|
| Braking, with every message one decision later than usual | Every line holds. Steady gaps 7.89 to 7.91 m. Smallest gap 5.95 m. Steady again after 10.6 s | 5.95 m; steady again after 10.7 s |
| Braking, with 10% of messages lost (the cruise case's own rows lose 10%) | No collision, emergency braking or stop. Steady gaps 7.88 to 7.95 m. Smallest gap 5.95 m. Steady again only after 17.7 s: **this fails the 15 s line** | 17.6 to 19.2 s in four of five draws; not formed again by the end in the fifth |
| Every radio stops at once | No car brakes harder than 1.55 m/s². The cars slow one behind another; the last falls to 11.5 m/s (26 mph) before the gaps are open | The same |
| One radio stops, under the earlier rule | Not run again | The car behind brakes at 4.5 m/s² |

- **The first run with lost messages was not the check it was meant to be,** and is kept as it was. With a message
  lost, a car inside the line counted as the first car of a line for a moment, and the braking test started on each
  such car in turn: six of the eight cars braked to a standstill (the run counts eight stops), with no contact (the
  smallest gap was 2.97 m, at rest). The gap table's `brake_car` now names the one car the test is for, and the second run, under a new
  driver name, is the check.
- **Evidence:** `documentation/evidence/hivemind-close-line/L1-brake-late.json`, `L1-brake-loss10.json` (the first
  run), `L1-brake-loss10-2.json` and `L1-silent-all.json`. The clock seconds are counted in
  `documentation/evidence/hivemind-line-merge/runs.json`, against the merge piece's 600 s. Not charged to the study's
  ledger.

## What this does not show

- **A step to full braking.** The first car's braking builds over 1.5 s. A car ahead that brakes at once, such as a
  human driver in front of the line, was not staged. The line arithmetic holds that case without contact; SUMO has
  not been asked.
- **Run 2 with the final code.** The braking run was made before the last two corrections. Both act only behind a
  silent leader, and no car was silent in that run. It was not run again.
- **A human driver near the line.** The rules for one exist and were not staged: a car cutting in, or a human
  driver close behind the last car.
- **A car joining or leaving the line.** That is piece 3. One car joining it is in
  [the merge into the line](hivemind-line-merge-v01.md).
- **A real car.** 0.1 s is what the simulator's cars need. A real car's radio and brakes are slower, and a real
  line 7.9 m apart would need them not to be.
- **Physics.** These are SUMO positions.

## The still picture

![Two rendered views of one moment](../outputs/hivemind-mappo/close-line-01/sheets/close-line-still.png)

This is for you to judge before any film. The picture file is not in Git.

- **Two views of one moment,** 15 s into the run with cars beside the line, drawn by the project's replay renderer,
  unchanged. They are a kinematic replay of that run.
- **From the side,** all eight cars of the line are in the picture, with two ordinary-rule cars in each lane beside
  it. The cars are small, because the line is 94 m long.
- **From behind the last car,** the near cars are large and the far ones overlap in the distance. This view makes
  the near gaps look wider than the far ones.
- **Every car is the renderer's plain model.** The full car model exists for one car only.
- **The user saw this still and answered "Yes, film it".**

## The film

`outputs/hivemind-mappo/close-line-01/film/close-line.mp4`: 52.3 s, 1280 by 1080, 10 frames a second. It is not in
Git. **It is a kinematic replay: every car is drawn where SUMO recorded it.** The film says so on every frame.

| Clip | From | Seconds of the run shown | Length |
|---|---|---|---|
| 1. Steady, with ordinary-rule cars in the lanes beside the line | Run 6 | 6 to 16 | 10 s |
| 2. The first car brakes from 60 to 30 mph | Run 2 | 19 to 38 | 19 s |
| 3. The fourth car's radio stops | Run 5 | 19 to 42 | 23 s |

- **No SUMO run was made for it.** The three runs are the saved ones. Each was drawn twice by the replay renderer,
  unchanged: from the side and from behind the last car. The six renders took 32 to 49 s each.
- **Each frame has both views,** one above the other, as the still has.
- **The words on a frame are measured, not typed in.** The two lines under the side view come from the recording at
  that frame's time: the gaps in metres and car lengths, and the speeds.
- **Two labels are drawn over cars:** "braking" over the first car while it brakes at 1 m/s² or more, and "radio
  off" over the fourth car from the moment its radio stops. Each is placed from the car's recorded position and the
  camera position the renderer saved for that frame.
- **The braking clip also draws the first car's speed as a bar.** A camera that follows a line does not show the
  line slowing down.

**How the frames were checked before the film was put together.**

- **Every side-view frame against its recording.** The hood and the boot of each car of the line must be the line's
  colour where the recording puts them. 2,414 of 2,416 points are, in the steady clip; 3,209 of 3,216 in the braking
  clip; 4,336 of 4,336 in the radio clip. Every miss is the last car's boot at the picture's left edge.
- **The whole line in the picture.** Worked out from the recordings before drawing, for every frame of every view.
  The radio clip's side view is drawn from further away for this, because its line grows to 127 m.
- **Watched:** each rendered view and the finished film as sheets of one frame a second, and frames at full size.

**What a viewer sees, and what a viewer does not.**

- **Steady:** eight cars about a car and a half apart, with cars about 51 m apart in the lanes beside them. Nothing
  moves in the picture but the lane marks.
- **Braking:** the line shortens and lengthens again. The slowing shows in the speed bar and the lane marks, not in
  the cars. This clip has no cars beside the line: the saved braking run is the line by itself.
- **Radio:** the line parts into two lines of four. Late in the clip the place where the road's right-hand lane
  ends passes through both views.
- **The cars are plain models on a road drawn from the SUMO network.** There is no scenery.

## Decisions for you

- **CL-1, the film: answered "Yes, film it", and done.**
- **CL-2, the three checks that did not fit: done,** first on the merge piece's allowance. With 10% of messages lost
  the line takes 17.7 s to form again after the braking, over its 15 s line; the other two hold.
- **CL-3, what comes next: answered "Yes, start it"** for a car merging into this line where the lane ends on I-110
  (piece 3, up to 600 s). Its first SUMO run, on December 4, passed every line fixed for it: see
  [the merge into the line](hivemind-line-merge-v01.md). Message marks on screen (piece 2) wait.
- **Still open from before:** SC-1 to SC-6 of the showcase plan, and H-13 (pushing this branch).

## Where the numbers come from

- **Each check's measurements and lines:** `documentation/evidence/hivemind-close-line/L1-*.json`, one file a run,
  the failed runs included.
- **The SUMO seconds:** `documentation/evidence/hivemind-close-line/runs.json`.
- **The earlier episode's trace:** `documentation/evidence/hivemind-close-line/earlier-id.json`.
- **The offline loop's numbers:** `python -m experiments.hivemind_line_offline`.
- **The benchmark gate's verdict on a staged run:** the run's saved report, graded by the benchmark's own function.
- **The causes of the failed runs:** each run's `expert.jsonl`, the driver's own record of every decision.
- **The two pictures:** `documentation/evidence/hivemind-close-line/pictures.json` holds every sentence written on
  them and how the still's two frames were drawn.
- **The film:** `documentation/evidence/hivemind-close-line/film.json` holds its hash, how each view was drawn and
  from which run, the frame checks, a sample of the words on screen and what was seen on watching it.
