# Hive-mind showcase plan v01: scenes for a portfolio, and what each one needs

Written by Claude (the "hivemind mappo solver" session) on December 1, 2026, on branch
`2026-11-29-hivemind-mappo`. It follows [analysis v02](hivemind-mappo-analysis-v02.md).

**Status: Phases A to C are done (December 1, 2026). The first four scenes are filmed, each as a kinematic
replay with its check holding: see [the films](hivemind-showcase-films-v01.md). Phases D to G are not started.**
Every number below is from runs already saved.

**Correction (December 2, 2026): the four films do not show what their scenes promise,** as the user found on
watching them. This plan's checks counted numbers and never asked whether a viewer can see the behaviour. What
holds the driving back, and what a close line and a merge at matched speed would take, is worked out in
[hivemind-showcase-driving-v01.md](hivemind-showcase-driving-v01.md). Its pieces 1 to 4 replace Phases D to G
as the next steps.

**Update (December 3, 2026): piece 1, the close line, is built.** Eight of our cars hold 7.9 m at 60 mph in SUMO,
through a braking check and through one radio stopping. The user judged one still picture and then asked for the
film ("Yes, film it"): 52 s, three clips, a kinematic replay of the saved runs. See
[the close line](hivemind-close-line-v01.md). Pieces 2 to 4 are not started.

**What changed in the making:** S4 became one film of three panels and S2 one film of three bands, where this
plan spoke of pairs of clips. S2 and S5 are seen from the side, not from the first video's camera. The clips took
about a minute each to draw, not four.

**User requests (December 1, 2026):**

> i think i want to be able to showcase different scenarios for the portfolio. includeing things like a
> syncronized merge with communication, the close following distance etc.
> how can we optimize the training to get to that point?

and "Yes, write it", in answer to "Write the showcase plan (a document, no runs)?"

In this plan, "our cars" are the cars the driver controls and "human drivers" are SUMO's own background cars. A
"helper" is the car of ours that opens a gap for a merging car. All of it is SUMO, with no physics, unless a line
says otherwise.

## The short version

- **The aim changes.** The benchmark asked whether a driver passes 85% of unseen rows. A portfolio asks whether a
  viewer can see the cars do a thing, and whether the numbers beside it are honest.
- **Six scenes.** Four can be filmed from drivers that exist today. One needs two scripted tests. One, a line of
  close-following cars opening a gap for a ramp car, needs building.
- **Each scene has a check in numbers, fixed before it is filmed.** A scene counts as shown only if the cars did
  the thing by that check.
- **The films are kinematic replays** (cars placed where SUMO recorded them) and say so on screen. A physics
  version is a separate phase that has not been started and needs your go-ahead.
- **Training is optional, and it is not what stands between today and these scenes.** If you want a learned
  piece, the plan names one, with a cheap test first that says whether to train at all.
- **Cost of the scenes that exist:** about 3 minutes of SUMO for recorded re-runs, and the renders.

## What a showcase scene is

- **One idea, 20 to 30 seconds.** The same traffic is shown twice, side by side: without the feature and with it.
- **A caption with the numbers that matter** for that idea, taken from the run on screen.
- **A line of context** from the wider results, so a clear example is not mistaken for the average.
- **A label that says what the film is:** a kinematic replay of a SUMO run, or a physics drive.
- **A record:** which row and seed, which driver, the trace it must reproduce, and who watched the frames before
  it was sent.

Rows for scenes are picked because they show the idea clearly. That is fair for a demonstration, and each scene's
notes say that it was picked and what the average is.

## The scenes

| # | Scene | Driver | State today | To do |
|---|---|---|---|---|
| S1 | Synchronized merge with communication | `rule:hivemind-v06` beside `rule:hivemind-v05` | Runs saved | Record and film |
| S2 | Close following, and the lead car braking hard | `rule:hivemind-v04-gap06` and its braking test | Runs saved | Record and film |
| S3 | A human driver near the line: the gap opens | The same gap rules | Rules built; two tests not built | Build the tests, then film |
| S4 | The radio fails: lost messages, and a helper going silent mid-merge | v06 with its fault settings | Tested on one row | Record and film |
| S5 | A cooperative lane change where a lane ends (I-110) | `rule:hivemind-v05` beside expert v12 | Runs saved | Pick the row, record and film |
| S6 | A close-following line opens a gap for a ramp car | Not built | Nothing | Build, check, film |

### S1. Synchronized merge with communication

**What the viewer sees.** A line of ramp cars and a stream of mainline cars, all ours. Each ramp car asks the car
that would be behind it. That car eases back, the ramp car runs up and enters the gap without stopping, and the
next ramp car does the same.

**Candidate rows** (development rows, every car ours):

| | Row 8, Pasadena ramp, seed 7,400,109 | | Row 31, Adams ramp, seed 7,400,112 | |
|---|---|---|---|---|
| | v05 | v06 | v05 | v06 |
| Ramp cars | 3 | 3 | 4 | 4 |
| Merges finished at | 21.0, 23.8, 26.2 s | 4.7, 9.6, 16.9 s | 20.9, 23.1, 25.7, 27.8 s | 6.2, 13.6, 18.4, 23.5 s |
| Speed crossing the line | 0.9, 5.1, 7.4 m/s | 12.9, 11.1, 8.6 m/s | 2.1, 5.7, 8.2, 9.5 m/s | 13.9, 12.5, 9.8, 8.7 m/s |
| Seconds under 2 m/s | 12.3, 6.4, 4.6 | None | 9.7, 0, 0.5, 0 | None |
| Requests agreed and completed | 1 and 0 | 4 and 3 | 1 and 0 | 3 and 3 |
| Ramp cars through a helper's gap | 0 | 3 | 0 | 3 |
| Hardest braking for a request | 1.0 m/s² | 1.8 m/s² | 1.0 m/s² | 1.4 m/s² |
| Seconds on the road, all 16 vehicles | 448.2 | 432.2 | 500.7 | 477.0 |

**The check, fixed now.** On the row filmed, under v06:

1. at least two ramp cars merge through a gap a helper opened;
2. no ramp car drops under 2 m/s;
3. every ramp car crosses its line at 8 m/s or more;
4. no car brakes harder than 2 m/s² for a request;
5. no collision, emergency braking, stop or cut-in;
6. all 16 vehicles together spend less time on the road than under v05 on the same traffic.

Both rows meet all six in their saved runs.

**What the notes must say.**

- **It is a picked row.** Over the 120 development rows v06's later ramp cars merged 3.4 s sooner each. On fresh
  rows the variants that ran gained 0.8 s or nothing.
- **The other cars pay part of it.** On row 8 the three ramp cars finish 45 s sooner in all and the 13 other cars
  29 s later.
- **Both rows fail the benchmark's merge gate under v06,** on its check of the approach speed. That check is
  under review and has been kept (see [hivemind-gate-question-v01.md](hivemind-gate-question-v01.md)).

### S2. Close following, and the lead car braking hard

**What the viewer sees.** A line of our cars closes up to 0.6 s behind each other where the baseline keeps 1.5 s.
Then the first car brakes as hard as it can for 3 s, and the line brakes together without touching.

**From the saved runs** (the five all-ours cruise rows of the development set, plan v01's Phase 2):

| | Steady line | Lead car brakes hard | The same with 30% of status messages lost |
|---|---|---|---|
| Mean headway at the short gap | 0.74 to 0.77 s | 0.77 to 0.78 s | 0.80 to 0.83 s |
| Lowest headway | 0.69 to 0.70 s | 0.70 s | 0.72 to 0.74 s |
| Smallest gap | 18.6 m | 12.6 m | 12.9 m |
| Contact | None | None | None |

**The check, fixed now.**

1. the pairs hold a mean headway of 0.8 s or less for at least 100 car-seconds;
2. no contact when the lead car brakes at up to 4.5 m/s² for 3 s, and the smallest gap stays above 10 m;
3. the same with 30% of status messages lost.

**What the notes must say.**

- **It costs time.** The car ahead drives a little under its target while the car behind closes up. Over plan
  v01's 30 rows our cars finished 139.5 s later in all.
- **Every such row fails today's gate by construction,** since the gate fails any car under 1.5 s.
- **0.4 s was not run.** The safety arithmetic has no room for it.
- **These driver ids sit on driver v04.** That is fine for these rows, whose runs are saved. A later scene that
  mixes close following with merging would put the same rules on v05.

### S3. A human driver near the line

**What the viewer sees.** The same line, with a human driver ahead of it or cutting into it. Behind the human
driver our car opens to 1.5 s, and the line closes up again when the human driver leaves.

- **Built:** the rule itself. Behind a human driver, or with one close behind, the normal 1.5 s is kept.
- **Not built:** the two tests plan v01 named. A human driver braking at 9 m/s² ahead of the line, and a human
  driver cutting into it.
- **The check, to be fixed when the tests are built:** no contact, and the car behind the human driver back at
  1.5 s within a stated time.

### S4. The radio fails

**What the viewer sees.** Two short clips. In the first, messages are lost and late, no request completes, and
the cars drive as they do without the cooperation. In the second, the helper's radio dies while its ramp car is
running up, and the helper keeps holding the gap until the ramp car is in.

- **Tested** in plan v02's Phase 1, on one row:
  - with 30% of messages lost and the rest 0.4 s late, no request was agreed and the cars drove as v05 does,
    within 1 s;
  - with the helper's radio failing 1.5 s into a run-up, the helper held the gap for 0.8 s more and the merge
    times were unchanged.
- **The check, fixed now:** no collision and no emergency braking in either clip; in the second, the ramp car's
  merge time within 0.5 s of the same run without the fault.
- **What the notes must say:** the helper knows its ramp car is still coming because it reads that car's state
  from the simulator. The clip shows that the hold does not depend on the request staying alive. It does not show
  that a real car would know.

### S5. A cooperative lane change where a lane ends

**What the viewer sees.** On I-110 a car's lane ends. It asks up to five cars around it, one makes room beside
it, and it changes lane without slowing to a crawl.

- **State:** this is v05's own behaviour, and its runs are saved. Plan v01 found it one of the two places where a
  request works well.
- **To do first:** pick the row from saved runs by this rule: an I-110 row with every car ours where v05 passes,
  a request completes, and the merging car finishes sooner than under expert v12 on the same traffic. Held-out
  rows are not run again, so the row comes from the development or validation sets.
- **The check:** a request completes; the merging car never drops under 5 m/s; no safety event.

### S6. A close-following line opens a gap for a ramp car

**What the viewer sees.** The picture most people have of cooperative driving. A tight line on the mainline, a
ramp car asking, two cars in the line easing apart, the ramp car slotting in, and the line closing up again.

- **State:** not built. Close following and the merge commitment have never run together.
- **What has to be built:** the gap rules on driver v05, joined to v06's commitment, so that the car behind the
  agreed place opens from 0.6 s to the merging gap and closes again afterwards.
- **Why it may be hard:** at these ramps a car enters at 9 to 14 m/s and the stream drives 21 to 24 m/s. The
  line has to slow near the ramp, or open a long gap. Plan v01 also found that a merging car following by the
  gap rules matched the merge gate's speed band worse.
- **The check, to be fixed before its first run:** no contact; the ramp car crosses at 9 m/s or more; the line is
  back under 0.8 s within a stated time; and all vehicles spend no more time on the road than without the line.

## How a scene gets made

The first video was made this way, and the tools exist.

1. **Record.** `experiments/hivemind_video.py` runs the saved episode once more with positions recorded. It must
   give the saved trace exactly, or it stops. It refuses held-out rows.
2. **Render.** `scripts/render_i110_merge_replay.py`, with Isaac Sim's Python, places every car on the 3D road
   at the pose SUMO recorded, one frame per 0.1 s.
3. **Compose.** The two clips go side by side with their captions and the label "Kinematic replay".
4. **Watch.** I look at frames from each clip and check the cars' positions against the recording before
   anything is sent.

- **The first video's two renders and its composition took about eight minutes,** by the times on its files.
- **Not checked yet:** which 3D road the cruise rows of S2 use. The first video was an Adams ramp row on the LA
  road model.

## Where training comes in

**For the six scenes, it doesn't have to.** They come from rules, and the rules already drive them.

**If you want a learned piece in the portfolio,** plan v01's attempt shows what not to repeat. It gave MAPPO two
yes-or-no choices inside a request. Most different choices changed nothing, and the credit for an episode went to
the wrong choices.

**The piece I would try: when a merge is worth helping, and how wide a gap to open.**

- **Why this one.** Plan v02 found that the outcome really moves with it. Letting every ramp car in cost the
  other cars 3 s for every 4 the ramp cars gained. Helping only a car that could cross at 11 m/s or more, a
  threshold I set by hand, changed that to about 1 s for every 2.5 (2.6 on development rows, 2.4 on fresh ones).
  A learned rule could set it from what the cars can see.
- **One decision a merge.** The helper decides once, and the result is one number: seconds on the road for
  everyone, against the same traffic without help. That is far easier to credit than a choice every 0.1 s.
- **Inside the rules.** The policy picks a gap between "none" and the rules' own; the safety bound and the
  commitment stay as they are, so it cannot do worse than a refusal.

**The steps, each with a stop.**

| Step | What | Cost | Stop if |
|---|---|---|---|
| L0 | Nudge the threshold by hand (9, 11, 13 m/s; a wider and a narrower gap) on about 20 saved all-ours ramp rows | About 180 s of SUMO | The seconds on the road don't move by more than they vary between seeds |
| L1 | Paired trials: each merge run with help and without, on training seeds. Fit "does help pay here" to what the helper can see | About 600 s of SUMO | The fit is no better than the hand threshold on rows held back |
| L2 | MAPPO with a shared actor and a central critic over that one decision, starting from L1's fit | Depends on L1; a stand-in model of the merge for most of the practice, SUMO for the rest | It does not beat L1 |
| L3 | Fresh seeds, the rule fixed first, three training seeds | About 600 s of SUMO | — |

- **On speed.** SUMO gives about one episode in 1.5 s on 16 workers. Plan v01's training phase, 2,592 training
  episodes with their rehearsal and validation, took 4,846 s. The ways to train faster are shorter episodes that
  hold only the merge, and a simple stand-in model for most of the practice. `traffic/hivemind_gaps.py` already
  has one for a line of cars; it has no ramp yet.
- **What the project's own training rules ask for,** and this plan keeps: a scripted baseline first, then
  learning without messages, then with them; the safety shield outside the policy; training, validation and test
  seeds kept apart; and every result reported over seeds.
- **What I expect.** A modest gain, if any. The honest claim would be "a learned rule for when cooperation
  pays", shown beside the hand rule, with the rows where each is better.

## Physics

- **Nothing of this track has been driven with physics.** The main session's physics runs for plan v15 passed no
  row.
- **A physics scene is its own piece of work.** It would be one merge, on one road, with the physics car
  following the recorded speeds, and it needs a plan of its own and your go-ahead before any Isaac physics run.
- **Until then every film is a kinematic replay and says so.**

## Phases and what each needs from you

| Phase | What | Runs | Needs your yes |
|---|---|---|---|
| A | Write each scene's check as code with tests; pick the rows for S5 | None | Yes, with B and C |
| B | Record S1, S2, S4 and S5: about 12 episodes of 11 to 13 s each | About 3 minutes of SUMO in one process, not charged, each reproducing its saved trace | Yes |
| C | Render and compose the clips; watch the frames | Isaac Sim rendering on the GPU, about four minutes a clip by the first video | Yes |
| D | S3: build the two human-driver tests and run them | New rows: about 100 s of SUMO, charged | Yes |
| E | S6: build it, check it on two rows at a time, then run it | Code checks up to 600 s, then about 200 s charged | Yes |
| F | The learned piece, steps L0 to L3 | As in the table above | Yes, step by step |
| G | A physics scene | Its own plan | Yes |

Phases B and C give four scenes. I would stop there and show you the clips before going on.

## What this plan does not promise

- **That S6 can be made to look right at these ramps.** The speed difference may not allow it.
- **That training improves anything.** L0 exists to find that out for about 180 s.
- **That any scene is the average.** Each is a picked row, and its notes say so.
- **Anything with physics.**

## Decisions for you

- **SC-1, which scenes.** Recommended: S1, S2, S4 and S5 first (Phases A to C), then S3, then S6.
- **SC-2, what stands beside each scene.** Recommended: driver v05 for S1 and S2, since it is the same cars
  without the feature, and expert v12 for S5.
- **SC-3, replay or physics.** Recommended: replays now, labelled as such; physics only as its own plan later.
- **SC-4, the learned piece.** Recommended: step L0 only, then decide.
- **SC-5, the films' home.** They stay out of Git. Where they are kept and how the portfolio shows them is yours
  to say.
- **SC-6, a portfolio page.** A single page with the clips' captions, the honest numbers (66 of 80 unseen rows to
  expert v12's 56, and no collision to its four) and what did not work. I can draft it once the first clips
  exist.

## Where the numbers come from

- **S1:** steps `d2-02` (rows 8 and 31 of `hivemind-train` under v05 and v06);
  `documentation/evidence/hivemind-benchmark/d2-02/` and `documentation/evidence/hivemind-phase2/`.
- **S2:** step `p2-05` (`rule:hivemind-v04-gap06`, `-gap06-brake` and `-gap06-brake-loss` on development rows 5,
  19, 33, 47 and 61); "Phase 2 results" in [plan v01](hivemind-mappo-plan-v01.md).
- **S4:** "Phase 1 results: the binding commitment" in [plan v02](hivemind-mappo-plan-v02.md).
- **The learned piece:** "Phase 2 results" and "Phase 3 results" in plan v02, and
  [analysis v01](hivemind-mappo-analysis-v01.md) for MAPPO.
- **The first video:** `documentation/evidence/hivemind-video/video-01.json`.
