# Hive-mind cars: what the four phases showed, and what to improve (analysis v01)

Written by Claude (the "hivemind mappo solver" session) on November 30, 2026, on branch
`2026-11-29-hivemind-mappo`. It closes [hive-mind MAPPO plan v01](hivemind-mappo-plan-v01.md).

**Asked:** "continue working through the phases without needing my approval. stop when you get to the end of
the planned phases. then make a new analysis of performance, things to be improved, etc."

**What everything below is:** SUMO only. Nothing has been driven with physics. "Our cars" are the cars the policy
drives; "human drivers" are SUMO's own background cars. Gates are under option-1 grading, the grading plan v16's
held-out-7 was reported with, unless a line says otherwise. Every comparison is with expert v12 on the same road,
traffic and seed.

## The short version

- **The result is a rule driver, not a learned one.** `rule:hivemind-v05` is expert v12 plus two things: a car of
  ours may ask the cars around it for room ("a call"), and the car behind a merge that has been committed to
  keeps to its speed and follows the merging car through the junction.
- **On fresh rows it beats expert v12.** On this track's held-out set, run once, it passes 66 of 80 rows where
  v12 passes 56, and it records no collision where v12 records 4.
- **Most of the safety gain needs no message at all.** v12's collisions come from one gap in its rules: a
  mainline car of ours does not treat a ramp car of ours inside the junction as a car ahead. The second rule
  above closes it.
- **The calls are what make merges sooner.** On the held-out rows without a safety event under any driver, 146
  merging cars finish 321 s sooner in all with calls, and 63 s sooner without them.
- **MAPPO changed nothing.** Three seeds and 2,592 training episodes later, every trained policy still makes the
  rules' choice at every decision point.
- **A flaw reached the validation rows before it was found.** The driver I had called finished after Phase 2
  (v04) stopped cars on an open road in one piece of traffic that none of Phase 2's 160 rows contained.
- **Close following at 0.6 s** holds steady and passed 28 hard-braking tests without contact, but it costs time
  and rows. It is off by default.

## What was built

| Piece | Where | State |
|---|---|---|
| The call: ask, offers, confirm, do, done, with timeouts and a priority rule | `traffic/hivemind_call.py`, `hivemind_channel.py`, `hivemind_group.py` | In use |
| Opening a gap for a car that has not arrived yet (the "ghost") | `traffic/hivemind_ghost.py` | In use |
| The cooperative driver, v01 to v05 | `traffic/hivemind_driver.py` | v05 is current |
| The gap table and its safety bound (close following) | `traffic/hivemind_gaps.py`, `environments/hivemind_env.py` | Built, off by default |
| The following gate for short gaps | `traffic/hivemind_follow_gate.py` | Built |
| The learned call policy and its trainer | `traffic/hivemind_policy.py`, `experiments/hivemind_train.py`, `hivemind_offline.py` | Built; changed nothing |
| The charged benchmark runner | `experiments/hivemind_benchmark.py` | In use |
| Row sets with their own seeds | `traffic/hivemind_scenarios.py` | 90 + 240 + 60 + 100 rows |

162 tests of this track pass. Nothing of the main session's or Codex's was edited.

## Performance

### Gates passed

| Rows | How many | Expert v12 | v04 | v05 | v05, no calls |
|---|---|---|---|---|---|
| Development rows | 70 | 66 | 67 | not run on all | not run |
| This track's first rows, no faults | 50 | 46 | 45 | not run on all | not run |
| The same with radio faults | 40 | 36 | 33 | not run | not run |
| Phase 2's comparison rows (a subset of the three above) | 49 | 42 | 42 | 41 | not run |
| Validation rows (new seeds) | 60 | 52 | 46 | 51 | 53 |
| Held-out rows (new seeds, run once) | 80 | 56 | not run | **66** | 60 |

- v05 was built after the validation rows, so it has only run on the last three lines.
- The development rows and the first rows are the ones the driver was shaped on. The validation rows were used
  twice (to find v04's flaw and to check the fix). Only the held-out line is a fresh number.

### Safety events

| Rows | Expert v12 | v04 | v05 | v05, no calls |
|---|---|---|---|---|
| Phase 2's 49 comparison rows | 2 cut-ins | none | none | not run |
| Validation, 60 rows | 1 emergency braking, 1 stop, 1 cut-in | 3 emergency braking, 25 stops, 2 cut-ins | 1 emergency braking, 2 stops, 2 cut-ins | 1 emergency braking, 1 stop, 1 cut-in |
| Held-out, 80 rows | **4 collisions**, 5 emergency braking, 3 cut-ins | not run | 4 cut-ins | 3 cut-ins |

- **v12's four collisions are one piece of traffic**: the Adams ramp at one seed, at all four shares of our cars.
  Our ramp car is inside the junction at 16 m/s, and a mainline car of ours reaches it at 26.8 m/s with no car
  ahead in its own view.
- **v04's stops are one piece of traffic too**: the Adams ramp at another seed, at three shares.
- Two earlier versions of the driver (v02 and v03) each recorded one collision in Phase 2. Their ids are removed.

### Movement, against expert v12

| Rows | Driver | Merges finished | Time below 5 m/s | Last decisions |
|---|---|---|---|---|
| Held-out, the 75 rows with no safety event under any driver | v05 | 321.0 s sooner (146 cars) | 146.8 s less | 71.8 s sooner |
| The same | v05, no calls | 63.2 s sooner | 57.4 s less | 36.0 s sooner |
| Validation, 60 rows | v05 | 218.6 s sooner (115 cars) | 61.4 s less | 49.0 s sooner |
| The same | v05, no calls | 8.3 s later | 20.4 s more | 14.8 s later |

All totals over the rows named. On the held-out rows the calls cost their helpers 56.0 s in all (224 asks, 61
confirmed, 29 done), and the hardest braking by a helper was 1.6 m/s².

## What worked

1. **Holding the car behind a committed merge.** It asks nobody for anything. It is the difference between v12's
   4 collisions and none on the held-out rows, and it gains 5 rows there and loses 1 on its own.
2. **Calls, where a helper is far enough back.** At the I-110 lane end and at the Adams ramp, a ramp car that
   asks gets in without crawling. The video's row is typical of the good case: the ramp car merges at 9.7 s
   instead of 24.0 s, and the car that let it in loses 0.4 s.
3. **Failing safe on a bad radio.** With 30% of messages lost and 300 ms of delay no call completes, and the
   driving is expert v12's exactly. A helper that goes silent ends the call.
4. **Measuring it the same way every time.** The same rows and seeds for every driver, four gradings, and movement
   reported beside the gates. They disagreed often enough that either alone would have misled.
5. **Fresh rows.** Both v04's flaw and v12's collisions were invisible on every row the drivers had been shaped
   on.

## What didn't work

### MAPPO over the choices inside a call

Two choices were handed to a shared policy: when a car asks, and when a car agrees to help. It was fitted to the
rules first, then trained with PPO, a central critic and a fading pull toward the rules, at three seeds.

- **Result:** nothing changed. Each seed's policy still makes the rules' choice at all 1,307 decision points of
  the rule driver's training rows, and drives exactly as the rule driver on all 60 validation rows.
- **Why, from the training data:**
  - **Most different choices change nothing.** In 712 episodes with exactly one choice against the rules, the
    outcome differed from the rule driver's in 178.
  - **Credit went to the wrong choices.** Nearly three quarters of the differing choices sat in episodes with
    two or more of them, each was credited with the whole episode, and those episodes went worse than the rules
    on average.
  - **What a car can see doesn't say which difference pays.** A model fitted offline to all 2,592 episodes barely
    beat predicting no effect on the training rows held back.
  - **The lever was small.** Two yes-or-no choices cannot fix the commonest failure: at the yield ramps every
    one of 179 declines in Phase 2 was "too late", which is about when the call is made, not whether.
- **Three faults of mine cost time before the long run**, each found by a check and not by the run: the first
  imitation said yes to everything; the fitted network could not be moved; and the usual advantage blamed
  rule-following choices for someone else's.
- **Cost:** 4,846 s of the 6,500 s cap. The decision guard, not the time, set the size (27 iterations).

### The same data, read as a trial

Each training episode with one differing choice is a clean trial of that one difference. By the training score
(seconds; a failed gate counts 10 s):

| The one difference | Road | Trials | Mean result | Gates gained | Gates lost |
|---|---|---|---|---|---|
| A helper declines at a yield line | Pasadena | 55 | +1.36 s | 13 | 3 |
| A helper declines at a yield line | Adams | 50 | -0.78 s | 5 | 6 |
| A helper declines beside a lane change | I-110 | 113 | +0.56 s | 7 | 0 |
| A car holds its early ask before the lane end | I-110 | 44 | +0.82 s | 10 | 4 |

- Above 0 means the rules' choice was the worse one.
- **Two cautions.** These trials ran on v04, before its flaw was found, and have not been repeated on v05. And
  the Pasadena and I-110 results rest on the gate's weight: the calls there save trip time or crawling, and lose
  the gate more often.
- The held-out rows point the other way on I-110 with all 16 cars ours: v05 passes 6 of 8 there and its no-calls
  variant 3. Eight rows a scenario is too few to settle it.

### The driver's own history

- **v02** let a ramp car set off on its helper's promise. The helper withdrew, and they collided.
- **v03** let the helper speed up again once the ramp car had crossed its stop line. They collided.
- **v04** made the car behind a committed merge follow the merging car wherever it was. A ramp car that had
  committed while queued behind a human driver was then followed while standing still, and mainline cars stopped
  on an open road.
- **The common cause:** "committed" in v12's plan means "its gap test passed", not "it is entering now". Each
  version trusted it a little too far. v05 follows the merging car only once it is inside the junction.

### Close following

- At 0.6 s the pairs hold a mean headway of 0.75 s without surging, and 28 hard-braking tests ended without
  contact (smallest gap 12.6 m), half of them with 30% of status messages lost.
- It costs the car ahead time, because two cars at the same speed limit only close a gap if the one ahead slows.
- Every row fails today's gate by construction (today's gate fails any car under 1.5 s). Under the gate proposed
  for short gaps, 21 of 30 rows pass where v12 passes 27. A merging car that follows by the gap table matches the
  merge gate's speed band worse.
- 0.4 s was not run: the safety bound's edge is 2.5 m plus 0.4 s of travel, which is the 0.4 s gap itself.

## Things to improve, in the order I'd do them

1. **Give way to a committed ramp car that is moving and first in its queue.** v04 did this by accident and it was
   worth a lot: on Phase 2's 49 comparison rows its merging cars finished 184 s sooner than v12's, against v05's
   148 s, and it gained development row 8 with no call at all. It failed only for a ramp car standing in a queue.
   Expert v11 to v13 already use a speed test of this kind (a converging car counts only at 3 m/s or more).
2. **Ask earlier at the yield ramps, or ask the next car back.** Every decline there was "too late": the one car
   asked is already too close to open the gap at 1 m/s². The asker waits until it is first at the line.
3. **Carry the junction rule into the main driver.** v12's collisions on the held-out rows are the main session's
   to fix (decision H-10). I've described it in the coordination file.
4. **Decide what a call may cost the merge gate.** Calls make merges sooner and sometimes fail the gate, mostly on
   its speed band and its neighbour-braking check. Whether an earlier merge that a background car brakes for is
   better or worse is a judgement about the gate, and it is yours.
5. **Look before asking when a human driver is beside the merge.** Phase 2's four lost rows are one such case
   counted four times.
6. **A second learning attempt, only after 1 and 2.** What I'd change:
   - learn *when* to ask and *how early* (a timing), not only whether;
   - count credit one difference at a time: fewer random differences an episode, or the additive model used
     offline here;
   - repeat the single-difference trials on v05 first, as a cheap test of whether there is anything to learn.
7. **Close following, if you want it:** only on free cruise, never for a car whose merge is pending, and with the
   two scripted tests still missing (a human driver braking at 9 m/s² ahead of a line, and a cut-in).
8. **A physics check.** One LA merge row under v05 with the physics car, as plan v15 did for v3.
9. **Slower, less exact human drivers** (decision H-5's second set of rows). SUMO's drivers react every 0.1 s and
   never err, which flatters any rule that leans on their reactions.
10. **My own process.** Validate on new seeds before calling a driver finished. Phase 2 declared v04 clean on 160
    rows it had been shaped on.

## What this analysis cannot tell you

- **Whether any of it holds with physics.** It is all SUMO.
- **How it does on plan v16's benchmark.** The held-out rows are this track's scenarios, with 4 to 16 of 16 cars
  ours. On plan v16's own rows v12 passed 189 of 210; v05 has not been run on a held-out set of plan v16's.
- **How sure the scenario-level differences are.** There are 5 to 8 rows a scenario.
- **Whether learning could help with a bigger lever.** Only two yes-or-no choices were tried.

## Cost

| Phase | Charged | Cap | What it bought |
|---|---|---|---|
| 0 and 1 | 0 s | none | Counting the room; building the pieces |
| 2 | 858.6 s | 1,300 s (approved) | Six steps: the rule driver v02 to v05 against v12 |
| 3 | 4,846.2 s | 6,500 s (the plan's) | Teaching, a rehearsal, training at 3 seeds, validation |
| 4 | 361.8 s | 600 s (the plan's) | The held-out rows, once |
| All | 6,066.6 s | | |

- **One step failed and was still charged:** p2-01, 169.3 s. Its 155 finished episodes were recovered from disk.
- **Not charged:** 17 two-row plumbing checks (about 733 s of clock in all, Phase 1's five included) and two
  re-runs with recording on for the video (23.7 s). None is reported as a result.
- Plan v16's own study time was not touched: 344.6 s is left there.

## The video

`outputs/hivemind-mappo/video-01/hivemind-call-adams-v12-vs-v05-kinematic-replay.mp4` (27 s, not in Git).

- **It is a kinematic replay, not a physics drive.** Two SUMO episodes of the same row, side by side, each car
  placed on the 3D road where SUMO recorded it.
- Left, expert v12: the ramp car waits at the line while the orange car drives past, and merges at 24.0 s.
- Right, v05: the ramp car asks, the orange car falls back 7.3 m and stays behind it, and it merges at 9.7 s.
- I looked at frames from both replays and from the composite before sending it, and checked the cars' positions
  against the recordings. The first pair of renders hid the helping car behind the camera and was redone.

## Decisions for you

- **H-9, which driver to carry forward.** Recommended: v05 with calls. Over the validation and held-out rows
  together (140) it passes 117, the no-calls variant 113 and v12 108.
- **H-10, expert v12's junction collision.** Recommended: give expert v13 the rule v05 uses. It is the main
  session's file.
- **H-11, what to try next.** Recommended: items 1 and 2 above, then the trials on v05, then decide on learning.
- **H-12, a physics check** of v05 on one LA merge row.
- **H-13, merging this branch.** It is pushed and not merged. Merging to `main` needs your yes.

## Where the evidence is

- Each step's rows and report: `documentation/evidence/hivemind-benchmark/p2-01` to `p2-06`, `p3-01`, `p3-04`,
  `p4-01`.
- Training: `documentation/evidence/hivemind-train/` (the imitation step, the rehearsal, the training log, the
  single-difference trials, the offline policy).
- The video's record: `documentation/evidence/hivemind-video/video-01.json`.
- Earlier phases: `documentation/evidence/hivemind-phase0/` and `hivemind-phase1/`.
