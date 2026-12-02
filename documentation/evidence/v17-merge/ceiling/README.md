# Plan v17 Phase B: the ceiling search

**SUMO only:** traffic simulation, not physics.

- **Run by:** the main session on December 2, 2026, on branch `2026-11-17-policy-candidate`.
- **Authorized by:** decision v17-1, "Yes, start A–C". Charged to ledger phase `v17-1`.
- **Not changed:** no gate or recorded verdict (decision v16-16), and no held-out row was run.

**The question** (plan v17, Phase B): for each failing car on the study's failing merge rows, is there a drive that
passes today's checks, with every other car unchanged until the moment the search takes over?

## Result

- **0 of the 13 Phase B rows were found.** No candidate drive passed the option-1 checks on any of them.
- **Plan v17's rule, fixed before the search:** with fewer than 5 found, Phase C isn't built, and the causes go to
  the user as decision v17-3.
- **b-repeat didn't run:** there's no found drive to repeat.
- **What "not found" means:** none of the drives tried passed. It doesn't mean no passing drive exists.
  - The tried drives were also fewer than the plan lists (see "What the search didn't cover").
  - So the lower bound on the study's merge ceiling stays at the expert's own passes. Expert v11 passes 225 of the
    240 study merge rows under option 1 (A2, `../baseline/`), and v12 reproduces v11's runs on all 13 failing rows.

## What ran

| Step | Runs | Episodes | Charged |
|---|---|---|---|
| b-checks | v12 on the 13 rows; the never-branching wrapper on rows 70 and 106; 5 smoke runs; A1's 6 rows (with the log not yet running, see "Corrections"); the v3 parity row | 28 | 35.8 s |
| b-search | 63 candidate runs on the 13 rows; A1's 6 rows again with the log running; parity | 71 | 61.4 s |
| b-fix | the 18 candidate runs on rows 106, 176 and 302 again, after the driver fix; parity | 20 | 22.2 s |
| **Total** | | **119** | **119.4 of the 235 s cap** |

- **Setup:** every step used 16 workers at below-normal priority, on libsumo.
- **Repeat checks:** the canary and the v3 parity row matched in each step.
- **Study time left:** 225.2 s.

**The candidates:**
1. **Go now:** run up at the ceiling.
2. **Track the speed:** track the environment's merge speed (the target the speed check uses).
3. **Plan's gap:** runway launch into the gap plan's gap.
4. **Next gap:** the same into the next gap.
5. **Gap before:** the same into the gap before.
7. **Send a gap:** 8-of-16 rows only.

At I-110, candidates 3 to 5 pace the car to the 1st, 2nd or 3rd gap behind the car alongside instead.

**Candidate 6 (SUMO drives the car) wasn't built.** The environment commands every controlled car's acceleration at
every step (SUMO speed mode 96). Handing a car back to SUMO needs an environment change, and the plan drops the
candidate in that case.

## Checks

- **v12 matches the base:** expert v12 reproduces study-01's expert v11 trace hash on all 13 rows, so v11's runs are
  the base.
- **The wrapper is neutral:** the wrapper that never branches reproduces v12's trace on rows 70 and 106.
- **A1, the braking log:** with the log running (b-search), expert v11 reproduces study-01's trace and report on all
  6 rows. The log names the braking car on rows 70 and 84 (`main_2`).
- **Unit tests:** `tests/test_v17_profiles.py` and `tests/test_v17_braking_log.py`, 436 passed.
- **Same grading:** every run is graded by the benchmark's option-1 pipeline (`grade_records` with
  `added_rule=True, wide=True`).

## Row by row

- **Road names:** I-110 is the lane drop. "Pasadena 8/16" is the Pasadena ramp case with 8 of 16 cars ours;
  "Pasadena 1/16" is the focused case with 1 of 16 ours.
- **Nearest miss:** the candidates that failed the fewest checks.
- **Speed match:** the subject's share of time within the speed band; 0.9 is needed.

| Row | Road | Subject | Nearest miss | What failed |
|---|---|---|---|---|
| 70 | I-110 | agent_0 | 2, 4, 5 | Only the braking check: `main_2`, a SUMO car 61–119 m ahead in the side lane, at −3.58 m/s². Speed match 1.0. |
| 84 | I-110 | agent_0 | 2–5 | Only the braking check: `main_2`, 75–108 m behind, braking to −4.5 m/s² with 73–127 m to its own leader (one of ours). Speed match 1.0. |
| 106 | Pasadena 8/16 | agent_0 | 2–4 | SUMO's `main_9` brakes at emergency level (9 m/s²) at 4.4–4.5 s. |
| 112 | I-110 | agent_4 | 3 | Too slow after the lane change: speed match 0.874 (0.406–0.571 on the others). The following bound behind the car ahead is the lowest term on 178 of 188 decisions. |
| 176 | Pasadena 8/16 | agent_0 | 1, 5 | Too slow before the line on every candidate: 0.869–0.875. On candidate 1 the following terms are the lowest on all 76 decisions. |
| 220 | Pasadena 1/16 | agent_0 | 1, 3–5 | The subject's minimum headway is 1.1–1.4 s, under the 1.5 s needed. |
| 266 | I-110 | agent_0 | 3 | Only the braking check: `ramp_0`, a SUMO car 20–36 m ahead in the lane that ends, at −4.5 m/s², with no car ahead of it within 200 m. Speed match 0.975. |
| 276 | Pasadena 1/16 | agent_0 | 2 | Headway 1.4 s. Candidates 1 and 3–5: SUMO's `main_11` brakes at emergency level at 5.9–6.1 s. |
| 294 | I-110 | agent_4 | 2, 4, 5 | Only the braking check: `main_2`, 44–62 m behind, braking to −4.5 m/s² with 63–85 m to its own leader; once also `ramp_2`, 37 m behind. Speed match 1.0. |
| 302 | Pasadena 8/16 | agent_0 | all | The subject passes. Our next car on the same ramp, agent_4, then misses its speed check: 0.878–0.885. |
| 304 | Pasadena 1/16 | agent_0 | all | SUMO's `main_10` brakes at emergency level at 3.2–3.5 s. |
| 392 | I-110 | agent_0 | 2, 5 | Only the braking check: `ramp_0`, 108 m ahead in the lane that ends (no car ahead of it within 200 m), at −4.5 m/s², and `main_3`, 111 m ahead, at −3.01 m/s². Speed match 1.0. |
| 406 | I-110 | agent_0 | all | Only the braking check: `main_10`, alongside in the side lane during our lane change, at −3.08 m/s². Speed match 1.0. The row is degenerate (see "What the search didn't cover"). |

Every candidate's reasons are in `reports/b-fix-report.json`, under `rows`. b-fix's report merges all three steps:
a later step's run of a row replaces the earlier one.

## The causes, for decision v17-3

1. **I-110 fails on the nearby-braking check alone, on 6 of its 7 rows (70, 84, 266, 294, 392, 406).**
   - On each, at least one candidate passes every other check, with a speed match of 0.975 to 1.0.
   - What fails is the gate's nearby-braking sample: some car near ours braked harder than −3 m/s².
   - **Who brakes:** always a SUMO car. On five rows it is 20 to 119 m from ours. On row 406 it is alongside while ours
     changes lanes.
   - **How the sample is taken:** it is the hardest braking of any car in the context's neighbour slots (front and
     rear, in our lane and each side lane), with no distance filter (`environments/highway_flow_rl_v04_env.py`,
     lines 94–95). In these runs the slots reached cars 119 m away.
   - **Verified:** the braking cars, their positions, distances and braking, and their leaders (A1's log,
     `braking-subject.jsonl`).
   - **Not verified: why those cars brake.**
     - `ramp_0` (rows 266 and 392) is in the lane that ends, ahead of ours, with no car ahead of it within 200 m. It
       may be slowing for its own lane's end.
     - `main_2` (rows 84 and 294) is, on some samples, the rear car of the gap ours moves into. It brakes to −4.5 m/s²
       with 63 to 127 m to its own leader. It may be SUMO's lane-change model slowing it to let ours in.
     - Neither has been checked against SUMO's code or settings.
2. **At yield entries, SUMO's emergency braking blocks going early (rows 106, 276, 304).**
   - Without v3's gap test, the subject's entry makes a SUMO main-road car brake at 9 m/s². This happens 2.8 to 6.1 s
     after the branch.
   - The gate fails any SUMO emergency braking. v12 waits instead, and is too slow. That is why these rows failed in
     the first place.
   - **Known from v7's `_junction` notes, not re-checked here:** SUMO's main-road cars ignore a car on the minor road
     until it crosses its stop line, then brake for it.
3. **The car ahead sets the speed (rows 112, 176).**
   - On row 176, every candidate is too slow before the line.
   - On row 112, every candidate is too slow after the lane change.
   - On both, the binding terms are the following terms behind the car ahead, not our car's own acceleration.
4. **Headway after the merge is under 1.5 s (rows 220 and 276).** The subject's minimum headway is 1.1 to 1.4 s.
5. **The fix moves to our next car (row 302).**
   - Every candidate gets the subject through.
   - Then agent_4, behind it on the same ramp, misses its speed check. On candidate 1 it moves at 2.7 m/s from about
     6 to 13 s, while its junction decision waits for SUMO cars `main_4` and `main_1`.
   - A one-car search can't fix this row. It needs a joint drive.

**Also seen on I-110: comfort.**
- Some candidates fail peak jerk (9 to 42 m/s³) or interventions (over 5%):
  - candidate 1 on rows 70, 84, 294 and 392;
  - candidates 3 and 4 on row 392, and candidate 3 on row 70;
  - candidates 1, 2, 4 and 5 on row 266.
- This isn't what decides any row: each row has a candidate without it.

## Candidate 7, send a gap

- **Where it ran:** rows 106, 176 and 302, the three 8-of-16 rows. The branch time was 0.1 s on all three, so the
  helper started at the first decision, not 5 s before it as the plan says.
- **The helper never eased.** At the first decision, the gap ahead of it was already 3 s or more (3.32 s on row
  106), or no car was ahead of it (rows 176 and 302). So its easing ended at once.
  - So candidate 7 only tested launching into the gap ahead of our nearest car upstream. It never opened a gap.
- **Time against v12's run of the row** (positive is lost; "others" is the other 14 cars together):

| Row | Result | Subject | Helper | Others |
|---|---|---|---|---|
| 106 | collision | −4.2 s | agent_6, −0.4 s | +2.8 s (1 car slower) |
| 176 | too slow before the line | +0.3 s | agent_4, 0.0 s | +1.7 s (3 cars slower) |
| 302 | agent_4 at 0.885 | −8.6 s | agent_3, +2.5 s | −7.5 s (1 car slower) |

**Row 106's collision, after the fix.** The details below are from the run's trace and SUMO's warnings
(`row-106-c7.jsonl`).
- **Before the line:**
  - The subject aimed to cross 1 s after the car ahead of the helper's gap passed.
  - Its stop line was 28 m away at the branch time.
  - It braked to 0.8 m/s by 4.5 s.
  - It crossed its line at 3.3 to 4.0 m/s between 7.0 and 7.5 s.
- **Into the lane:**
  - It reached the helper's lane at about 9.9 s, at 5.4 m/s, behind the helper.
  - There it was about 3 m ahead of agent_1 in agent_1's projection, with agent_1 at 26.1 m/s.
- **The crash:**
  - agent_1 braked. Its requested braking reached −4.5 m/s² at 11.4 s and stayed there.
  - SUMO logged agent_1 hitting agent_0 at 13.30 s (lane `sb2_0`, gap −0.19 m).
  - Then agent_1's emergency braking at 9 m/s² at 13.50 s.
- **Not verified:** why agent_1 counted the subject as a leader only once it was in its lane. v3's projections for a
  car past its stop line weren't re-read.
- Candidate 7 on row 106 also collided in b-search, before the fix.

## What the search didn't cover

- **I-110's later gaps:** candidates 4 and 5 found no 2nd or 3rd gap behind the car alongside on rows 70, 84, 112,
  266 and 294. On row 84 candidate 3 found none either, and on row 392 candidate 5 found none.
  - The target lane had too few cars at the branch time.
  - There those candidates tracked the environment's merge speed like candidate 2, with the same result.
- **Row 406 is degenerate:** v12's lane change had already begun at the branch time. So each candidate made one
  decision, and the row's result is v12's lane change.
- **Candidate 6** wasn't built, and **candidate 7's helper** never eased (both above).
- So "not found" here covers fewer distinct drives than the plan lists.

## Corrections

1. **The braking log was first put in the wrong file.**
   - I put it in `environments/highway_merge_v15_env.py`, which the pool doesn't build. The pool builds the v14 chain,
     whose sample is taken in `environments/highway_flow_rl_v04_env.py`, as the plan said.
   - So in b-checks the log never ran, and A1's parity there showed nothing about it.
   - Commit `0df8210`'s message says the check runs in the v15 file. That is wrong.
   - Commit `75d0165` moved the log to `traffic/v17_braking_log.py`, called from the v04 environment, and put the v15
     file back. b-search then re-ran A1 with the log running.
2. **In b-search, our other cars ignored the subject.**
   - v12 leaves a merging car of ours out of other cars' leaders while its junction decision says it is yielding. My
     driver didn't tell our other cars that the subject had stopped yielding.
   - This mattered only on the three 8-of-16 rows, the only Phase B rows with other cars of ours at the subject's
     junction. There b-search's runs had our cars ignore it: a collision on row 106's candidate 7, and agent_4
     following at 1.05 s on row 302.
   - Commit `9342b76` fixed it (`projections` in `experiments/v17_branch.py`). b-fix re-ran those 18 runs, which
     replace b-search's; b-search's runs stay in its folder and report.
3. **The report's `best` field orders candidates differently from the "Nearest miss" column above.**
   - It ranks a run whose subject merge-quality sample passed above one whose sample failed, even if the first fails
     more checks.
   - On rows 84 and 392 it names candidates 1 and 4. They fail 3 or more checks, against 1 for the nearest misses
     listed above.

## What decision v17-3 could cover

The plan's options are below. Each would be scored as a separate variant and never mixed with today's scores.
- **(a) Faster ramp acceleration (3 m/s²) together with a wider lane-change check.**
  - No row here was bound by our car's own acceleration.
  - On rows 112 and 176 the car ahead binds.
  - Row 106's candidate 7 had too short a runway for a timed fast crossing.
- **(b) A background driver that doesn't over-brake on cut-ins, or SUMO's zipper merging.**
  - This addresses causes 1 and 2: SUMO cars' braking on 6 I-110 rows and their emergency braking on 3 yield rows.
  - Cause 1's mechanism isn't verified (above).

Two other choices aren't in the plan's list:
- **The braking check's reach (cause 1) is a gate question.** Decision v16-16 kept the gate, so any change would be
  a new measure.
- **Stopping the merge track here,** with v12 as the expert.

## Files

**Evidence (this folder):**
- `collect.py` rebuilds everything below from `outputs/highway-merge-v17/ceiling/` (not in Git):
  - `reports/`: each step's report;
  - `snapshots/row-<n>.json`: every car within 300 m at the branch time;
  - `braking-subject.jsonl`: A1's log lines for each search run's subject;
  - `row-106-c7.jsonl`: the trace excerpt and SUMO's warnings.

**Code:**
- `experiments/v17_branch.py` and `experiments/v17_ceiling.py`;
- `traffic/v17_profiles.py` and `traffic/v17_braking_log.py`;
- `environments/highway_flow_rl_v04_env.py`: the log hook only;
- `experiments/v16_pool.py`: the `branch:v12/` driver ids;
- `configs/evaluation/slim/v17-ceiling-*.json`.
