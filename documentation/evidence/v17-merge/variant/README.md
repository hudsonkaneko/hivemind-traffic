# Decision v17-3: the traffic variant

**SUMO only:** traffic simulation, not physics.

- **Run by:** the main session on December 2, 2026, on branch `2026-11-17-policy-candidate`.
- **Authorized by:** decision v17-3, "Test traffic variant".
  - Charged to ledger phase `v17-3`: 72.3 s of its 120 s cap, over 86 episodes.
  - Study time left: 152.9 s.
- **Not changed:**
  - no gate or recorded verdict (decision v16-16), and no held-out row was run;
  - the recorded background stays IDM.
  - The variant is scored apart, and nothing from it is adopted.

**The question** (plan v17, decision v17-3): if SUMO's background cars don't over-brake when a car cuts in, do the
failing study merge rows of causes 1 and 2 pass?

**The variant, `eidm-cah`:**
- **What it is:** SUMO's EIDM with driver errors, reaction time, the jerk limit and drive-off shaping switched off.
  - What's left is Treiber and Kesting's ACC model: the Improved IDM plus the constant-acceleration heuristic,
    with coolness 0.99.
  - Each background driver type keeps its own settings. Our cars are unchanged.
- **Design and test-road check:** in plan v17's
  [Decision v17-3](../../../highway-merge-training-plan-v17.md#decision-v17-3-the-traffic-variant-december-2-2026)
  section, with the test-road data in `cut-in-check.json`.

## Result

- **By the rule fixed before the run: 7 of the 9 rows found** (70, 84, 106, 294, 304, 392, 406).
  - The rule reads this as: the IDM background's over-braking on cut-ins explains most of causes 1 and 2.
- **Rows 266 and 276 still fail.**
- **The rule counts more than the mechanism shows.** A row counts as found when any run of it passes under the
  variant. But the variant changes more than the braking: on some rows, the merge happens many seconds earlier or
  later.
  - **4 rows: the same moment (70, 84, 106, 304).**
    - A passing run merges 0.0 to 2.0 s from the same driver's IDM run.
    - What changed is the check that failed: the nearby car's braking (70, 84), or SUMO's emergency braking at the
      yield entry (106, 304).
    - On these rows, IDM's braking response is what failed the row.
  - **3 rows: a different moment (294, 392, 406).**
    - Every passing run merges 3.4 to 21.6 s from its IDM time.
    - The traffic around our car is different, so the pass can't be credited to the braking alone.
- **The variant isn't a neutral fix:**
  - It also passes 2 rows that fail for other reasons (176 and 302). On each, the merge moves 8.6 to 10.6 s.
  - 1 of the 25 sampled rows that pass today fails under it (347).
- **Nothing is adopted.** The recorded results, the gate and the expert stay as they are. What follows is decision
  v17-7.

## What ran

| Part | Runs | Episodes |
|---|---|---|
| Expert v12 | the 13 Phase B rows | 13 |
| Phase B's candidates | 1–5 on the 9 rows of causes 1 and 2, and 7 on row 106 | 46 |
| Expert v11 | 25 LA merge rows that pass today, 5 per case, drawn with seed 20261202 | 25 |
| Parity | expert v3 on development row 52, on the recorded IDM background | 1 |
| Canary | row 70, v12, run again on another worker | 1 |
| **Total** | | **86, 72.3 s charged** |

- **Setup:** 16 workers at below-normal priority, on libsumo.
- **Grading:** every run is graded by option 1, as recorded runs are.

## Checks

- **Repeat check:** the canary matched.
- **Parity:** expert v3's parity row ran on the recorded IDM background and matched its recorded trace and report.
- **The variant ran where it should:**
  - Every variant run's routes file has EIDM, with all of the variant's settings, in each of the three background
    profiles.
  - Ours stayed Krauss.
  - The parity row's routes file has IDM.
- **The numbers here match the grade:** `collect.py` rebuilds each car's graded window. It raises an error if a
  car's pass or fail differs from the option-1 grade's. It checked 174 windows.
- **v12's braking under IDM:** b-checks ran before the braking log existed.
  - On A1's rows (70, 84, 106, 176, 220, 276), the log comes from v11's b-search run instead.
  - That run has v12's trace hash, which `collect.py` checks.
- **Test road:** `cut-in-check.json`, as plan v17 reports it.

## Row by row

- **The window:** the gate grades a window from 8 s before the merge completes up to the stable-merge decision.
  - Nearby braking counts only inside it.
  - A1's braking log covers the whole run, so a car can brake below −3 m/s² in the log and the row can still pass.
- **Speed match:** the subject's share of the window within the speed band; 0.9 is needed.
- **Merge moved:** when the subject's merge completes under the variant, minus under IDM, for the same driver.
- **Distances:** from our car to the braking car.

| Row | Road | Cause | Under IDM | Under the variant | Merge moved |
|---|---|---|---|---|---|
| 70 | I-110 | 1 | v12 fails only nearby braking. `main_2`, 61–120 m ahead in the side lane, brakes at −3.58 m/s² (2 samples). | **Found by v12** (and candidate 2). The hardest nearby braking is −0.17 m/s². | −2.0 s |
| 84 | I-110 | 1 | v12 and candidates 2–5 fail only nearby braking. `main_2`, 97–100 m behind and the rear car of the gap, brakes at −4.5 m/s² (4 samples), with 120–127 m to its own leader. | **Found by v12** (and candidates 2–5). The hardest nearby braking is −1.13 m/s². | 0.0 s |
| 106 | Pasadena 8/16 | 2 | Candidate 2 passes its own checks, but SUMO's `main_9` brakes at emergency level at 4.4 s. v12 is too slow (0.795). | **Found by candidate 2.** No emergency braking. The hardest nearby braking is −2.94 m/s², 0.06 inside the line. Candidates 3 and 4 still make `main_9` brake at emergency level, and 1 and 5 make `main_12` do so. | +0.1 s |
| 112 | I-110 | 3 | v12 is too slow (0.571). | Still too slow, after the line (0.775). | −7.4 s |
| 176 | Pasadena 8/16 | 3 | v12 is too slow (0.87). | **Passes with v12** (0.95). Not a target row. | +10.6 s |
| 220 | Pasadena 1/16 | 4 | v12 is too slow (0.832). | Still too slow, before the line (0.658). | −2.0 s |
| 266 | I-110 | 1 | Candidates 1–5: `ramp_0`, 20–36 m ahead in the lane that ends, brakes at −4.5 m/s². v12 fails the same check, and its peak jerk is 29 m/s³. | **Not found.** Every run merges 11.1–14.0 s later. `main_2` brakes at −3.63 m/s² (18 samples), 0–25 m from ours in the side lane, and ours is too fast after the line (0.697–0.78). | +11.1 s |
| 276 | Pasadena 1/16 | 2 and 4 | Candidate 2 passes its own checks, but our car's headway is 1.4 s. On candidates 1 and 3–5, SUMO's `main_11` brakes at emergency level at 5.9–6.1 s. v12 is too slow (0.756). | **Not found.** No emergency braking in any run, and candidate 2's headway passes. But on candidate 2, `main_7` brakes once at −3.58 m/s², 10 m behind in the side lane. Candidates 1 and 3–5 are too slow after the line (0.333–0.335), and v12 before it (0.73). | candidate 2: −1.1 s |
| 294 | I-110 | 1 | v12 and candidates 2, 4 and 5 fail only nearby braking. `main_2`, 60–61 m behind and the rear car of the gap, brakes at −4.5 m/s² (2 samples). Candidate 1 stops for 5.8 s. | **Found by candidate 1.** No stop, and the hardest nearby braking is −2.8 m/s². v12 and candidates 2, 4 and 5 now fail on speed, too slow after the line (0.438). | candidate 1: −3.4 s |
| 302 | Pasadena 8/16 | 5 | v12's subject is too slow (0.823). | **Passes with v12** (0.919), and agent_4 behind it passes too. Not a target row. | +8.6 s |
| 304 | Pasadena 1/16 | 2 | Candidates 1–5 pass their own checks, but SUMO's `main_10` brakes at emergency level at 3.2–3.5 s. v12 is too slow (0.885). | **Found by v12** (0.976), with its merge 4.7 s later. Candidates 1 and 3–5 pass at the same moment as under IDM: no emergency braking, and the hardest nearby braking is −2.92 m/s², 0.08 inside the line. On candidate 2, `main_10` brakes at −3.47 m/s² behind ours. | v12: +4.7 s; candidates 1, 3–5: 0.0 s |
| 392 | I-110 | 1 | v12 and candidates 2 and 5 fail only nearby braking: `main_3`, 111 m ahead in the side lane, at −3.01 m/s² (1 sample). | **Found by v12** (and candidates 2 and 5). The hardest nearby braking is −2.11 m/s². | −6.2 s |
| 406 | I-110 | 1 | v12 and candidates 1–5 fail only nearby braking: `main_10`, alongside in the side lane during our lane change, at −3.08 m/s² (2 samples). | **Found by v12** (and candidate 2). The hardest nearby braking is −0.06 m/s². | +21.6 s |

- **Row names:** I-110 is the lane drop. "Pasadena 8/16" has 8 of 16 cars ours; "Pasadena 1/16" is the focused case
  with 1 of 16 ours.
- **Causes, from Phase B's README:**
  1. I-110, nearby braking only;
  2. yield entries, SUMO's emergency braking when going early;
  3. the car ahead sets the speed;
  4. headway under 1.5 s after the merge;
  5. the fix moves to our next car.
- **Other failures under the variant:** on I-110, candidates 4 and 5 don't complete the route on rows 70 and 406,
  and neither does candidate 3 on row 392. Every run's checks are in `compare.json` and `report.json`.

## The sampled rows

- **Expert v11 on 25 LA merge rows that pass today: 24 pass under the variant.**
- **Row 347 fails** (Adams, 1 of 16 ours).
  - Ours (agent_0) is too slow before the line for 2.6 s, a speed match of 0.838.
  - It merges 8.8 s earlier than under IDM.
- **Every sampled run's trace differs from its IDM run.** But the merges mostly stay put. Over the sampled rows' 25
  graded cars, the merge moved by a median of 1.4 s: 20 cars within 2 s, and at most 8.8 s (row 347).
- **The big moves are on the failing rows:**
  - 3.4 to 21.6 s on I-110 rows 294, 392 and 406;
  - about 11 s on I-110 row 266;
  - 8.6 to 10.6 s on Pasadena rows 176 and 302.
  - Why the failing rows move so much more isn't checked.

## What to keep in mind

- **The variant is different traffic.** It isn't today's traffic without the over-braking.
  - On the test road, it follows closer and leaves ramps more slowly.
  - Here, merges moved by up to 21.6 s.
- **The yield rows pass by a hair:** −2.92 and −2.94 m/s², against the −3 m/s² line.
  - The variant still brakes at the emergency level when an entry is too close or too slow, as on row 106's
    candidates 1 and 3–5. The test road showed the same.
- **The expert still predicts the background cars with IDM's formula** (`traffic/v15_rule_expert.py`, lines
  390–394). Under the variant, it predicts more braking than happens. This isn't measured here.
- **Still not verified:** why IDM's cars brake that hard 60 to 120 m from ours. This run shows only that under the
  variant they don't.
- **One run per driver and row:** only the canary was repeated. On the test road, the variant gave the same trace
  under two SUMO seeds.

## Files

- `report.json`: the run's report, as `experiments/v17_variant.py` wrote it.
- `compare.json`: the same driver on the same row under IDM and under the variant, each car's graded window, and
  the braking log inside it. Written by `collect.py`.
- `collect.py`: rebuilds `report.json` and `compare.json` from the runs, offline, with the self-checks above.
- `cut-in-check.json`: the test road (`experiments/v17_cut_in_check.py`, uncharged).
- **Runs:** `outputs/highway-merge-v17/variant/`, not in Git.
- **Code:**
  - `experiments/v17_variant.py`;
  - `experiments/v15_pool.py` (`EIDM_CAH`);
  - `experiments/v15_runner.py` (a task's own background);
  - `configs/evaluation/slim/v17-variant.json`.
