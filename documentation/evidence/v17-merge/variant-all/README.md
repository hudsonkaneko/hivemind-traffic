# Decision v17-7: all merges under the variant

**SUMO only:** traffic simulation, not physics.

- **Run by:** the main session on December 2, 2026, on branch `2026-11-17-policy-candidate`.
- **Authorized by:** decision v17-7, "Score all merges", with the 50 s raise that came with it.
  - Charged to ledger phase `v17-7`: 122.0 s of its 200 s cap, over 242 episodes.
  - Study time left: 80.9 s.
- **Not changed:**
  - no gate or recorded verdict (decision v16-16), and no held-out row was run;
  - the recorded background stays IDM.
  - The variant is scored apart, as a second background, and nothing from it is adopted.

**The question** (plan v17, decision v17-7): how much does expert v11's merge score depend on how SUMO's background
cars drive?

**The variant** is decision v17-3's `eidm-cah`, used for the background cars only. It is SUMO's EIDM reduced to
Treiber and Kesting's ACC model. Our cars are unchanged. See [the v17-3 evidence](../variant/README.md).

## Result

- **Expert v11 passes 219 of the 240 study merge rows under the variant, against 225 under IDM.**
- **24 rows change verdict.** 15 fail only under the variant, and 9 pass only under it.
- **By the rule fixed before the run: "the total holds, the rows don't."**
  - The totals differ by 6 rows, inside the rule's 12-row line. But 24 rows change verdict, more than 12.
  - So the paper quotes both totals: 225 of 240 (93.8%) under IDM, and 219 of 240 (91.3%) under the variant.
  - Which rows fail depends on the background.
- **Like for like, IDM's braking fails only 2 rows (70, 84).** On each, our car merges at the same moment under both
  backgrounds, 0.0 to 2.0 s apart, and only the nearby car's braking changed.
- **The variant's traffic fails 7 rows at the same moment** (14, 62, 162, 174, 248, 332, 386): our car merges 0.0 to
  1.6 s from its IDM time.
  - On 4 of them a background car brakes below −3 m/s² in the graded window (14, 62, 174, 332). On row 14 our car's
    peak jerk also fails (15.5 m/s³).
  - On the other 3 our car's speed match drops under 0.9 (162, 248, 386).
- **The other 15 rows that change are different traffic.** Their merges move by more than 2 s, so the change isn't
  credited to either background.
- **No collision and no SUMO emergency braking on any of the 240 rows,** under either background.

**Why rows fail, under each background.** A row can fail for more than one reason.

| Failure | Under IDM (15 rows) | Under the variant (21 rows) |
|---|---|---|
| A nearby car brakes below −3 m/s² | 7: 70, 84, 119, 266, 294, 392, 406 | 9: 0, 14, 62, 174, 249, 266, 332, 364, 374 |
| Our car's speed match is under 0.9 | 9: 106, 112, 176, 220, 228, 266, 276, 302, 304 | 14: 106, 112, 144, 162, 220, 248, 266, 276, 280, 294, 347, 360, 374, 386 |
| A stop over 1 s | 1: 228 | none |
| SUMO's emergency braking | none | none |
| Other checks (route, jerk or control) | 2: 228, 266 | 1: 14 |

- **The variant doesn't remove the nearby-braking failures; it moves them.** 7 rows fail on it under IDM and 9
  under the variant. Only row 266 fails on it under both.
  - The hardest braking is −4.5 m/s², a car's normal full braking, on 4 of the 7 rows under IDM (84, 119, 266, 294)
    and 5 of the 9 under the variant (0, 249, 332, 364, 374).
  - Where the braking log covers it (the 8 changed rows under the variant), the braking car is a background car every
    time.
- **6 rows fail under both backgrounds:** 106, 112, 220, 266, 276 and 294.
- **Expert v11 never sets off SUMO's emergency braking,** under either background. In Phase B it came from candidate
  drives that went early at the yield entries.

## What ran

| Part | Runs | Episodes |
|---|---|---|
| Expert v11 | the 240 study merge rows: 8 cases of 30 | 240 |
| Parity | expert v3 on development row 52, on the recorded IDM background | 1 |
| Canary | row 0, v11, run again on another worker | 1 |
| **Total** | | **242, 122.0 s charged** |

- **Setup:** 16 workers at below-normal priority, on libsumo.
- **Grading:** every run is graded by option 1, as recorded runs are.
- **The estimate before the run:** 156.6 s at study-01's pace, or 121.2 s at the variant step's pace. It took
  122.0 s.
  - The 204 s quoted with the option was wrong. It counted episodes at the variant step's cost per episode, but
    these rows average fewer decisions (1,341 against 2,084).

## Checks

- **Canary:** row 0 ran again on another worker and matched.
- **Parity:** expert v3's parity row ran on the recorded IDM background and matched its recorded trace and report.
- **Repeat:** the 25 rows the variant step ran with v11 gave the same traces again.
- **The numbers here match the grade.** `collect.py` raises an error if any of these fails:
  - study-01, regraded under option 1, gives `baseline.json`'s verdict and failures on all 240 rows;
  - the variant's grade equals the run's report;
  - each car's pass or fail equals the option-1 grade's, under both backgrounds (516 cars).

## Per case

| Case | Rows | IDM | Variant | Pass only under the variant | Fail only under the variant |
|---|---|---|---|---|---|
| I-110 | 30 | 23 | 23 | 70, 84, 392, 406 | 0, 14, 280, 364 |
| Ramp 120 m, 2 lanes | 30 | 29 | 29 | 228 | 144 |
| Ramp 180 m, 2 lanes | 30 | 30 | 28 | none | 62, 174 |
| Ramp 180 m, 4 lanes | 30 | 29 | 30 | 119 | none |
| Pasadena 8/16 | 30 | 27 | 27 | 176, 302 | 162, 386 |
| Pasadena 1/16 | 30 | 27 | 24 | 304 | 248, 332, 360, 374 |
| Adams 8/16 | 30 | 30 | 30 | none | none |
| Adams 1/16 | 30 | 30 | 28 | none | 249, 347 |
| **All** | **240** | **225** | **219** | **9** | **15** |

- **Row names:** I-110 is the lane drop. "Pasadena 8/16" has 8 of 16 cars ours; "1/16" is the focused case with 1 of
  16 ours.
- **The ramp cases** are the generic ramps: `ramp-eval-train-2-lane-ramp120-ramp-started`,
  `ramp-eval-validation-2-lane-ramp180-ramp-started` and `ramp-eval-validation-4-lane-ramp180-ramp-started`. The
  other five are the LA cases.

## Rows that change

- **The window:** the gate grades a window from 8 s before the merge completes up to the stable-merge decision.
  Nearby braking counts only inside it.
- **Speed match:** our car's share of the window within the speed band; 0.9 is needed.
- **Merge moved:** when our car's merge completes under the variant, minus under IDM.
- **Distances:** from our car to the braking car, from A1's braking log. The log exists only for the variant run:
  study-01 ran before it.
- **−4.5 m/s²** is the normal full braking (`decel`) of every vehicle type in these runs, ours included. SUMO's
  emergency braking goes to 9 m/s² (`emergencyDecel`).

**Pass only under the variant (9):**

| Row | Case | Under IDM | Under the variant | Merge moved | Class |
|---|---|---|---|---|---|
| 70 | I-110 | Fails nearby braking: −3.58 m/s² (2 samples). | Passes; the hardest nearby braking is −0.17 m/s². | −2.0 s | same moment |
| 84 | I-110 | Fails nearby braking: −4.5 m/s² (4 samples). | Passes; −1.13 m/s². | 0.0 s | same moment |
| 119 | Ramp 180 m, 4 lanes | Fails nearby braking: −4.5 m/s² (1 sample). | Passes; −2.82 m/s². | +20.7 s | traffic differs |
| 176 | Pasadena 8/16 | Too slow (0.87). | Passes (0.95). | +10.6 s | traffic differs |
| 228 | Ramp 120 m | Too slow (0.886), stops for 2.6 s, peak jerk 42.2 m/s³. | Passes (0.988), no stop. | −4.8 s | traffic differs |
| 302 | Pasadena 8/16 | Too slow (0.823). | Passes (0.919). | +8.6 s | traffic differs |
| 304 | Pasadena 1/16 | Too slow (0.885). | Passes (0.976). | +4.7 s | traffic differs |
| 392 | I-110 | Fails nearby braking: −3.01 m/s² (1 sample). | Passes; −2.11 m/s². | −6.2 s | traffic differs |
| 406 | I-110 | Fails nearby braking: −3.08 m/s² (2 samples). | Passes; −0.06 m/s². | +21.6 s | traffic differs |

**Fail only under the variant (15):**

| Row | Case | Under the variant (all pass under IDM) | Merge moved | Class |
|---|---|---|---|---|
| 14 | I-110 | `main_3` brakes at −4.08 m/s², 24 m ahead in the left lane, and `ramp_2` at −3.56 m/s², 29–30 m ahead in our lane (8 samples below −3). Our car's peak jerk is 15.5 m/s³. | +1.0 s | same moment |
| 62 | Ramp 180 m, 2 lanes | `ramp_1` brakes at −3.78 m/s², 107 m behind in the right lane (1 sample). | 0.0 s | same moment |
| 162 | Pasadena 8/16 | `agent_6` (ours) is too slow (0.789). | −1.6 s | same moment |
| 174 | Ramp 180 m, 2 lanes | `main_4` brakes at −3.14 m/s², 23 m behind (1 sample). | −0.3 s | same moment |
| 248 | Pasadena 1/16 | Too slow (0.844). | −1.6 s | same moment |
| 332 | Pasadena 1/16 | `main_0` brakes at −4.5 m/s², 105 m ahead in our lane (1 sample). | −1.4 s | same moment |
| 386 | Pasadena 8/16 | Too slow (0.882). | −1.1 s | same moment |
| 0 | I-110 | `ramp_3` brakes at −4.5 m/s², 4–103 m away (10 samples). | −4.5 s | traffic differs |
| 144 | Ramp 120 m | Too slow (0.899). | +10.6 s | traffic differs |
| 249 | Adams 1/16 | `main_10` brakes at −4.5 m/s², 47–55 m ahead in our lane (5 samples). | −9.8 s | traffic differs |
| 280 | I-110 | Too slow (0.477). | −4.7 s | traffic differs |
| 347 | Adams 1/16 | Too slow (0.838), as in the v17-3 sample. | −8.8 s | traffic differs |
| 360 | Pasadena 1/16 | Too slow (0.87). | −4.8 s | traffic differs |
| 364 | I-110 | `main_2` brakes at −4.5 m/s², 3 m behind in the left lane (1 sample). | −3.0 s | traffic differs |
| 374 | Pasadena 1/16 | `main_6` brakes at −4.5 m/s², 36–37 m ahead in the left lane (3 samples), and ours is too slow (0.745). | −10.4 s | traffic differs |

- **Same moment:** every car whose verdict changed merges within 2 s of its IDM time. Plan v17's rule credits those
  rows to a background: a pass only under the variant to IDM's braking, a fail only under it to the variant's
  traffic.
- **Traffic differs:** the merge moves by more than 2 s, so the row isn't credited to either.
- Every car's window, under both backgrounds, is in `compare.json`.

## Merge timing across all cars

- **Over the 258 graded cars of the 240 rows,** the merge moved by a median of 1.1 s: 177 cars (69%) within 2 s, and
  at most 28.3 s.
- **I-110 changes the most:** a median of 4.5 s, with 11 of its 36 cars within 2 s.
- **The other seven cases:** medians of 0.0 to 1.9 s.

## What to keep in mind

- **The 5% line is my choice,** fixed before the run, under your "just do what you think".
- **Only expert v11 was scored.** The other drivers' scores under the variant aren't known.
- **The variant is different traffic, not IDM without its hard braking.** Merges move (most on I-110), and its
  background cars also brake at their full −4.5 m/s² on rows that pass under IDM.
- **The gate's −3 m/s² line is inside the cars' normal braking range,** which goes down to −4.5 m/s². So a car
  braking normally, not in an emergency, can fail a row, under either background.
- **The expert still predicts the background cars with IDM's formula** (`traffic/v15_rule_expert.py`, lines
  390–394). Under the variant, it predicts more braking than happens. This isn't measured here.
- **Still not verified:** why the background cars brake that hard, under either model.
- **One run per row.** The canary and the 25 repeated rows reproduced, and SUMO here has no randomness.

## Files

- `report.json`: the run's report, as `experiments/v17_variant_all.py` wrote it.
- `compare.json`: written by `collect.py`.
  - The rows that change, with each car's graded window under both backgrounds and the braking log under the variant.
  - Every failing row's failure modes under each background.
  - Every graded car's merge time under both.
- `collect.py`: rebuilds `report.json` and `compare.json` from the runs, offline, with the self-checks above.
- **Runs:** `outputs/highway-merge-v17/variant/all-merges/` and `outputs/highway-merge-v16/benchmark/study-01/`, not in
  Git.
- **Code:**
  - `experiments/v17_variant_all.py`;
  - `configs/evaluation/slim/v17-variant-all-merges.json`;
  - the raise is in `experiments/v16_benchmark.py` (`STUDY_RAISE_S`).
