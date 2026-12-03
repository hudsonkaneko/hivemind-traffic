# Cooperative planner, phase 1 results (watch-only, step pw-01)

December 3, 2026. SUMO, charged to ledger phase `hivemind-10`: **72.5 s of the 120 s allowed**, 133,353 decisions,
42 episodes, 16 workers, canary matched. Code at `eaca4f1` (record fields frozen), config `d9f1759`.
Driver `rule:hivemind-v07-watch` = driver v05 with the planner riding beside it. It changes no decision.
Rows: 40 development rows of `hivemind-train` (0-3, 20-23, ..., 180-183: the ten fault-free scenarios at their first
four seeds). No fresh validation row and no held-out row. Evidence: `documentation/evidence/hivemind-planner/pw-01.json`
(from `python -m experiments.hivemind_planner_phase1 outputs/hivemind-mappo/benchmark/pw-01`).

## The watch driver drives as v05

- **Traces:** 40 of 40 equal v05's saved traces (step d2-02). Recorded gates: 34 of 40 pass, as v05's do, since the
  drives are the same.
- **Planner health:** 0 errors, 0 cars left out, 0 bad lines; 1,383 predict and 2,013 plan lines, 76 merge tasks.
- **Planner time** (its own clock): predict median 13.9 ms (90th percentile 19.8), plan median 3.2 ms (90th 26.3);
  38.4 s in all over the 40 rows.

## Predictions (human cars; the band is the +- spread: cautious, nominal, eager IDM)

Error of the middle prediction against where the car actually was, in metres (median / 90th percentile), and the
share of cars inside the band:

| Where | 1 s | 3 s | 5 s | 10 s |
|---|---|---|---|---|
| Through lanes, all roads | 0.14 / 0.22, 94% | 0.89 / 1.68, 92% | 1.93 / 4.05, 92% | 4.32 / 11.8, 91% |
| Yield ramps (Adams, Pasadena) | 0.22 / 1.8, 100% | 2.9 / 14.5, 99% | 11 / 39, 97% | 37 / 121, 92% |
| I-110 ramp and lane end | 0.18 / 0.64, 70% | 1.47 / 4.63, **56%** | 4.49 / 11.3, **48%** | 16 / 35, 40% |

- On through lanes the prediction is good to about 1-2 m at 3 s, and the band holds about 92%.
- Ramp cars queued at a yield line are hard to time (when they go), and the band is wide enough to hold them.
- At I-110 the band is too narrow for human cars on the ramp and the ending lane: only 56% inside at 3 s. This is the
  weak spot to fix before the planner drives there.
- Our own cars are predicted as IDM cars too (their plans are not shared yet): 3.5 m median at 3 s, 24% inside.

## Plans against what v05 did

| Task | Tasks | With a passing plan | Ticks passing | Same gap as v05 (of passing ticks) | Plan minus v05 (median per task) |
|---|---|---|---|---|---|
| Yield ramps (Adams, Pasadena) | 48 | 37 | 233 of 1,357 (17%) | 154 (66%) | +0.43 s (plan later) |
| I-110 ramp yield | 14 | 14 | 58 of 172 (34%) | 38 (66%) | +0.09 s |
| I-110 lane end | 14 | 14 | 273 of 484 (56%) | 206 (75%) | **-3.15 s (plan earlier)** |

- **At the yield ramps the planner adds nothing yet.** Most candidates are refused on `reach`: a car near the yield
  line at 1-2 m/s needs about 9 s to reach the merge point, so inside a 10 s horizon almost no crossing time is
  possible. When a plan passes, it agrees with v05 (same gap two times in three, 0.4 s later).
- **At the I-110 lane end it finds the gap earlier.** On every one of the 14 tasks it found a passing plan, a median
  3.2 s before v05 started its change (up to 30 s earlier on row 183). v05 waits until its own gap test and the
  environment's lane check both allow the change at its present speed; the planner instead plans a speed change that
  lines the car up with a gap first. That is the gain merging-car mode (phase 2) would test.
- Some lane-end plans are not good driving: on row 181 at 18.6 s the plan for agent_6 slows from 15.5 to 3.2 m/s to
  drop into the gap behind agent_14. The cost term does not yet punish slowing far below the road's speed enough.

## Planner screen

Stills under `outputs/hivemind-planner/view-02` (code checks) and `view-03` (this run), kinematic replays of the SUMO
runs with the plans as recorded. The blue path is labelled "planned, not driven".

## Not done / not verified

- Nothing here drives a car by the plan; whether v12 can follow the plans is phase 2.
- The I-110 band, the yield horizon and the slow-down cost above are the fixes this run points to.

## What if the lane-change gap rule asked 1.0 s instead of 1.5 s? (offline, December 3, 2026)

The user: "make the "safe" limit in a merge a bit tighter so the cars can merge more freely", then "Yes, measure it".
No simulation and no rule changed: `experiments/hivemind_gap_rule_whatif.py` re-reads pw-01's saved runs and, at every
decision where one of our cars must leave an ending lane (14 tasks, all at I-110), recomputes the gap rules with the
environment's own neighbour search. Evidence: `documentation/evidence/hivemind-planner/gap-rule-whatif-pw-01.json`.

- **The recompute is faithful at 1.5 s:** it allows the change at all 14 decisions where the environment allowed it,
  and agrees with v12's own test on 2,359 of 2,379 decisions. On 193 decisions the environment refused although the
  gap rules pass (another layer of its mask: cool-down or merge-speed gate); those are never credited to 1.0 s.
- **Three rules say "1.5 s":** the environment's mask, its 3.1 s projected check, and v12's own headroom to the new
  leader. A fourth, v12's MOBIL brake limit for the new follower (1.5 m/s²), does not depend on the headway.

| What changes to 1.0 s | Tasks allowed before v05's change (of 14) | Median earlier |
|---|---|---|
| The environment's two rules only | 10 | 0.6 s |
| The environment's rules and v12's headroom (MOBIL kept) | 12 | 4.9 s |
| The same with MOBIL dropped as well | 12 | 4.9 s |

- **Loosening the environment alone gains little:** v12's own 1.5 s headroom test then binds.
- **Loosening both lets 12 of 14 lane-end changes start a median 4.9 s earlier** (up to 33.8 s on row 183's agent_15).
  At the first allowed moment the car ahead is 1.2-1.3 s away (11 of 12; one at 1.6 s, one at 3.0 s), the car
  behind 3.1-5.7 s (one at 1.5 s), and the car behind would brake at most 1.2 m/s² by v12's model of it.
- **MOBIL never decided it:** dropping it changes no first moment here.
- **Row 181, agent_6 (the still):** even at 1.0 s the change is not allowed at 18.6 s. The hole between agent_14 and
  agent_11 is long enough (41 m needed against 47.5 m), but agent_6 sat only 15 m ahead of agent_14 and would have had
  to move about 3 m forward first; in the run it never did. At 1.0 s it is first allowed at 33.2 s (v05: 36.6 s).
  Lining the car up with the hole is the planner's job (merging-car mode), not the rule's.
- **Not measured:** what happens after the change. Our cars follow in SUMO with Krauss tau 1.5 s and human cars with
  IDM 1.75-2.0 s, so a car that merges 1.2 s behind its new leader drops back afterwards, and the follower brakes to
  restore its own gap; whether that costs the time gained, or trips the merge gate or a braking event, needs a SUMO run.
- Yield ramps (Adams, Pasadena) are not governed by this rule; nothing changes there.
