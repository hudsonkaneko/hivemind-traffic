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

## The 1.0 s gap rule in SUMO (step gw-01, December 3, 2026)

The user: "Yes, test 1.0 s", then "raise" (phase `hivemind-11`, 75 s). Charged **42.0 s**; 8 I-110 development rows
(160-163, 180-183), driver `rule:hivemind-v07-watch-gap10` (`experiments/hivemind_gap_rule.py`: v05 with the three
1.5 s lane-change checks at 1.0 s; v12's IDM check on the new leader, T 1.8 s, and MOBIL kept). Compared with v05's
runs of the same rows (step pw-01, equal to d2-02). Code checks gap-check-01/02 (uncharged, row 181): the 1.5 s
version gives v05's trace exactly; the first check found the environment's refusal check still at 1.5 s, fixed.

- **Safety events:** none (no collision, emergency, stop, cut-in or override). Cars behind a merge braked at most
  1.1 m/s².
- **Merges move earlier:** 10 of 14 lane-end changes start earlier (median 3.6 s; 4.3-5.5 s on five rows, 12.8 s
  and 31.2 s on row 183), 2 later (0.3 s, 3.6 s).
- **Cars are back at speed much sooner:** the merging car is back at 17 m/s 6.8-8.0 s sooner on rows 160, 161, 162,
  181 and 182, 21 s sooner for row 183's agent_0 and 40.5 s sooner for agent_15 (under v05 it crawled to 0.2 m/s
  before a gap passed the 1.5 s rule).
- **But the recorded gates fail:** 2 of 8 rows pass (v05: 6 of 8). Every row with an early merge fails the same three
  gates together: `rolling_merge_quality`, `per_car_route_comfort_or_control` and `raw_request_jerk`.
- **The cause is the car following after the merge, not the merge:** on 6 of 12 changed merges the car enters about
  1.2 s behind its new leader and v12's following target, still the environment's 1.5 s, asks the full -4.5 m/s²
  for a moment to open the gap (row 162: 16.0 to 11.5 m/s in 2 s; v05, merging 5.1 s later, brakes at -1.6). The
  lowest speed is the same as v05's; only the braking is sharper.

Read: a tighter lane-change rule alone trades a large time gain for a moment of hard braking that the grading counts
as a failed merge. The rule and the car following have to change together (for example: after a change into a
short gap, open it at a capped deceleration while the new leader is not slower). Not adopted; nothing changed.

## Option 1: the 1.0 s rule with the spacing relaxed after a change (step rx-01, December 3, 2026)

The user, after gw-01: "ok suggest some solutions", then "do 1 4 5". This is option 1 (options 4 and 5 follow).
Charged **43.9 s** of phase `hivemind-12` (75 s cap; quoted about 45 s), canary matched, the same 8 I-110 rows.
Driver `rule:hivemind-v07-watch-gap10-relax` (`experiments/hivemind_relax.py`): gw-01's 1.0 s lane-change rule, and
from the start of the environment's lane-change maneuver the 1.5 s in the environment's following guard and in v12's
own following term is the car's entry headway (never under 1.0 s), rising to 1.5 s over 6 s; it ends early if the
leader changes or gets slower by more than 1 m/s. It only loosens. The grades, the environment's speed target (the
merge gate's reference) and SUMO's human cars keep 1.5 s.

Code checks relax-check-01 to -05 (uncharged, row 181) first: the first four changed nothing, because the start was
keyed on things that come too late (`last_change` never moves in this environment; the lane id flips 1.5 s into a
3 s maneuver, after the guard has already asked -18 m/s²). Check 05 keyed it on the maneuver and worked.

| Row | v05 (pw-01) | 1.0 s rule (gw-01) | 1.0 s + relaxation (rx-01) |
|---|---|---|---|
| 160 | merge quality | quality, comfort, jerk | quality, headway |
| 161 | merge quality | quality, comfort, jerk | quality, headway |
| 162 | pass | quality, comfort, jerk | headway |
| 163 | pass | pass | pass |
| 180 | pass | pass | pass |
| 181 | pass | quality, comfort, jerk | headway |
| 182 | pass | quality, comfort, jerk | headway |
| 183 | pass | quality, comfort, jerk | quality, headway |
| Rows passing | 6 of 8 | 2 of 8 | 2 of 8 |
| Hardest request | -2.8 m/s² | -4.5 m/s² | -2.8 m/s² |

("headway": the route-comfort gate's own minimum headway of 1.5 s, `experiments/run_highway_flow_rl_v05.py:373`,
is the only check that car fails.)

- **The hard braking is gone:** the hardest request on every row is -2.8 m/s², the same as v05's worst; the jerk
  gate passes on all 8 rows (gw-01: failed on 6). No safety event.
- **The merges stay early:** every lane change starts when it did in gw-01 (within 0.3 s), e.g. row 183's agent_15
  at 8.0 s against v05's 39.2 s.
- **What still fails is mostly the rule itself:** on 6 rows a car sits 1.19-1.40 s behind its leader for a few
  seconds (nine cars), and the route-comfort gate asks at least 1.5 s at every moment. A merge into a gap under
  1.5 s fails that check however smoothly it is driven. Rows 160 and 161 fail merge quality as v05's do (a human
  neighbour brakes at -4.5); row 183 fails it on speed match (0.80 and 0.83 against 0.90).
- **The relaxation itself:** 14 changes, 13 started one; entry headways 1.02-2.78 s (8 under 1.2 s); 1,440 decisions
  relaxed; ended early once (the leader changed), never for a slower leader.
- **What-if only, no gate changed:** without the 1.5 s minimum-headway check, 5 of 8 rows would pass (v05: 6).

Read: option 1 removes the braking spike that gw-01 found, but a tighter merge rule still conflicts with the grading's
1.5 s minimum headway. Whether a merge may sit at 1.0-1.5 s for a few seconds is a gate question for the user, not a
driving fix. Not adopted; nothing changed.

## Options 4 and 5: the planner steers a lane-end merge and names the helper (step st-01, December 3, 2026)

The user: "do 1 4 5". Charged **42.2 s** of phase `hivemind-13` (120 s, quoted about 120 s), canary matched, the
same 8 I-110 rows. Driver `rule:hivemind-v08-steer` (`experiments/hivemind_steer.py`), v05 with the planner beside it:
- **4:** at a lane end the last chosen plan adds a speed term (plan speed 1 s ahead, never under -2 m/s²) to v12's
  terms; v12 takes the smallest, so the plan can only slow the car. It aims no lower than the merge gate's speed
  reference less 1.0 m/s and leaves a car already under that alone. The planner's cost now counts the car's own lost
  progress and keeps a speed floor (commit df9cf76: in pw-01, 115 of 273 chosen lane-end plans crawled below half
  the road speed). Lane-change rules stay at 1.5 s; v12 and the environment still decide the change.
- **5:** when the planned gap's rear car is ours, v05's call names it as the helper.

Code checks steer-check-01 to -03 (uncharged, row 181) found the trade-off before the run:

| Version (row 181) | Cars' time saved in all | Merge quality |
|---|---|---|
| Plan speed with no limit | 18.2 s | fails (speed match 0.64-0.69, gate 0.90) |
| Floor at the reference less 1.5 m/s | 20.2 s | fails (0.78 on two cars) |
| Floor less 1.0 m/s, no steering under it (run) | 3.0 s | passes |

**st-01 against v05 (pw-01), same rows:**
- **Gates:** 6 of 8 rows pass, as v05's (the same rows; 160 and 161 fail merge quality on a human neighbour
  braking at -4.5, as v05's do). No safety event; the hardest request on each row is v05's or gentler.
- **Merges:** 9 lane-end changes earlier (0.5-2.6 s), 3 later (0.3 s, 1.7 s, and 5.5 s on row 163). Our cars
  finish 1.8 s sooner in all over the 8 rows (7 rows sooner or equal, row 163 10.3 s later).
- **Steering:** 838 decisions steered, the plan the binding term on 744; 484 decisions left alone because the car
  was already at the band's floor.
- **Helpers:** 11 named by the plan (the planned gap's rear car, ours); helpers lost 8.1 s in all.

Read: with the merge gate grading the approach speed (the user's "Keep it as is", H-21), the planner can line a car
up only within about 1-2 m/s of the environment's target, and that buys little: about the same gates as v05, merges
about a second earlier. Lining up by slowing harder saves much more time (18-20 s on row 181) but fails the gate's
speed match. Not adopted; nothing changed.

**Decision, December 3, 2026:** asked whether the merge gate should allow a short stretch under 1.5 s, the user
answered "Keep the gate". The gate stays as it is; options 1, 4 and 5 stay unadopted labelled options.
