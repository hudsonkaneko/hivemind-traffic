# Readiness v1: the share sweep against the research atlas (December 11, 2026)

The research atlas (research-atlas.html, RM-1, 4 November 2026) against the release branch. Met = the runner does
what the atlas asks; partial = done in a narrower form, stated; missing = not built. Line numbers are at the release
commit. Nothing here is a result.

## Requirements

| # | Atlas requirement | Status | Evidence |
| ---: | --- | --- | --- |
| 1 | Paired on/off runs on identical requested trips | Met | `experiments/share_sweep.py:206` hashes network, places, start states, goals, window and seed into `burden.json`; `traffic/window_burden.py:184` `paired()` refuses a pair whose inputs differ; the report pairs every cell with its seed's share 0 (`share_sweep.py:590`) |
| 2 | Same traits across shares | Met | SUMO cars' speed factor, tau, accel and decel drawn by seed and place (`traffic/la_sandbox.py:1495`), not by id. SUMO's own lane-change random stream is consumed differently as the share changes (the atlas's "policy-dependent RNG consumption"); inherent, stated |
| 3 | Total burden J over all cars; median and p90 | Met | J, B, D, x per cell (`window_burden.py:100`); `b_median_s`, `b_p90_s` per seed (`share_sweep.py:619`), mean p90 in `summary.csv` |
| 4 | Share sweep 0 to 100% | Partial | `pilot` 0/25/50, `full` 0/25/50/80/100 (`share_sweep.py:69-75`). Atlas levels 10% and 75% not in the presets (`--shares` takes any list). 100% is what the places allow: 89% actual at 600 cars, reported as `treated_share` |
| 5 | Rule-only baseline | Met | arm `rule`: rule driver + route layer, cooperation off (`share_sweep.py:126`) |
| 6 | Radio-off baseline | Met | arm `hive-quiet`: same code as `hive`, every message lost, `IntentCoopPolicySilent` (`share_sweep.py:126`, `:219`) |
| 7 | Unfinished trips and cars waiting to enter counted | Met | every unfinished or never-entered request counted through H; `reconcile()` raises otherwise (`window_burden.py:152`) |
| 8 | One recorded nested shuffle for choosing hivemind cars | Met | `nested_treated` (`share_sweep.py:87`), k = floor(pN + .5) (`:94`); the full ranking saved in `assignment.json` (`:258`); unit test `tests/test_share_sweep.py::test_assignment_is_nested_and_exact` |
| 9 | Per-car record of request, entry and finish times | Met | `trips.csv`: `requested_s`, `entered_s`, `finished_s`, state, b_i (`window_burden.py:109`) |
| 10 | Same-inputs check | Met | `inputs_sha` / `cohort_sha` in every `burden.json`; `paired()` refuses mismatches; unit test `test_pairs_with_different_inputs_are_refused` |
| 11 | Pre-chosen window, rechecked at a second length | Met | `window` picks H from share-0 runs only (`share_sweep.py:474`); `report --alt` rescores at 0.75 H from the same ledgers (`:450`, `window_burden.py:174`) |
| 12 | Share made worse off, split by group | Met (added in this check) | `worse_off`, `treated_worse_off`, `untreated_worse_off`, `ramp_worse_off`, `mainline_worse_off` (`share_sweep.py:622-626`), groups from `groups.json` (`:257`); unit test `test_report_splits_worse_off_by_group_and_gives_a_seed_interval` |
| 13 | 2 to 3 demand levels | Partial (added in this check) | presets take `--total` (cars in the cohort), each level its own tag. This is the atlas's initial packing y, not its inflow q: every car is placed at t = 0, there is no arrival stream |
| 14 | About 20 seeds | Partial (knob added) | presets default to 10 seeds (cost); `--seeds 20` runs the atlas's pilot size. `summary.csv` gives a 95% Student-t interval with the seed as the unit (`share_sweep.py:643`, `:657`) |
| 15 | Safety and comfort per cell | Met | `traffic/sweep_safety.py:18`: collisions, hard braking (<= -4.5 m/s^2) and jerk (> 10 m/s^3) for hivemind and regular cars; `check` fails a cell on any collision or teleport (`share_sweep.py:496`) |
| 16 | Single I-110 merge scene | Out of scope | the final experiments use the LA loop (Hudson, December 11) |

## Bigger gaps, with estimates

| Gap | Why it matters | Estimate |
| --- | --- | --- |
| Single I-110 merge scene (the atlas's site) | Out of scope (Hudson, December 11): the final experiments use the LA loop | Would have been 2 to 3 days |
| Inflow demand q and ramp share z | The atlas's condition axes; on the LA loop we vary only the initial cohort (`--total`) | About 1 day for an arrival stream with a waiting-outside ledger, if wanted later |
| 10% and 75% shares | Atlas levels | None in code (`--shares 0 10 25 50 75 100`); cost only |
| Helpers vs helped per car | The atlas's harm split by role | Half a day: the cooperation layer would log per-car asks/helps into `trips.csv` |
| Junction and ending-lane hard braking | Remaining hard braking after the strict fix (route thread) | In progress on the route thread; for a later release |

## Problems found and fixed in this check

| Problem | Effect | Fix |
| --- | --- | --- |
| Policy cars held at 45 mph on 60 mph lanes | 6 to 8 mph slower than SUMO's cars in every arm, 17 to 27% of their time at exactly 45 mph; every D biased against the policy | `traffic/merge_limit_ahead.py`: an active entry 0.3 to 10.8 km ahead capped the speed target (`safe_speed_target`'s merge bound and the v14 gap plan) at the entry's 45 mph target lane. Now the bound is a braking-distance profile and the gap plan acts only within 300 m of the entry. Installed in every policy arm, `plain` included |
| Parallel cells on a fresh checkout | all cells build the same network files at once | `share_sweep.prepare_networks()` builds them once before cells start |
| Report lacked group splits and seed intervals | atlas's harm split and precision | see requirements 12 and 14 |

## Final smoke (600 cars, seed 1, 2 simulated minutes, 1-leg trips)

0 collisions and 0 teleports in every cell, before and after the fix; `check` passes (records add up). 50% ran in
the cloud container, 80% on the 16-core workstation. Hard braking: car-steps at or below -4.5 m/s^2 per 1,000;
jerk: car-steps above 10 m/s^3 per 1,000. Speeds: mean from 30 to 120 s. One seed and two minutes: this checks the
pipeline, it is not a result.

**50% policy cars, before → after the 45 mph fix**

| Arm | Policy mph | SUMO mph | Policy time at 45 mph | HM hard brake | HM jerk | Reg hard brake | Missed splits | D s/request |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| plain | 44.6 → 48.4 | 50.7 → 51.5 | 22% → 8% | 0.76 → 0.97 | 0.79 → 0.76 | 0.46 → 0.57 | 90 → 112 | -0.43 → -0.33 |
| rule | 43.6 → 47.7 | 50.2 → 51.0 | 18% → 7% | 0.76 → 1.04 | 0.92 → 1.03 | 0.46 → 0.83 | 33 → 45 | -0.44 → -0.40 |
| hive-quiet | 43.8 → 47.7 | 50.5 → 51.4 | 17% → 7% | 0.81 → 1.10 | 0.82 → 0.88 | 0.52 → 0.49 | 32 → 44 | -0.48 → -0.31 |
| hive | 42.2 → 46.2 | 50.6 → 51.4 | 10% → 8% | 1.13 → 1.28 | 1.28 → 0.99 | 0.58 → 0.63 | 28 → 36 | -0.41 → -0.33 |

Share 0 (all SUMO): SUMO cars 52.1 mph, regular hard braking 0.73, jerk 3.51.

**80% policy cars**: PENDING_80.

## Open items for the sweep (not blockers for collecting pilot data)

- **Policy cars are still about 3 to 4 mph slower than SUMO's.** The rest is the driver's "pace" rule and its gap
  and curve caps (the slow-cars thread's fix, merged when it lands: PENDING_PACE).
- **Hard braking rose with the speed fix** (faster cars meet more cut-ins). Still 0 collisions; the policy cars'
  rate is within 1.5x of SUMO's own cars at share 0 (0.73).
- **Cooperation brakes hard more than rule-only** at both shares (50%: 1.28 vs 1.04 after the fix; 80% before the
  fix: 0.75 vs 0.43). Turning the 0.6 s close following off took the 50% `hive` rate from 1.13 to 0.91 (before the
  speed fix), so about 60% of the excess is close following. Worth a look before reading `hive` vs `rule` safety.
- **Missed splits** are not a start-placement artifact (median 1.1 km of notice before a miss), so no warm-up was
  added: the atlas's window starts at t = 0 with every car's trip, as designed.
- 7 tests fail in the cloud container and on `main` alike (missing fonts, Linux-built network hashes, a Windows
  process launcher); 5,809 pass.
