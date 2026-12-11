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

Before = the integration branch as merged (486a1c8). After = the release (6eedbc7): far-merge fix, its standstill
fix, and the standing check. 50% in the cloud container (4 cores), 80% on the 16-core workstation.

**50% policy cars (300 of 600)**

| Arm | Policy mph | SUMO mph | Policy time at 45 mph | HM hard brake | HM jerk | Reg hard brake | Missed splits | D s/request |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| plain | 44.6 → 48.7 | 50.7 → 51.6 | 22% → 9% | 0.76 → 0.87 | 0.79 → 0.80 | 0.46 → 0.49 | 90 → 117 | -0.43 → -0.31 |
| rule | 43.6 → 48.0 | 50.2 → 51.1 | 18% → 8% | 0.76 → 1.29 | 0.92 → 0.99 | 0.46 → 0.82 | 33 → 44 | -0.44 → -0.39 |
| hive-quiet | 43.8 → 48.0 | 50.5 → 51.3 | 17% → 7% | 0.81 → 1.40 | 0.82 → 1.10 | 0.52 → 0.80 | 32 → 48 | -0.48 → -0.42 |
| hive | 42.2 → 46.2 | 50.6 → 51.3 | 10% → 8% | 1.13 → 1.08 | 1.28 → 0.91 | 0.58 → 0.65 | 28 → 36 | -0.41 → -0.33 |

**80% policy cars (480 of 600)**

| Arm | Policy mph | SUMO mph | Policy time at 45 mph | HM hard brake | HM jerk | Reg hard brake | Missed splits |
| --- | --- | --- | --- | --- | --- | --- | --- |
| plain | 44.3 → 48.3 | 50.1 → 50.9 | 27% → 9% | 0.60 → 0.65 | 0.55 → 0.61 | 0.29 → 0.43 | 139 → 168 |
| rule | 42.7 → 47.8 | 49.3 → 50.0 | 18% → 7% | 0.43 → 0.85 | 0.75 → 0.83 | 0.93 → 1.61 | 41 → 61 |
| hive-quiet | 42.5 → 47.8 | 48.3 → 49.9 | 16% → 7% | 0.48 → 0.70 | 0.61 → 0.77 | 0.85 → 2.17 | 41 → 66 |
| hive | 41.3 → 45.1 | 49.1 → 49.6 | 10% → 9% | 0.75 → 0.57 | 0.76 → 0.83 | 0.66 → 1.38 | 37 → 47 |

Share 0 (all SUMO): SUMO cars 52.1 mph, regular hard braking 0.73, jerk 3.51. All 13 cells: 0 collisions,
0 teleports, no car standing 60 s or more. D is negative in every arm (policy cars still slower than SUMO's), and
2 minutes is far too short to score trips: this is a pipeline check, not a result.

## Open items for the sweep (not blockers for collecting pilot data)

- **Policy cars are still 2 to 5 mph slower than SUMO's cars** (`hive` the slowest). The rest is traced by the
  slow-cars thread to the driver's pace rule and its other speed bounds; its fix is for a later release. Until then
  every arm's D against share 0 includes this, while arm-vs-arm comparisons at one share are like for like.
- **Hard braking rose with the speed fix** in `rule` and `hive-quiet` (50%: 0.76 → 1.29 and 0.81 → 1.40 per 1,000
  car-steps; SUMO's own cars at share 0: 0.73), and SUMO's cars brake hard more often beside 80% policy cars (up to
  2.2). Still 0 collisions. Faster cars meet more cut-ins; the hard-braking thread's junction and ending-lane work
  is for a later release. This is the main gap to Hudson's "minimal hard braking" bar.
- **Cooperation**: before the speed fix `hive` braked hard more than `rule` (50%: 1.13 vs 0.76; close following off
  took it to 0.91); after it, `hive` brakes less than `rule` at both shares (1.08 vs 1.29; 0.57 vs 0.85). One seed.
- **Missed splits rose** with faster cars (e.g. `rule` 33 → 44 at 50%, 41 → 61 at 80%).
- **Slow queues**: at the end of the 2-minute 80% cells a few policy cars had stood 20 to 40 s on two roads
  (`w148356720`, `w519308884`), with cars behind them. The 10-minute run at 0/50/80% (every arm) checks whether those
  clear: PENDING_LONG.
- **Missed splits** are not a start-placement artifact (median 1.1 km of notice before a miss), so no warm-up was
  added: the atlas's window starts at t = 0 with every car's trip, as designed.
- 7 tests fail in the cloud container and on `main` alike (missing fonts, Linux-built network hashes, a Windows
  process launcher); 5,809 pass.
