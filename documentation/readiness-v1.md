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
| 16 | Single I-110 merge scene | Missing | see below |

## Bigger gaps, with estimates

| Gap | Why it matters | Estimate |
| --- | --- | --- |
| Single I-110 merge scene (the atlas's site) | The atlas's conditions (ramp share z, closed lanes a, inflow q) are defined for one merge cut; the LA sandbox is the whole model with all cars placed at t = 0 | 2 to 3 days: cut the corridor (an earlier corridor cutter exists in `traffic/la_live.py`), add an inflow/arrival generator with a request ledger for cars waiting outside, port the sweep's placement and arms, re-run the safety checks |
| Inflow demand q and ramp share z | The atlas's main condition axes; we vary only the initial cohort | Part of the scene above; about 1 day of it on its own |
| 10% and 75% shares | Atlas levels | None in code (`--shares 0 10 25 50 75 100`); cost only |
| Helpers vs helped per car | The atlas's harm split by role | Half a day: the cooperation layer would log per-car asks/helps into `trips.csv` |
| Junction and ending-lane hard braking | Remaining hard braking after the strict fix (route thread) | In progress on the route thread; for a later release |

## Final smoke (600 cars)

FILLED BELOW.
