# Share sweep and scoring on the SUMO base (v01)

December 11, 2026. Thread "Port sweep scoring to the SUMO build", branch `claude/project-thread-277mwn`, cut from the
SUMO-base branch `claude/project-thread-wubp25` at 92721d2. New files only: `experiments/sumo_sweep.py`,
`traffic/car_ledger.py`, `tests/test_sumo_sweep.py`, this page.

This is the capability and its documented outputs. It does not pick the experiment matrix or the primary outcome
(Hudson's teammate does), and it does no statistics across seeds. The numbers at the end are a one-seed smoke run
that shows the runner works; they are not results.

## How a run drives (Hudson, December 11)

"the cars should be receiving a new goal point once they reach their destination. and this hsoul dbe running while
all the other cars also have it running"; "new goals should be within reasonable distance and with reasonable distance
from the exit".

Every car, hivemind or regular, drives to goal after goal for the whole run. It gets its next goal the step it
arrives. A car's goal sequence depends on the seed and its place only, so it is the same at every share and in every
arm. At 600 cars in 15 minutes the cars drove 2,573 legs and finished 1,973.

| Goal rule | Value | Switch |
| --- | --- | --- |
| Distance to a new goal, by its route | 2 to 8 km | `--goal-km 2 8` |
| Road before the first split that needs a lane change | 1,000 m + 500 m for each lane to cross, from the worst-placed lane | `--goal-notice 1000 500` |
| The goal itself, as the start of the next leg | leaves the same room before the next split, whichever way the next goal lies | same |

At 27 m/s that is 37 s before the split plus 18 s for each lane. The numbers are the route thread's (it asks for a
lane change 1,500 m + 500 m a lane before a split). The rule is `GoalRule` in `experiments/sumo_sweep.py`. It is
stricter than `traffic/goal_legs.GoalSequence`, which fell back to the least-short goal when 400 draws failed and
gave 43 of 1,219 legs a lane change with too little road (the shortest 151 m). With `GoalRule`, no goal given on the
road fell short in any run so far (`goal_rule.driven_legs_short_of_notice` in `run.json`; `check` flags it).

The first goal is the exception. It is given at the car's start place, which the scene chose, and about half the
start places (279 of 600) are nearer a split than the rule asks. The first leg starts at t = 0, inside the warm-up,
and is never a counted leg.

## What was missing and what this adds

`experiments/goal_legs_run.py --driver sumo` gave goals to the hivemind cars only, drew them with `random.sample`
(not nested across shares), had no whole-cohort ledger or J, and saved no input hashes.

| Need | Here |
| --- | --- |
| Nested share assignment, saved | `share_sweep.nested_treated` over every place; whole ranking in `assignment.json` |
| Whole-cohort ledger, J, B | `traffic/window_burden.py` unchanged: every car has goals and a trip (`burden.json`, `trips.csv`) |
| Input hashes, paired check | network, places, starts, goals, ranking, window, seed; `window_burden.paired` refuses unequal inputs |
| Braking, jerk, fuel per car | `traffic/car_ledger.py`: `car_ledger.csv`, one row per place |
| Fuel on matched trips | the fuel thread's method (`fuel-matched-v01.md` on PR 117, never merged) per place, plus per-trip figures |
| Travel time, every leg | `leg_ledger.csv`: travel time, free-flow time, delay, fuel, braking, jerk for every goal leg; `counted` marks the legs after the warm-up |
| Collisions | every step, with ids, lane, position and speeds (`run.json`: `safety.collision_details`) |
| Density, shares, seeds, arms | `--totals 600 1000 1400 --shares ... --seeds N --arms ...` |
| One layer at a time | `--arm-spec NAME=module:Class[+module:Class]` |
| Failed runs kept | `failed.json` and `cell.log` stay in the cell's folder; `check` lists them |

## Arms

| Arm | Treated cars are |
| --- | --- |
| `none` | share 0. One run per seed and car count; the base of every pair |
| `hive-off` | plain SUMO cars. No layer is built, no parameter of any car is touched |
| `hive` | `traffic.sumo_hive:SumoHive`, or `--behaviour module:Class[+module:Class]` |
| `hive-silent` | `traffic.sumo_hive:SumoHiveSilent` (windows counted, nobody helps) |
| `null-nudge` | `traffic.intent_coop:NullNudge`: one car 0.3 m/s slower for one step |
| any name | `--arm-spec wave=traffic.<module>:<Class>`, or a stack joined with `+` |

A layer is `Class(env, legs, seed)` with `tick()`, as in `goal_legs_run.py`. In the sweep every car has goals, so the
layer gets a view of the goal legs whose `hive` is the treated cars only (`legs.all_cars` is everyone;
`env.hive_treated` is the same set). The SUMO-base thread confirmed `SumoHive` reads only `hive`, `lanes_ahead`,
`count` and `out` from it.

**Hive-off is checked, not assumed.** Two checks:

1. The driver settings of every car (type, tau, accel, decel, emergency decel, min gap, speed factor, max speed, speed
   mode, lane-change mode, lcAssertive, lcStrategic, lcCooperative, lcSpeedGain) are read before the layers are built
   and at the end. `run.json` `driver_settings_changed` counts the cars that differ, hivemind and regular. A setting
   changed and restored during the run is not seen by this.
2. `check` compares each hive-off cell with its seed's share-0 cell: every trip's burden and every car's distance,
   fuel, hard brakes and jerk must be equal. It is a problem if they are not. In every run so far they were equal
   to the last digit (SUMO is deterministic for a seed).

Any setting a layer changes on a car (tau, lcAssertive, accel) is treatment. It belongs inside the layer so it shows
up in `hive` and never in `hive-off`.

## Commands

    python experiments/sumo_sweep.py plan    --totals 600 1000 1400 --shares 0 25 50 80 100 --seeds 10 --minutes 15 --jobs 14
    python experiments/sumo_sweep.py bench   --totals 600 1000 1400 --minutes 2 --jobs 3 --tag bench     # step time on this machine
    python experiments/sumo_sweep.py plan    ... --cost-from bench                                         # price a sweep with it
    python experiments/sumo_sweep.py run     --totals 600 --shares 0 80 100 --arms hive-off hive --seeds 3 --minutes 15 --jobs 14 --tag v01
    python experiments/sumo_sweep.py cell    --seed 1 --total 600 --share 80 --arm hive --minutes 3 --out outputs/sumo-sweep/x
    python experiments/sumo_sweep.py check   --tag v01 [--strict]
    python experiments/sumo_sweep.py collect --tag v01
    python experiments/sumo_sweep.py window  --tag v01 --finished 0.9

`run` skips cells that already have `run.json`, so it can be stopped and started again. `--minutes` (default 30) is
the run length and the window H from t = 0. `--measure-from` (default 120 s) is the warm-up: legs that start before it
are not counted, and the per-car window figures start there. `--legs` (default 1) only sets which goals make the trip
of the atlas's burden J; cars keep driving to new goals whatever it is.

## Output files

`outputs/sumo-sweep/<tag>/n<cars>/seed-<NN>/p<share>/<arm>/`

| File | What | Key columns |
| --- | --- | --- |
| `run.json` | everything about the cell | `arm`, `share`, `total`, `placed`, `treated`, `behaviour`, `layers`, `layer_counts`, `driver_settings_changed`, `safety` (below), `burden`, `code` (commit, dirty), `sumo_version`, `emission_class`, `ms_per_step`, `missed_splits`, `arrivals`, `sumo_collisions_total`, `sumo_teleports` |
| `burden.json` | the atlas's ledger | `J_s`, `B_s`, `J_per_request_s`, `requests`, `completed`, `waiting`, `active`, `removed`, `J_treated_s`, `J_untreated_s`, `checks`, `inputs`, `inputs_sha`, `cohort_sha` |
| `trips.csv` | one row per request (place) | `slot`, `car`, `treated`, `state`, `finished_s`, `b_s`, `origin`, `goal`, `teleported` |
| `leg_ledger.csv` | one row per goal leg of every car | `slot`, `car`, `treated`, `leg`, `status` (`arrived` / `unfinished`), `counted`, `excluded_by`, `start_t`, `end_t`, `travel_s`, `freeflow_s`, `delay_s`, `tti`, `route_m`, `distance_m`, `fuel_mg`, `l_per_100km`, `hard_brakes_3`, `hard_brakes_4_5`, `jerk_over_10`, `accel_work_m2_s2`, `peak_decel_m_s2`, `missed_splits`, `reroutes`, `lane_changes`, `first_split_notice_m`, `first_split_lanes`, `goal_edge`, `goal_pos` |
| `car_ledger.csv` | one row per car on the road | window: `steps`, `distance_m`, `fuel_mg`, `mean_speed_m_s`, `rms_accel_m_s2`, `accel_work_m2_s2`, `brake_work_m2_s2`, `hard_brakes_3`, `hard_brakes_4_5`, `jerk_over_10`, `peak_decel_m_s2`, `standing_steps`, `l_per_100km`; trip: `trip_done`, `trip_s`, `trip_m`, `trip_fuel_mg`, `trip_hard_brakes_3`, `trip_hard_brakes_4_5`, `trip_jerk_over_10`, `trip_accel_work_m2_s2`, `trip_l_per_100km` |
| `assignment.json` | the nested ranking | `ranking` (all places in order), `k`, `N`, `salt`, `seed` |
| `treated.json` | the treated places | list of `sandbox_k` |
| `bottlenecks.json` (also `bottlenecks` in `run.json`) | cars per hour through each bottleneck after the warm-up (traffic/bottleneck_flow.py) | per bottleneck: `past` (the road a car is counted on entering), `cars`, `cars_per_hour`, `hivemind_per_hour`, `regular_per_hour`, `hivemind_share`, `queued_share` (share of looks with a standing queue before it: the flow is a capacity only while that is near 1), `per_hour_by_block` (5-minute blocks) |

Bottlenecks watched (where queues stand in all-SUMO runs on baseline-v3): `i10_eb_lane_drop` (past node n15, three
lanes to two), `i10_eb_n104_through` and `i10_eb_n104_exit` (past junction n104), `san_pedro_connector` (past way
148356688), `i110_nb_funnel` (past node n129). `collect` writes them to cells.csv as `flow_<name>_per_h`,
`flow_<name>_hm_per_h`, `flow_<name>_reg_per_h`, `flow_<name>_queued`. First reading (1,000 cars, 50% av-off, seed 1,
minutes 5 to 15): lane drop 1,518 cars/h (queued 57% of the time), n104 through 1,254 and exit 624 (queued 75%),
San Pedro connector 1,422 (34%), funnel 2,574 (never queued, so not a capacity). The lane drop's two lanes pass
about 760 cars an hour each, well under what a freeway lane carries (about 2,000): the limit there is the junction
chain, not the lanes.
| `legs.csv`, `cars.csv`, `goals.json`, `samples.csv.gz` | the goal-leg log of `traffic/goal_legs.py` | `kind` is `hivemind` or `regular`; 5 s position samples of every car |
| `intent_coop*.json/csv` | the layer's own files | written by the layer |
| `failed.json`, `cell.log` | a failed cell | error and trace |

`safety` in `run.json` has `collisions`, `collision_events` (time and ids), `collision_details` (collider, victim,
type, lane, position, speeds) and three fleets, `hivemind`, `regular`, `all`, each with: `cars`, `car_steps`, `km`,
`mean_speed_m_s`, `l_per_100km`, `accel_work_per_km`, `brake_work_per_km`, `hard_brakes_3_per_1k`,
`hard_brakes_4_5_per_1k`, `jerk_over_10_per_1k` (per 1,000 car-steps), `peak_decel_m_s2`, `standing_share`,
`trips_done`, `trip_s_mean`, `trip_l_per_100km`.

`cells.csv` adds two derived whole-fleet columns per fleet (`all_`, `hm_`, `reg_`): `car_hours` (car-steps in the
measured window, in hours) and `vkm_per_h` (vehicle-km per hour of the window). They count every car, finished
trip or not. Prefer them, with `mean_speed_m_s`, `l_per_100km` and `standing_share`, over goal-leg times when queues
stand: completed legs are then a biased sample (at 2,000 cars only about 30% of legs match across arms).

Per tag: `checks.csv` (one row per cell: records add up, collisions, teleports, `same_as_share_0`, code version),
`cells.csv` (below), `window.json`.

### cells.csv

One row per finished cell: `total`, `seed`, `share`, `arm`, `J_s`, `J_per_request_s`, `completed`, `collisions`,
`teleports`, `missed_splits`, then `hm_`, `reg_` and `all_` fleet columns and counted-leg columns
(`all_legs_counted`, `all_leg_travel_s_mean`, `all_leg_delay_s_mean`, `all_leg_tti_mean`, `all_leg_l_per_100km`, ...),
then two pairings:

- `vs0_...`: the same seed's share-0 cell. `vs0_D_s_per_request`, `vs0_x`, `vs0_percent` (the atlas's D and x; positive
  is better), then for the `treated` and `untreated` places of this cell, base and cell side by side: window
  `l_per_100km`, `speed`, `hb3_per_1k`, `jerk_per_1k`, and for trips finished in both runs `trips_both`, `trip_s`,
  `trip_fuel_g`, `trip_l_per_100km`.
- `vsoff_...`: the hive-off cell of the same share, same columns. This is what the layers add at a fixed share.
- In both pairings, for `treated`, `untreated` and `all` places: `legs_both` (leg k of a place, counted and arrived
  in both runs) and, base and cell side by side, `leg_travel_s_mean`, `leg_delay_s_mean`, `leg_fuel_g`,
  `leg_l_per_100km`, `leg_hard_brakes_3_per_1k`, `leg_jerk_over_10_per_1k`. This is the travel-time and fuel score on
  matched trips.

There is no pooling over seeds and no interval. The seed is the unit; an analysis pairs within a seed and car count.

## Definitions

- **Hard braking**: car-steps (0.1 s) with SUMO's acceleration at or below the threshold. Both thresholds in use are
  logged: -3.0 m/s² (the SUMO-base plan) and -4.5 m/s² (release v1, `FleetSafety`). Pick one for a report.
- **Jerk**: car-steps where SUMO's acceleration changed by more than 10 m/s³ over one step.
- **Fuel**: SUMO's `getFuelConsumption`, mg/s, HBEFA4/PC_petrol_Euro-4 for every car, 742 g/L.
- **Counted leg**: a leg that starts after the warm-up and early enough to finish at 3 times its free-flow time before
  the run ends (`traffic/goal_legs.counts`). The cut-off does not depend on how the leg went, so slow legs are not
  dropped. A 15-minute run counts about a fifth of its finished legs, 30 minutes about 65%.
- **Matched leg**: leg k of a place has the same goal in every arm of a seed and starts where leg k-1 ended, so it is
  the same trip in two arms. Its start time differs between arms, and a faster arm reaches more legs, so only legs
  counted and arrived in both runs are compared. The route can differ after a missed split, so compare L/100 km as
  well as grams.
- **Delay**: travel time minus the car's own free-flow time on the leg's route. `tti` is their ratio.
- **Window figures** in `car_ledger.csv` run from `--measure-from` to H and cover all of a car's driving.
- **J** (`burden.json`) is the atlas's ledger on each car's first `--legs` goals from t = 0. It is kept for the
  atlas's contract; with one goal it only sees the first minutes.

## Checks done here

- `pytest tests/test_sumo_sweep.py`: 8 pass. One runs three 3-minute cells of the LA model (120 cars) and checks
  equal inputs, hive-off equal to share 0, records adding up, the treated places matching the ranking, and no goal
  on the road short of the distance or notice rule.
- Smoke, cloud container (4 cores), seed 1, 600 cars, 15 minutes, share 80, at 8f68d2c: 4 cells, 0 problems, 0 flags,
  0 collisions, 0 teleports, no goal short of notice.

| Arm | Counted legs | Mean leg time, s | Legs in both, vs hive-off | Treated leg time: off, arm | Treated leg L/100 km: off, arm | Untreated leg time: off, arm | Missed splits |
| --- | ---: | ---: | ---: | --- | --- | --- | ---: |
| none | 414 | 192.8 | | | | | 0 |
| hive-off | 414 | 192.8 | 414 | equal | equal | equal | 0 |
| null-nudge | 414 | 192.8 | 414 | 190.66, 190.67 | 6.855, 6.854 | 201.5, 201.5 | 0 |
| hive (SumoHive at 92721d2) | 413 | 195.7 | 406 | 190.6, 192.8 | 6.848, 6.833 | 201.3, 206.0 | 5 |

One seed: this shows the columns move, nothing more.

- Emergency stops (a leg's peak deceleration at or beyond -7 m/s²) in the share-0 run: 13 of 2,573 legs. 8 were on
  first legs (the start-up). The 5 on later legs had 3.5 to 5 km of notice, so they are SUMO's own and not from a
  goal given too late.
- Step time, cloud container, 100% share, `hive`, first 2 minutes, 3 runs at once: 22 ms at 600 cars, 43 ms at 1,000,
  67 ms at 1,400. Over 15 minutes at 600 cars, 4 runs at once: 32 to 34 ms. `plan` prices with the first set until
  `bench` is run on the PC, so it prices low. The cost of the per-car log alone was not measured.

## What to know before choosing the matrix

1. **Expected effects are small** (the research report: about zero fuel gain at 600 cars, low single digits at 1,000
   to 1,200; benefits grow with density and roughly with the square of the share). Resolving 1 to 3% needs paired
   seeds, and enough of them. The number has to come from the seed-to-seed spread of a pilot, which nobody has
   measured on this runner yet.
2. **Use the leg score, not J, for travel time.** With one goal per trip, J only sees the first minutes.
3. **Run 30 minutes or more.** A 15-minute run counts only about a fifth of its finished legs.
4. **The null nudge is a weak noise floor at 600 cars.** It moved the treated cars' mean leg time by 0.01 s and their fuel from
   6.855 to 6.854 L/100 km. The seed-to-seed spread is what matters, and the SUMO-base thread saw about 25% in
   hard-brake steps between two seeds.
5. **1,400 cars**: the density thread found SUMO's own cars collide there. `check` lists collisions as flags, not as
   record problems; `--strict` makes them fail.
6. Not here: inflow q, ramp share z, closures, time-space speed bins, TTC, capped drain, A = 2 rankings, intervals.
