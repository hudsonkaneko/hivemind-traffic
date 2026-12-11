# Integration test branch v01: goal legs, route layer, cooperation and share sweep together

December 11, 2026. Branch `claude/project-thread-4p1z0m`, from `2026-12-03-la-live-loop` (0ec9209). **A test
branch that runs like the final version, not results.** One seed, three minutes per cell: enough to show every
switch works and nothing collides, far too little to say whether cooperation helps.

## What is merged, in order

| Order | PR | Branch (head merged) | What it adds |
| --- | --- | --- | --- |
| 1 | 115 | `claude/project-thread-todnd7` (f5b4a54) | goal legs, travel time to goal, missed splits, goal notice (1,000 m + 500 m a lane) |
| 2 | 117 | `claude/project-thread-7oe3cz` (853b188) | route layer for the policy cars: one car per step may claim a lane at a place; of two level cars that need each other's lane, one pulls ahead and one eases |
| 3 | 116 | `claude/project-thread-uicn80` (4269c95) | intent cooperation for policy cars: off / communication off / on; helpers re-chosen at every decision; helper-cost metrics |
| 4 | 118 | `claude/project-thread-f67q1t` (a7c8105) | share sweep runner, fixed-window J, pilot and full presets; radio-off arm uses `IntentCoopPolicySilent` |
| 5 | 120 | `claude/project-thread-eif6zd` (a651aaf) | quiet mode: per-car debug log and unread report copies off in sweep cells (`--verbose` keeps them); driving byte-identical |
| 6 | 121 | `claude/project-thread-sj9d90` (c5763af, ab62b7b, f35a819, 0f793a3; cherry-picked) | scale speed-ups (byte-identical) and lane claims: a policy car does not move into a lane another policy car is moving into beside it |
| 7 | 117 | `claude/project-thread-7oe3cz` (49b8499) | `traffic/opening_gap.py`: a softer following bound when the gap ahead is opening (route thread's hard-braking fix). **Off by default**; `--soft-following` on `smoke`, `pilot`, `full` turns it on. Hudson's call |

Conflicts: `documentation/CHANGELOG.md` (entries kept) and `experiments/share_sweep.py` (118's radio-off class, 120's
quiet mode and this branch's safety counts kept together). Hivemind cars are the policy cars only
(the sandbox's rule driver with the route layer); SUMO's cars are plain traffic and never cooperate. The learned
policy is not used.

## Added on this branch

- `traffic/sweep_safety.py`: every car, every step: SUMO's colliding-vehicle list (ids and times kept), hard
  braking (≤ −4.5 m/s²) and jerk (> 10 m/s³), split into hivemind and regular cars, per 1,000 car-steps. In each
  cell's `run.json` under `safety`, beside `policy_car_log` (the sandbox's own policy-car log: overrides, refused
  lane changes, acceleration and jerk percentiles).
- `share_sweep.py check --tag T`: for every cell, the records add up (trips.csv rows = requests; finished + on road
  + waiting + removed = requests; finished trips = burden.json = arrived last legs in legs.csv; treated cars as
  drawn; J matches its parts), and 0 collisions, 0 teleports, 0 reroute failures. Writes `checks.csv`; exits 1 on
  any problem.
- `share_sweep.py smoke`: the integration test in one command (below).
- Arm `plain` (not a sweep arm): the sandbox's rule driver exactly as shipped, no route layer, no cooperation. The
  smoke runs it as the safety reference.
- The share sweep passes 115's goal-notice setting through to its per-place goal sequences.
- **Collision fix** in `traffic/i110_policy_interface.LaneGraph.neighbor` (the environment's neighbour scan): a car
  exactly level with ego was skipped as neither front nor rear when float noise made its distance −1e−12, so the
  lane-change mask opened beside it. Two policy cars (agent_57, agent_34) drove level for 4 s, each needing the
  other's lane, and side-collided at 39.9 s in the 25% rule and hive-quiet cells. Now a car within 1 µm counts.
  The route thread's tie-break (853b188) also stops two such cars staying level.
- In quiet mode `policy_car_log` is empty (no per-car log); `safety` (FleetSafety) is the source for hard braking
  and jerk of every car either way.

## How to run

Setup (once): `pip install -r requirements-ci.txt libsumo==1.27.1` (SUMO, traci, libsumo and the CPU `torch` the
sandbox's environment imports all come from pip).

**The integration test, one command** (about 40 minutes on 4 cores):

    python experiments/share_sweep.py smoke --jobs 4

One seed, 300 cars, shares 0 / 25 / 50, arms `rule`, `hive`, `hive-quiet` and `plain`, 3 simulated minutes,
1-leg trips, then `check`. Output in `outputs/share-sweep/smoke/` (`checks.csv`, `cells.csv`, `summary.csv`, and
per cell `run.json`, `trips.csv`, `legs.csv`, `cars.csv`). `--seeds`, `--shares`, `--total`, `--minutes` override.

**The experiments, later, one command each** (not run here; see share-sweep-v01.md for cost):

    python experiments/share_sweep.py pilot --jobs N      # 10 seeds, shares 0/25/50, 600 cars, H from share 0
    python experiments/share_sweep.py full  --jobs N      # adds share 100
    python experiments/share_sweep.py check --tag pilot   # the same records and safety checks on the pilot

Add `--soft-following` to `smoke`, `pilot` or `full` to turn on the route thread's softer following bound
(traffic/opening_gap.py, documentation/hard-braking-v01.md; off by default). Checked here only that it runs: one
1-minute cell at 25%, hive arm, 0 collisions, records add up.

The three cooperation switches, as named in the cooperation thread and in the sweep:

| Cooperation | share_sweep arm | goal_legs_run.py (`--driver policy --driver-hook traffic.intent_coop:install`) |
| --- | --- | --- |
| off (route layer alone) | `rule` | `--behaviour none` |
| communication off | `hive-quiet` | `--behaviour traffic.intent_coop:IntentCoopPolicySilent` |
| on | `hive` | `--behaviour traffic.intent_coop:IntentCoopPolicy` |

In the sweep the `hive` arm also turns on the sandbox's own merge calls and 0.6 s close following, and
`hive-quiet` drops every message, so close following falls back to 1.5 s.

## High-density safety check (scale_bench, seed 1, 1 simulated minute, branch with every merge)

| Cars | Policy share | Arm | Contacts | Teleports | Policy hard brake / 1,000 car-steps | SUMO hard brake / 1,000 car-steps | Note |
| ---: | ---: | --- | ---: | ---: | ---: | ---: | --- |
| 600 | 50% (300 policy cars) | hive | 0 | 0 | 1.13 | 0.54 | |
| 1,000 | 100% (885 policy cars placed) | hive | 0 | 0 | 0.51 | 0 | one policy car stood 39 s, not traced |

## Smoke results (seed 1, 300 cars, 3 minutes; descriptive only)

Final run on the branch head after every merge above (with and without 121 the nine cells drive identically: at
300 cars no lane claim was needed). Hard braking: car-steps at or below −4.5 m/s²; jerk:
car-steps above 10 m/s³; both per 1,000 car-steps. HM = hivemind (policy) cars, Reg = SUMO's regular cars.
`check`: 9 cells, 0 problems (records add up, 0 collisions, 0 teleports, 0 reroute failures).

| Share | Arm | Policy cars | Collisions | HM hard brake | HM jerk | Reg hard brake | Reg jerk | Missed splits | Trips done (of 300) | Coop asks / agreed | D s/request |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |
| 0 | (none) | 0 | 0 | | | 0.55 | 2.16 | 0 | 97 | | 0 |
| 25 | plain | 75 | 0 | 1.36 | 0.87 | 0.39 | 1.81 | 50 | 80 | | −2.22 |
| 25 | rule (coop off) | 75 | 0 | 1.49 | 1.27 | 0.54 | 2.07 | 17 | 83 | | −2.13 |
| 25 | hive-quiet (comm off) | 75 | 0 | 1.20 | 1.08 | 0.53 | 2.03 | 15 | 82 | 35 / 0 | −1.90 |
| 25 | hive (coop on) | 75 | 0 | 1.36 | 1.12 | 0.55 | 2.09 | 16 | 83 | 27 / 22 | −1.94 |
| 50 | plain | 150 | 0 | 0.95 | 0.64 | 0.34 | 1.70 | 81 | 68 | | −3.88 |
| 50 | rule (coop off) | 150 | 0 | 1.08 | 0.86 | 0.41 | 1.86 | 22 | 72 | | −3.42 |
| 50 | hive-quiet (comm off) | 150 | 0 | 1.03 | 0.88 | 0.52 | 2.11 | 23 | 72 | 51 / 0 | −3.52 |
| 50 | hive (coop on) | 150 | 0 | 1.08 | 0.89 | 0.52 | 2.20 | 24 | 67 | 49 / 54 | −3.66 |

Peak deceleration of a policy car: −4.5 to −5.05 m/s² in every arm. A SUMO car reached its emergency −9 m/s² once
in some arms (hive and rule at 25%, hive at 50%) and not at share 0; a single event each, not traced.

1. **Safe.** 0 collisions and 0 teleports in all 9 cells (the earlier run's one contact is fixed, above).
2. **The route layer works.** Missed splits 50 → 17 (25%) and 81 → 22 (50%) against the plain rule driver.
3. **Cooperation shows no effect on this seed.** On vs off: missed splits 16 vs 17 and 24 vs 22, trips done 83 vs 83
   and 67 vs 72. One seed of three minutes cannot settle it either way; the pilot can.
4. **Hard braking is now close to the plain driver's.** 1.2 to 1.5 vs 1.36 at 25%, 1.03 to 1.08 vs 0.95 at 50%
   (the first run, before the tie-break and the newer cooperation, had 1.7 vs 1.3 and 1.3 vs 0.6). The earlier trace
   found the events mostly SUMO cars cutting in ahead of a policy car, none from a layer's own command (the route
   layer eases at most −2 m/s², the cooperation layer at most −1).
5. **Regular traffic.** SUMO's cars brake hard 0.39 to 0.55 per 1,000 car-steps with hivemind cars on the road
   against 0.55 with none. Policy cars are smoother than SUMO's (jerk 0.6 to 1.3 vs 1.7 to 2.2).

## Known limits

- One seed and three minutes: no difference between arms here is evidence for or against cooperation.
- Two `tests/test_la_sandbox.py` tests need `torch`; they pass once it is installed. 78 tests of the merged parts
  pass (`tests/test_goal_legs.py`, `test_intent_coop.py`, `test_share_sweep.py`, `test_route_guard.py`, `test_quiet_mode.py`,
  `test_la_sandbox.py`).
- `policy_car_log.safety_override_share` counts refused lane changes as overrides (the car log's definition), so it
  is far higher with the route layer, which asks for many changes. It is not braking.
