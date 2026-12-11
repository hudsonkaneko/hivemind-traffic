# Integration test branch v01: goal legs, route layer, cooperation and share sweep together

December 11, 2026. Branch `claude/project-thread-4p1z0m`, from `2026-12-03-la-live-loop` (0ec9209). **A test
branch that runs like the final version, not results.** One seed, three minutes per cell: enough to show every
switch works and nothing collides, far too little to say whether cooperation helps.

## What is merged, in order

| Order | PR | Branch (head merged) | What it adds |
| --- | --- | --- | --- |
| 1 | 115 | `claude/project-thread-todnd7` (6709211) | goal legs, travel time to goal, missed splits, goal notice |
| 2 | 117 | `claude/project-thread-7oe3cz` (4067916) | route layer for the policy cars, incl. the same-lane fix (one car per step may claim a lane at a place) |
| 3 | 116 | `claude/project-thread-uicn80` (9f6ed48) | intent cooperation for policy cars: off / communication off / on |
| 4 | 118 | `claude/project-thread-f67q1t` (2d7dccc) | share sweep runner, fixed-window J, pilot and full presets |

Only `documentation/CHANGELOG.md` conflicted (entries kept, newest first). Hivemind cars are the policy cars only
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
- The share sweep passes 115's new goal-notice setting through to its per-place goal sequences.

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

The three cooperation switches, as named in the cooperation thread and in the sweep:

| Cooperation | share_sweep arm | goal_legs_run.py (`--driver policy --driver-hook traffic.intent_coop:install`) |
| --- | --- | --- |
| off (route layer alone) | `rule` | `--behaviour none` |
| communication off | `hive-quiet` | `--behaviour traffic.intent_coop:IntentCoopPolicySilent` |
| on | `hive` | `--behaviour traffic.intent_coop:IntentCoopPolicy` |

In the sweep the `hive` arm also turns on the sandbox's own merge calls and 0.6 s close following, and
`hive-quiet` drops every message, so close following falls back to 1.5 s.

## Smoke results (seed 1, 300 cars, 3 minutes; descriptive only)

Hard braking: car-steps at or below −4.5 m/s²; jerk: car-steps above 10 m/s³; both per 1,000 car-steps. HM =
hivemind (policy) cars, Reg = SUMO's regular cars. `check`: every cell's records add up, 0 problems.

| Share | Arm | Policy cars | Collisions | Teleports | HM hard brake | HM jerk | Reg hard brake | Reg jerk | Missed splits | Trips done (of 300) | D s/request |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 | (none) | 0 | 0 | 0 | | | 0.63 | 2.38 | 0 | 102 | 0 |
| 25 | plain | 75 | 0 | 0 | 1.28 | 0.91 | 0.62 | 2.30 | 52 | 90 | −1.56 |
| 25 | rule (coop off) | 75 | 0 | 0 | 1.71 | 1.24 | 0.81 | 2.62 | 20 | 91 | −1.42 |
| 25 | hive-quiet (comm off) | 75 | 0 | 0 | 1.39 | 1.07 | 0.69 | 2.45 | 21 | 90 | −1.43 |
| 25 | hive (coop on) | 75 | 0 | 0 | 1.73 | 1.21 | 0.53 | 2.21 | 22 | 87 | −1.74 |
| 50 | plain | 150 | 0 | 0 | 0.64 | 0.54 | 0.57 | 2.06 | 97 | 74 | −4.23 |
| 50 | rule (coop off) | 150 | 0 | 0 | 1.26 | 0.95 | 0.34 | 2.05 | 42 | 83 | −3.15 |
| 50 | hive-quiet (comm off) | 150 | 0 | 0 | 1.00 | 0.82 | 0.43 | 2.11 | 43 | 83 | −3.08 |
| 50 | hive (coop on) | 150 | 0 | 0 | 1.18 | 1.14 | 0.37 | 2.22 | 40 | 80 | −3.31 |

Cooperation asks / agreed: hive 30 / 33 at 25%, 60 / 56 at 50%; hive-quiet asks 32 and 59, agreed 0 (nobody hears,
as it should). Hive radio: 20,410 messages sent at 25%; hive-quiet: every one silenced. Peak deceleration of a policy
car −4.5 to −5.4 m/s² in every arm.

What the numbers say, and what they do not:

1. **Safe.** 0 collisions and 0 teleports in all 9 cells, hivemind and regular cars alike.
2. **The route layer works.** Missed splits fall from 52 to 20 (25%) and 97 to 42 (50%) against the plain rule
   driver, and more trips finish at 50% (83 vs 74).
3. **Cooperation shows no effect on this seed.** On vs off: missed splits 22 vs 20 and 40 vs 42, trips done 87 vs
   91 and 80 vs 83, D slightly worse with it on. The cooperation thread found the same; one seed of three minutes
   cannot settle it either way, the pilot can.
4. **Hard braking is higher with the route layer than with the plain driver** (1.7 vs 1.3 at 25%, 1.3 vs 0.6 at
   50%), not higher with cooperation on than off. Traced car by car (25% rule arm, first 75 s, 21 events): most are
   a SUMO car changing lane into the gap ahead of a policy car (2 to 5 m left; the environment's ceiling then forces
   −4.5), the rest SUMO's own braking of the policy car under a mild request. No event came from the route or
   cooperation layer's own command (the route layer eases at most −2 m/s², the cooperation layer at most −1). A
   policy car that changes lane more meets more of these cut-ins. Passed to the route thread; not changed here.
5. **Regular traffic is not made worse.** SUMO's cars brake hard 0.34 to 0.81 per 1,000 car-steps with hivemind cars
   on the road, against 0.63 with none. Policy cars are smoother than SUMO's (jerk 0.5 to 1.2 vs 2.0 to 2.6).

## Known limits

- One seed and three minutes: no difference between arms here is evidence for or against cooperation.
- Two `tests/test_la_sandbox.py` tests need `torch`; they pass once it is installed. 70 tests of the merged parts
  pass (`tests/test_goal_legs.py`, `test_intent_coop.py`, `test_share_sweep.py`, `test_route_guard.py`,
  `test_la_sandbox.py`).
- `policy_car_log.safety_override_share` counts refused lane changes as overrides (the car log's definition), so it
  is far higher with the route layer, which asks for many changes. It is not braking.
