# Early lane planning v01: hivemind cars sort into their exit lanes kilometres ahead (rules, no learning)

December 11, 2026. Kinematic SUMO, not physics. Nothing was trained. Code: `traffic/lane_plan.py`,
`tests/test_lane_plan.py`; arms in `experiments/coop_section.py` (`lanes`, `lanes-solo`) and
`experiments/share_sweep.py` (`hive-lanes`, `hive-lanes-solo`, not in the default arms). Design and test plan: the
Claude Doc "Early lane planning v01: design and test plan".

**Status: built and unit-tested; paused for measurement.** On December 11 the user put new features behind base-driver parity with SUMO (speed, braking, fuel): building may continue, but measuring and tuning wait until the parity fixes merge, since they change the driver this layer was tuned against. Nothing below is a result.

## Hypothesis, stated before any run

At 50 to 100% policy share on the full network, route layer + cooperation + early lane planning has fewer missed
splits per needed split, and less lost time per goal leg, than route layer + cooperation alone, with zero
collisions and hard braking and jerk at most 1.1 times the baseline.

## What it does

A lane-command layer in front of the route layer (`LanePlanGuard`, a `RouteGuard`). Toward each deadline (the end
of the way by which the car's next route lane changes must be made) there are two phases:

| Phase | When | What the car does | Speed |
| --- | --- | --- | --- |
| settle | deadline beyond the route layer's window, within 6 km | moves one lane toward its assigned lane, only when the environment's mask already allows it and the new gaps are roomy (2.5 s to the new leader, 4 s if it is over 1 m/s slower; 2 s to the new follower); asked for at 2 decisions in a row; at most once per 15 s | untouched |
| commit | inside the route layer's window (1.5 km + 0.5 km a change) | route layer and cooperation exactly as before | route layer, cooperation |

- A settle move never raises the car's lane changes over the 6 km ahead nor over the route layer's 3 km
  (`FarLanes`, the route layer's cost table with a longer look-ahead). A driver's own change that would raise them
  over the 6 km is cancelled (`far_vetoed`).
- **Lane rule** (`assign`, pure, order-free): the car and the hivemind cars it hears on its way within 300 m, soonest
  deadline first. Each is given the lane one step toward its deadline's lanes unless 3 cars are already given it
  (then it holds). A car with no deadline within 3 km, in the lane that a sooner exit behind it is given, is given a
  lane away from it (vacate).
- **Radio** (`shared`): each policy car sends `lane_plan` every 1 s on `traffic/hivemind_channel.Channel` (250 m,
  one step delay): way, index, pos_m, speed, deadline_m, changes, side, t. Dropped after 2 s. `solo` hears nothing;
  the sweep's radio-off flag makes `shared` act as `solo`. SUMO's cars never send or hear.
- Each run writes `lane_plan.json` (counts, channel counts, every settle move with its new leader and follower).

## How to run it

    # ramp scene, far start so the settle phase has room (debugging and tuning only)
    python experiments/coop_section.py --arms --which on lanes-solo lanes --seeds 1 2 3 4 5 6 \
        --seconds 150 --near 2600 --metres 1500 --out outputs/lane-plan/section
    # full network, one arm
    python experiments/goal_legs_run.py --driver policy --driver-hook traffic.lane_plan:install_shared \
        --behaviour traffic.intent_coop:IntentCoopPolicy --total 600 --share 80 --seed 1 --out outputs/lane-plan/x
    # (install_solo for the radio-off planner; traffic.intent_coop:install for the baseline)
    # share sweep
    python experiments/share_sweep.py cell --seed 1 --share 80 --arm hive-lanes --out outputs/share-sweep/x

## Measured

Smoke runs only, on the integration branch at 0d2e425, before the parity fixes. Not results.

- **Ramp scene** (`coop_section.py`, far start, 20 policy cars, 150 s, seeds 1 to 6; arms `on` = route layer +
  cooperation, `lanes-solo`, `lanes`): 0 collisions and 0 teleports in all 18 runs. Missed splits 2, 3, 3 (the scene
  has one split; too easy to test misses). Lost time 3,123 / 2,965 / 2,897 s (lanes lower in 4 of 6 seeds). Hard
  braking 246 / 185 / 200 car-steps. **Jerk over 10 m/s^3: 24 / 54 / 59 car-steps, about 2.5 times: fails the mark.**
  `lanes` and `lanes-solo` drove identically in 4 of 6 seeds: the shared part did not matter here.
- **Where the jerk is** (seed 1 traced): 7 of 14 jerk events were the moving car within 6 s after a settle move,
  stepping from 0 to +2 m/s^2 in one 0.1 s step; none of the hard-braking events were near a move. An acceleration
  ease-in after a settle move (`EASE_IN_S`, `RISE_M_S3`) was added: it fired 25 times in seed 1, yet jerk was
  unchanged (14, and 19 in seed 2). So the step comes from downstream of the driver's request (the environment's
  acceleration handling around a lane change), not from the request; not traced further. The ease-in is kept for
  now; re-check after parity.
- **Full network, no warm-up** (300 cars, 80%, seed 1, 2 min): 0 collisions; missed splits 8 / 9 / 9. **All misses
  were start-up artefacts**: every one was leg 0, a car placed at t = 0 within 51 to 540 m of a split needing 2
  lane changes; no later leg missed in any arm. Runs that measure misses need a warm-up of 60 s or more and count
  only legs started after it. Short runs also overcount an early layer's lane changes (its changes fall inside the
  window, the baseline's later ones outside it).
- A full-network run with 60 s warm-up was stopped unfinished at the pause.

## Next, after the parity fixes merge

1. Trace the post-move acceleration step in the environment and fix it there or in this layer; target jerk no worse
   than `on`.
2. Full network, 60 s warm-up, 600 cars, 50/80/100%, 5 paired seeds, arms `hive` / `hive-lanes-solo` /
   `hive-lanes`, on the 16-core workstation; pass marks as in the design doc.
3. If `hive-lanes` equals `hive-lanes-solo`, drop the radio part.
