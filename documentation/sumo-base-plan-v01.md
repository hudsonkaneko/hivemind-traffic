# Hivemind on SUMO's driver: plan v01 (Dec 11 to Mon Dec 14, 2026)

Hudson, Dec 11: "yes put everything into the sumo build. additionally make a plan for it". Deadline Monday Dec 14.

## What changes

Every hivemind car is one of SUMO's own IDM drivers. The hivemind layers only send SUMO commands: speed wishes
(`setSpeed`, which SUMO caps at its safe speed), routes (`setRoute`), and per-car driver settings (`setTau`, lane-change
parameters). The old per-car Python driver (ramp_driver, hivemind_driver) is no longer used. Code goes in
`traffic/sumo_hive.py` and runs through `experiments/goal_legs_run.py --driver sumo --behaviour traffic.sumo_hive:...`.
Branch `claude/project-thread-wubp25`. Nothing gets merged without Hudson.

Why: measured step time, 1-minute runs, seed 1, 4-core container:

| Cars | Old policy driver | SUMO base + route + cooperation | Gain |
| --- | --- | --- | --- |
| 600, 50% share | ~1.3 s | 30 ms | ~40x |
| 600, 100% | 2.7 s | 41 ms | ~65x |
| 2,000, 100% | 9.9 s | 155 ms | ~60x |

## Acceptance bar (every milestone)

- **Zero collisions** (`sumo_collisions_total`), plus 10-minute-or-longer runs that cover the ramp junctions. The
  release v1 run had a junction collision at 174 s, which a 2-minute smoke would have missed.
- **Hard braking and jerk no higher than the cooperation-off arm.** Measured as car-steps below -3 m/s² and above
  10 m/s³ for hivemind cars, and separately for regular cars. "No higher" means within the seed-to-seed spread, using
  the null-nudge arm as the noise floor.
- **Shares of 80% and 100%**, with 25% and 50% added for the sweep.
- **Before/after numbers**: layer on against layer off, same seeds, same goal sequences.
- **Fuel on matched trips** from the first version on, using the fuel thread's method (PR 117,
  `documentation/fuel-matched-v01.md`). Hudson's minimum: hivemind cars are more fuel-efficient than SUMO cars.

Smokes (3 minutes, 600 cars) run in the cloud. Validation runs (10 to 15 minutes, 3 or more seeds) run on Hudson's PC,
with his approval there.

## Where it stands (Dec 11, evening)

- Route following and intent cooperation already run on SUMO (`IntentCoop`), with 0 collisions in every run so far.
- **The hard braking in gap-opening helps is traced.** 600 cars, 100% share, 3 minutes, seed 1. Hivemind hard-brake
  steps: cooperation off 2,310; original layer 2,897 (+25%).
  1. Cause 1 (fixed in `SumoHive`): a helper's speed wish jumped to the leader's speed in one step, so SUMO braked
     at full deceleration (up to 5 m/s²). With every wish rate-limited to 1 m/s², commanded hard brakes fell to 3.
  2. Cause 2 (open): the rest of the extra braking is SUMO's own response to the lane changes the layer sets up:
     cars inside a job (491 steps), cars behind a job car (268 + 66), and cars just after a job (175). Askers take
     holes at SUMO's minimum safe gap (hivemind cars carry `lcAssertive` 1.5) and their followers brake. Fix:
     M1 below.
- Missed splits: 5 with the layer on, 0 with it off, in this one seed. This needs more seeds before it means
  anything, but it is a warning sign.

## Milestones

| # | When | What | What it proves | Validation |
| --- | --- | --- | --- | --- |
| M1 | Fri night to Sat AM | **Cooperation that doesn't hurt.** Hivemind askers accept only comfortable gaps (`lcAssertive` ≤ 1 per car, hole sized from the follower's braking, asker waits for the hole). Helpers ease off earlier and release gently. Remove SUMO's cooperative braking for hivemind cars where the layer already helps. Add matched-trip fuel. | Cooperation works on SUMO without breaking the bar | 600 cars, 80% and 100%, 3 seeds, 10 min: 0 collisions, hard braking and jerk ≤ off arm, missed splits ≤ off, fuel reported |
| M2 | Sat | **Per-car guard (Hudson's ask).** SUMO's speed-mode and lane-change safety go off for one car only while it is in a manoeuvre (forced merge, tight following, a gap request). The rule guard ported from the environment's acceleration bound stands in for them. Junction right-of-way stays on at all times. | Whether manoeuvres the SUMO checks block (forced changes, closer gaps) can be done safely | Against all-on at the same seeds: collisions, hard braking, jerk, and step-time cost of the guard. **Gate:** keep it only if it is no worse than all-on. Otherwise SUMO safety stays on |
| M3 | Sat | **Close following.** Port chain formation (its branch) onto `SumoHive`: chained followers get a short `setTau`, approach gently, and leave gently. Closer than SUMO's safe gap only if M2 passed. | Platoons on SUMO without cost to regular traffic | 80% and 100%: chain share and length, regular speed and hard braking vs off, 0 collisions |
| M4 | Sun | **Cooperative ramp merging.** The ramp car picks a slot early (ramp_driver's slot choice, run only for cars within 250 m of a merge) and steers its speed to it with wishes. Hivemind cars on the main line ease off for the slot. SUMO's junction logic stays in charge of right-of-way. | Merges smoother than SUMO's zipper alone | 10-15 min runs centred on the ramp junctions: merge hard braking and stops vs off, 0 collisions |
| M5 | Sun | **Wave smoothing and early lane planning.** Port `wave_smooth.py` to rate-limited speed wishes. Early lane planning becomes per-car `lcStrategic` / `lcLookaheadLeft` plus route_guard's start distances. | Fuel and jerk gains come from the hivemind layer, not from parity | Fuel on matched trips, jerk, speed vs off; missed splits |
| M6 | Sun night | **Live Isaac hook.** `experiments/live_traffic_server.py` gets `--behaviour` for the la-sandbox scene (hivemind = SUMO cars + layers). The pose stream is unchanged. | Live view at 600 cars, near real time | Step time at 600 and 2,000 cars on the PC; viewer connects |
| M7 | Mon | **Full sweep and report.** Shares 0/25/50/80/100, layers on/off and one at a time, 3+ seeds, 15 min, 600 cars (2,000 for timing). Draft PR. | The deliverable | All bar metrics in one table, before/after |

## Ported from the old stack

| Layer | On SUMO base |
| --- | --- |
| Route / GPS | `GoalLegs` routes plus SUMO's strategic lane changes (already working) |
| Intent cooperation | `IntentCoop`, rate-limited (`SumoHive`), then M1 |
| Chain formation / close following | M3 |
| Ramp merging | ramp_driver slot choice only, as wishes (M4). Its IDM and guard terms are dropped |
| Wave smoothing | `wave_smooth.py`, as wishes (M5) |
| Early lane planning | lane-change parameters plus route_guard distances (M5) |
| Rule guard during manoeuvres | M2, behind a gate |
| Live Isaac server | M6 |

## Biggest risks

1. **The layer makes things worse than plain SUMO.** SUMO cars already drive steadily. Today the cooperation layer
   adds about 25-35% hard braking, and the fuel thread found that gap seeking alone cost about 3% fuel. If M1 cannot
   reach parity, cooperation ships switched down (fewer, larger holes) and the report says so.
2. **Fuel minimum.** Hivemind cars equal to SUMO cars give fuel parity by construction. Beating it has to come from
   wave smoothing and early planning, or from a calmer hivemind driver setting (lower accel). The setting would be
   a stated design choice in the report, not hidden.
3. **Guard off means collisions.** With all checks off: 1 collision and 1.8x hard braking (chain formation v1).
   The release v1 junction collision shows the old guard has gaps at junctions. Hence M2's gate and junction
   right-of-way kept on.
4. **Zero collisions looks trivial** with SUMO safety on. The report should lead with hard braking, jerk, fuel,
   delay and split misses, not collisions.
5. **Noise.** Any change perturbs a chaotic run. Every comparison needs paired seeds and the null-nudge spread.

## If Monday is at risk, cut in this order

1. Wave smoothing (M5, smoothing part)
2. Per-car guard (M2): SUMO safety stays on everywhere
3. Ramp-merge port (M4): SUMO's zipper does merges
4. Close following below SUMO's safe gap (M3 keeps chains at SUMO's gap)

Never cut: M1 (cooperation within the bar, fuel measured), M6 (live hook), M7 (validation at 80%+).
