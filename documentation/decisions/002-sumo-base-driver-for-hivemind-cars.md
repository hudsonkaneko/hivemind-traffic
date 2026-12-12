# ADR 002: SUMO's own driver as the base driver for hivemind cars

Date: December 11, 2026 (America/Los_Angeles). Status: **accepted** (Hudson, December 11, 2026, about 11:08 AM PT).
The build on the new base is in progress and is due Monday, December 14, 2026. Nothing in this record is a result
of the new stack. It records why the base driver changed, what was measured before the change, and what the
change gives up.

Links to code and documents on branches that are not merged are pinned to commits, so they stay valid when those
branches move. "Policy cars" or "hivemind cars" are the cars the project controls; "SUMO cars" are SUMO's own
background traffic.

## 1. Decision

1. Hivemind cars use SUMO's own car-following and lane-change models (the same model family as the background
   traffic) for longitudinal and lateral control.
2. The hivemind behaviour sits on top as layers that adjust SUMO through TraCI (speed requests, routes, lane-change
   requests, per-car time gap):
   - route layer (GPS): goal routes through `setRoute` and SUMO's strategic lane changes;
   - cooperation layer: intent sharing and gap requests (`traffic/intent_coop.py`);
   - to be ported: close following (chains), cooperative ramp merging, wave smoothing, early lane planning.
3. Where a manoeuvre needs more than SUMO's safety checks allow (a forced lane change, a gap tighter than SUMO's
   safe gap, a planned ramp slot), SUMO's checks are switched off **for that car and only for the duration of the
   manoeuvre**, with the rule driver's guard ported to stand in for them. SUMO's checks stay on otherwise.
4. The custom rule-based driver (`traffic/v15_rule_expert.py`, `traffic/ramp_driver.py` and the layers on it) is no
   longer the base for data collection. Its code, documents and measurements are kept as they are.

## 2. Background: how the base driver got here

1. The project began as a reinforcement-learning policy (PPO/MAPPO on SUMO and GPUDrive scenes; for example
   [highway-flow-rl-v01](../highway-flow-rl-v01.md), [hivemind-mappo-plan-v01](../hivemind-mappo-plan-v01.md)).
2. The cooperative track moved to a scripted driver: `rule:hivemind-v05` became the track's driver
   ([hivemind-mappo-analysis-v02](../hivemind-mappo-analysis-v02.md), December 1, 2026), with a route layer and a
   cooperation layer on top of it.
3. A last check of whether RL could add something on top of the rule driver found little headroom in the decisions
   an RL "picker" would choose among, and its training stage was not started
   ([rl-picker-stage0-v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/59f36993d95da72cd2dc3208205a077bead894f4/documentation/rl-picker-stage0-v01.md),
   branch `2026-12-10-rl-hivemind-picker`, commit `59f3699`). RL was then dropped from the plan.
4. The data plan for the paper needs on the order of 1,000 runs per variable (Hudson, December 11, 2026) and a
   3D view in Isaac Sim that works live, not only as a replay. Both put a hard requirement on simulation speed.
5. Hudson's acceptance bar for the driving: zero collisions, minimal hard braking and jerk, cooperation tested in
   mixed traffic at 80% policy share and above, and before/after numbers for any claimed gain.

## 3. Why the rule driver was replaced

### 3.1 One baseline for every car makes the comparison clean (main reason)

1. The paper compares hivemind cars with plain cars in the same traffic. With the rule driver, hivemind cars and
   SUMO cars had **two different base drivers**, so any difference in speed, fuel, braking or travel time mixed two
   effects: the hivemind layer, and the gap between the rule driver and SUMO's driver. Section 3.2 shows that gap
   was large (up to 10 mph slower and 2 to 13% more fuel on matched trips) and that it came from the base driver,
   not from cooperation.
2. With every car on SUMO's driver, a hivemind car with its layers switched off is the same driver as a plain car.
   Any measured difference between hivemind and plain cars, or between cooperation on and off, can then be
   attributed to the hivemind layer alone.
3. This is the same fact as Consequence 1 in section 5, seen from the other side: parity and collision-freedom of the
   base come largely by construction, which removes the base driver as a confound and leaves the hivemind layer as
   the only thing being tested.

### 3.2 It could not reach parity with SUMO on speed without using more fuel

Source: [policy-speed-parity-v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/940e4aa8ad952fab22b821b0f124cfdf778e3200/documentation/policy-speed-parity-v01.md)
(branch `claude/project-thread-du0y66`, commit `940e4aa`).

Method: share-sweep cells, LA loop, seed 1, 600 cars, 50% share, 3 simulated minutes. The comparison is **the same
300 place slots** (same places, goals and seed) driven by SUMO in a share-0 run and by the policy. Fuel is SUMO's own
model (default emission class) from t = 60 s on. "Accel work" is the integral of positive a·v per km.

| Base driver | mph | L/100 km | Fuel vs SUMO | Accel work per km | Hard brakes per 1k car-steps |
|---|---:|---:|---:|---:|---:|
| SUMO-driven (reference) | 51.5 | 6.55 | - | 51 | - |
| Rule driver, video configuration, before the far-merge fix | 41.6 | - | - | - | 1.17 |
| Same, with the far-merge 45 mph cap fixed (`6eedbc7`) | 45.3 | 6.86 | +4.7% | 190 | 1.27 |
| Best speed variant (open-road target, pace rule off) | 47.3 | 7.37 | +12.5% | 258 | 1.65 |

(Fuel percentages are computed here from the table in the source. The source has all seven variants; every one
uses more fuel than the SUMO-driven reference, from +4.7% to +12.5%.)

1. The gap is real and sits in the base driver. Stepping through the arms on the same slots: plain rule driver
   43.9 mph, plus route layer 42.8, plus hive calls and close following 41.6, plus intent cooperation 41.6. The
   cooperation layer itself costs almost no speed.
2. Two speed limits were found and addressed: a merge kilometres ahead capping the target at 45 mph (fixed in
   `6eedbc7`, +3.7 mph, shipped in release v1), and the ramp driver's pace rule, which caps a car at the slowest
   car within 420 m with a 45.9 mph floor cap (it was the lowest term in 44% of decisions).
3. Loosening the pace rule or replacing the training-era target on the open road buys 1 to 2 mph but costs fuel and
   hard braking. **Policy cars do about 4 to 5 times SUMO's acceleration work per km**: the driver oscillates around
   its target speed.
4. A separate matched fuel measurement at 80% share (seed 1, 300 matched cars; route-following thread, draft
   [PR 117](https://github.com/hudsonkaneko/hivemind-traffic/pull/117), not yet written into a document) gives the
   same picture: SUMO-driven 6.68 L/100 km at 24.0 m/s; rule driver 6.84 (+2.4%) at 21.5 m/s; with the route layer
   7.04 (+5.4%) at 21.0 m/s; open-road free target 6.92 L with 164 accel work per km against SUMO's 36.
5. **The root cause of the oscillation was not established before the work stopped.** Removing the training-era
   (v14) speed target on the open road did not remove it. The parity record notes a following-law overshoot found
   by the route/braking thread and names the curve cap (2.5 m/s² lateral, binding on about 20% of the network; SUMO's
   cars do not slow for curves) as the next suspect. The curve-cap test was running when the work was stopped.
6. Consequence for the paper: on this driver, no measured variant matched SUMO's speed without extra fuel, so a
   fuel or speed claim for the hivemind layer would have been confounded by a worse base driver.

### 3.3 It was too slow for the data plan and the live view

1. Step time at 100% share was about 1.2 to 1.7 s at 600 cars and 9.9 s at 2,000 cars after vectorization
   ([vectorization-plan-v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/219361d42bace4aed33155fdbf5a7d5258752aa9/documentation/vectorization-plan-v01.md),
   draft [PR 122](https://github.com/hudsonkaneko/hivemind-traffic/pull/122), commit `219361d`).
2. Vectorization with identical driving (same state hash at every checked step) gave **1.33x at 2,000 cars and 1.39x
   at 1,000 cars**. Larger gains would need the environment step rewritten as array code, estimated at weeks.
3. Spatial culling (no merge planning more than 600 m ahead) cut step time by 13 to 16% but changed driving: SUMO
   cars' hard braking rose from 10 to 55 (seed 1) and from 2 to 57 (seed 2) car-steps in one minute. It is off.
4. The live server streams every 0.1 s, so real time needs a step under 100 ms. The rule stack reached near real
   time only at about 60 to 90 policy cars (same source).
5. At 600 cars a run took on the order of 6 hours (project estimate), so about 1,000 runs per variable was not
   feasible.

### 3.4 It was not collision-clean over longer runs

Release v1 ([PR 125](https://github.com/hudsonkaneko/hivemind-traffic/pull/125),
[readiness-v1](https://github.com/hudsonkaneko/hivemind-traffic/blob/1f8818f786ce13c7a0d4f83ce0389383b8decc0c/documentation/readiness-v1.md))
had 0 collisions in every 2-minute smoke cell. A later 10-minute run at 80% share with radios off logged one junction
collision at 174 s between a policy car on the main line and a SUMO car coming off a ramp. It was not traced, and it
is not in readiness-v1.md, which predates it (reported by the readiness thread; stopped early when work moved to the
SUMO base).

## 4. Evidence for the SUMO base (feasibility, partial stack)

Source: the "Build hivemind on SUMO base driver" project thread, using
`experiments/goal_legs_run.py --driver sumo` (on `release/v1`). Hivemind cars run as SUMO IDM cars, routed to
goals by SUMO, with `traffic/intent_coop.py` cooperating through speed requests and SUMO's safety checks on.
Measured in a 4-core container, 1-minute runs, seed 1, three runs in parallel:

| Cars | Share | SUMO-base step | Rule-driver step (same scale) |
|---:|---:|---:|---:|
| 600 | 50% | 30 ms | about 1.3 s |
| 600 | 100% | 41 ms | - |
| 2,000 | 50% | 137 ms | - |
| 2,000 | 100% | 155 ms | 9.9 s |

1. 0 collisions in these runs. They are 1-minute runs; the 10-minute junction case above has not been rerun on the
   new base.
2. **This is a partial stack** (route plus intent cooperation only; no ramp merging, wave smoothing or chains), so
   the 40 to 60x step-time ratio is an upper bound. The full-stack gain of **about 10 to 30x is an estimate, not a
   measurement.**
3. One known defect at the time of the decision: in a 600-car, 100%-share run, 7 of 10 gap-opening helps included a
   brake harder than 3 m/s². The build thread has since fixed one cause (stepwise speed requests); the layer still
   adds about 35% hard braking over cooperation off, and the rest is being traced.

## 5. Consequences and trade-offs

1. **Parity and collision-freedom become largely true by construction.** Hivemind cars drive like SUMO cars when no
   layer acts. The paper cannot present parity or zero collisions as findings of the hivemind work; its claims must
   rest on what the hivemind layers add over the same SUMO driver (cooperation on against cooperation off, and the
   radio-off arm, at matched trips). This is the intended effect of the decision, not a side effect (see 3.1).
2. **Some manoeuvres fight SUMO's safety checks.** SUMO waits for a safe gap before a lane change and makes its own
   junction decisions, so forced lane changes and ramp slot planning do not map cleanly. Earlier tests on SUMO
   drivers: all safety checks off gave a collision and 1.8x the hard braking; letting TraCI slow cars to open a gap
   for a lane change jammed traffic at 30 to 50% share. Hence the per-car, per-manoeuvre switch in Decision 3. Its
   step-time cost and its effect on collisions and hard braking still have to be measured.
3. **Close following is bounded by SUMO's safe gap** (per-car time gap through `setTau`) unless the ported guard takes
   over during the manoeuvre. Very tight following such as the 0.2 s close line of December 3 would rely on the guard.
4. The ported guard may carry the same gap as the untraced junction collision in 3.4, so validation must include
   10-minute-plus runs at junctions, not only 2-minute smokes.
5. Results from the rule driver (release v1, the share sweep, the parity record) stay valid as records of that
   driver, but they are not comparable with results on the SUMO base and should not be pooled.
6. The rule-driver parity fix is stopped; its changes are off by default.

## 6. Status and validation still owed

- Build in progress, target Monday, December 14, 2026: route plus cooperation passing at 80% and 100% share, the
  per-car guard, chains, ramp merging, wave smoothing, the live Isaac server hook.
- Pass conditions follow the acceptance bar in 2.5, with before/after numbers against plain SUMO driving on matched
  trips. This record will be updated with links to those results when they exist.

## 7. Sources

| Item | Where |
|---|---|
| Speed and fuel parity record | `documentation/policy-speed-parity-v01.md` at `940e4aa` (branch `claude/project-thread-du0y66`) |
| Far-merge 45 mph cap fix | commit `6eedbc7` (branch `claude/project-thread-u69gok`, in release v1) |
| Matched fuel at 80% | route-following thread, draft PR 117 (branch `claude/project-thread-7oe3cz`) |
| Vectorization and culling | `documentation/vectorization-plan-v01.md` at `219361d`, draft PR 122 |
| Release v1 and readiness | PR 125, `documentation/readiness-v1.md` at `1f8818f` |
| RL picker headroom | `documentation/rl-picker-stage0-v01.md` at `59f3699` |
| Rule driver as the track's driver | `documentation/hivemind-mappo-analysis-v02.md` |
| SUMO-base feasibility | "Build hivemind on SUMO base driver" thread; `experiments/goal_legs_run.py --driver sumo` on `release/v1` |
| Decision | Hudson, December 11, 2026 |
