# Active roadmap: physical research cars, economical background traffic

October 26 perception preparation: source v14 retains seven body cameras and
adds four compact perimeter LiDARs beside the roof scanner. All 12 measured
small near-field targets pass with five concurrent scanners. A six-scene,
60-frame labeled front-camera sample passes structure/hash/split checks, with
camera transforms and separate raw LiDAR recorded. Pedestrian examples and full
training diversity are still missing. No training started; the segmentation
proposal, actual screenshots and remaining gates are in
[perception preparation v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/perception-preparation-v01.md).

Updated: October 25, 2026. Status: physical lane following, the bounded visible
LiDAR-braking subset and a separate one-car Isaac Lab lane task are verified
within their stated fixtures. Broader lifecycle/endurance, shared-map and hybrid
integration remain **in progress**. The first bounded Isaac Lab PPO pilot and its
fixed evaluation are **complete, with failed learned driving**: PPO achieved 0/15
held-out successes against the scripted controller's 15/15. See the
[pilot record](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/lab-lane-ppo-pilot.md). Further training needs a reviewed experiment.
This is the active development order, replacing the old immediate-next-step
sections in the preserved [implementation roadmap](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/experiments/ROADMAP.md)
and [capacity study](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/scaling-foundations.md). Historical evidence is unchanged.

October 25 sensor milestone: the [input audit](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sensor-input-audit.md) identifies
privileged policy inputs and safety-controller shortcuts. A separate forward
RGB/RTX LiDAR and noisy ego-estimation prototype, plus source-authored v08 camera
and LiDAR mounts, is implemented. The final seeded 15-second, 2 m/s scripted
native test passed: 8.52 m travel, a 2.57 m obstacle clearance, no contacts or lane
departures, and braking/recovery during a blank-camera fault. 163 CPU and 18 USD
tests pass. This does not establish generalization, repeated native reset,
moving-hazard performance or sensor-trained policies. See [sensor perception v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sensor-perception-v01.md).
No policy training or replacement of existing policy observation contracts is
authorized by this sensing milestone.

October 25 SUMO/MAPPO setup: a separate headless four-car fixed-lane environment,
shared local actor, centralized critic and bounded quiet training runner are
implemented. No-learning native preflight passes with unchanged actor weights
and zero optimizer updates. Training awaits user approval of the final config;
merging, jump-in hazards and physical transfer remain future gates. See
[the configuration, measured baselines and limitations](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sumo-mappo-setup.md).

October 25 CIRCLES highway preparation: a separate bounded three-physical-car
runner uses CIRCLES for the main car and the frozen 3 m/s PPO lane policy for
two adjacent-lane cars, with a 60 mph ceiling. CPU and OpenUSD checks pass.
The first native attempt failed before driving; its export bug is repaired,
but the user deferred the native retry. No driving, speed or interaction gate
advances. See [the prepared protocol and pending status](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-circles-60mph.md).

October 22 CIRCLES smoke: seven public ONNX exports actuated the existing
physical car through a longitudinal adapter, with local scripted steering.
Six passed the limited non-contact actuation check; all seven failed the strict
stopping task, including one obstacle collision. This was a low-speed isolated
fixture with privileged state, not full-traffic integration. No training ran.
See [the measured results and limitations](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/circles-control-smoke.md).

October 22 RSL-RL increment: the user authorized full hazard training and
integration, with subagents and versioned evidence. The isolated 42-feature
clear/static/crossing curriculum passed its three 10-case development gates
after 98,304 PPO transitions and an explicit imitation warm start. Its first
full-scene transfer failed lane containment after 6.659 m; v03 therefore trains
with actual background-car observations. A scripted 180 m continuous drive
and separate two-physical-car actuation/reset/contact foundation passed native
checks. Learned full-scene driving, learned interaction between cars and final
held-out evaluation remain in progress. See
[the versioned integration record](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/rsl-road-hazard-integration.md); these checks
do not establish sensing, SUMO coupling or highway-speed autonomy.

October 6 environment increment: the separate [four-leaf highway USD draft](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-usd-v01.md)
now has verified static geometry and a closed navigation graph, plus versioned
screenshots. Stationary contact checks passed; the strict simulator gate remains
failed on a stage-close warning. This does not advance vehicle-driving, shared-map
integration, training, or runtime lifecycle gates below.

October 6 collector iteration: [highway USD v02](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-usd-v02.md) enlarges
the inner circle, adds a gentle outer collector and implements seeded re-entry
planning. Static geometry/routes and stationary contacts pass; moving-car
handling and the runtime lifecycle gate remain unverified. V01 is preserved.

October 8 speed increment: the separate [35 mph physical profile](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/physical-35mph.md)
extends the one-car LiDAR bypass road, turn geometry and sensing horizon while
preserving the 3 m/s baseline. Validation is in progress; this does not advance
mixed-traffic, physical-fleet, new-training or real-time GUI acceptance gates.

## Destination and boundaries

October 19 Lab task increment: [the one-car lane task](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/lab-lane-following.md)
passed 12 native packages covering 16 episodes: 13 successful 60 m drive-and-stop
episodes plus contact, departure and timeout controls. Three fresh-process
nominal repeat pairs passed; bounded signed reset corners, native terminal-state
handling and composed scene exports were checked. This advances the task/reset
plumbing part of step 19. It does not complete the 100 m step-7 protocol, authorize
training, validate cloning or add a physical fleet. The
[training proposal](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/lab-lane-following-training-proposal.md) was subsequently
approved for one bounded pilot; its [run record](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/lab-lane-ppo-pilot.md) tracks the
later implementation and measured outcomes without changing this task-validation
evidence.

October 19 validation continuation: [native results and screenshots](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/showcase-validation-20261019.md)
record three startup passes, a verified remote-admission repair and the first
successful original endpoint and repeat after bounded gap creation. All four
targets and subsequent passing now pass on that source. The [matched display
matrix](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/showcase-benchmark-20261019.md) completed 11 physical passes and eight
valid comparisons after a reviewed evaluator correction. Two light cases pass
strict timing; all nine dense cases fail. Dense runtime cost and periodic stalls
remain open. This does not advance the research integration or training gates.

October 16 validation increment: [showcase validation](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/showcase-validation.md)
adds bounded native-window readiness, opt-in endpoint/pause/transition tests,
descriptive traffic statistics and a matched display-cost protocol. CPU checks
are passing; native execution is pending an available GPU. This does not advance
sensor-driving, mixed-traffic, training or strict real-time acceptance gates.

October 15 portability increment: [clean-clone readiness](clean-clone.md) adds
Windows CPU/SUMO CI and an opt-in procedural public car for the loop showcase.
This verifies installation and demo entry points separately from private assets;
it does not advance sensing, mixed-traffic research or learned-control gates.

October 12 interactive increment: [v08/v09 live controls](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/showcase-live-controls.md)
adds a regular-editor sidebar and a fixed native pool for live traffic density,
speed and following-gap requests. Rendering changes still restart explicitly;
prospective human/AV/V2V/LiDAR controls remain disabled. This exploratory showcase
does not advance learned-control, sensing or matched mixed-traffic research gates.

October 10 responsiveness increment: [v07](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/showcase-responsiveness.md) adds
an optional small showcase app and shared immutable fleet visuals. The regular
editor is now the v07 default at the user's request, retaining the optimizations;
its fresh 90-second driving check passed physical/scene/process gates at 0.9513x
real time, with strict smoothness still open. Two original minimal-app 30-Hz GUI drives
held average real time and repeated exactly; rare hitches and 60 FPS remain
unqualified. Outcomes are recorded in that evidence note. Physics,
sensing/training boundaries and roadmap order below
remain unchanged; this does not qualify LiDAR or mixed-traffic research.

October 10 showcase performance: [v06](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/showcase-performance.md) preserves the
80-car presentation with reduced redundant work and separate evidence modes.
Physical/repeat/failure checks passed; strict smooth-playback timing is still
open. This isolated presentation branch does not advance research-fleet,
sensor-driving or training gates and does not replace the roadmap below.

Demo-readiness checkpoint: [SUMO matched-seed checks](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/demo-sumo-results.md),
[physical-demo profiling](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/demo-physics-performance.md), and the
[existing Isaac Lab waypoint policy rehearsal](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/demo-readiness.md) are recorded
separately. These harden existing demos without changing this roadmap's stage
order. They do not close the shared-highway, physical-fleet, or new-training
gates. The temporary presentation checklist is not a new long-term roadmap.

Isaac Sim/PhysX will determine research-car motion from explicit steering,
propulsion, and braking commands. SUMO will remain the inexpensive background
traffic backend and a preserved baseline. A two-way bridge will publish SUMO
background poses into Isaac and physical-car state into SUMO shadow vehicles.
Each real vehicle has one motion authority for the entire episode initially.
See the [architecture decision](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/decisions/001-hybrid-motion-authority.md).

Driver type (human-like, independent AV, communicating AV), movement backend, and
sensor allocation are separate configuration fields. Preserve exact AV shares of
0%, 25%, 50%, 75%, and 100%; do not quietly change dynamics or sensor budgets when
changing the experimental treatment. A four-car fleet is the smallest fleet that
represents all five ratios exactly. AV labels alone do not implement an AV driver.

The final research goal remains reproducible evidence about efficiency, safety,
and fairness of coordinated traffic. Simple visuals are sufficient while that
foundation is built. Detailed road/environment art is the teammate's scope;
prepared detailed vehicle assets and ovrtx remain later integration work.
Basic overview/follow cameras and path overlays now exist in the separate
one-car physical demo. It already runs without SUMO; the two-physical-car target
still needs validation. The scalable hybrid mode need not eliminate SUMO.
The [wheel orientation fix](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/wheel-orientation.md) adds visual-geometry regression
checks without changing the driver or closing any additional fleet/highway gate.

## Existing foundation, not yet a physical traffic fleet

- The current [two-car cooperative experiment](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/cooperative-lidar-results.md)
  demonstrates scripted LiDAR/V2V decisions with SUMO-owned motion. Historical
  failed long runs and GUI memory growth remain relevant reliability evidence.
- The [Leatherback prototype](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/vehicle.md) demonstrates articulated steering and
  driven wheels at RC scale. Its waypoint PPO uses simulator state, not LiDAR.
  Its geometry, gains, brake behavior, and success rates do not validate a
  full-size highway vehicle.
- [Capacity measurements](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/capacity-results.md) isolate SUMO and RTX work. The
  20-car/four-LiDAR probe reached 30.44 ms p95 and 38.78 ms worst frame time before
  vehicle dynamics, perception, GUI, and recording. The 30 Hz budget is 33.3 ms.
  These measurements justify beginning with one physical car and adding sensors
  cautiously; they are not a proven full-physics fleet limit.
- [State contract v1](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/state-contract-v1.md) specifies SUMO front-bumper poses.
  Preserve it and its tests; add a versioned contract for physical center poses,
  authority, command age, and acquisition timestamps instead of redefining v1.

## Twenty steps and exit gates

Every threshold below is a **proposed acceptance target**, not a reported pass.
Before running a stage, freeze its exact scenario/configuration, tolerances,
seeds, hardware, and failure rule. Changes after a failed exploratory run require
a new versioned configuration; retain the failed attempt. A smoke-test subset
does not close the entire stage.

### Stage A — One physics-driven car

Steps 1–5 are the current implementation batch; their combined exit gate is open.

The first bounded physics/control subset now has passing evidence: two fresh-stage
28-second episodes at a 3 m/s target, physical propulsion/braking/turning, and
matching recorded trajectory repeats. See the [foundation report](physics-vehicle-foundation.md)
and [recorded results](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/physics-vehicle-results.json). This does not close the full
ten-reset, turn-radius, later 6 m/s, Isaac Lab compatibility, or reset/memory
reliability gates at that historical checkpoint.

The [next validation increment](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/physics-validation.md) now verifies braking at
1/3/6 m/s, left/right turn radius, five-second holds, two matching dynamics
repeats, ten-repeat final-state/cache/memory subchecks, and three real single-env
Isaac Lab episodes with automatic resets. All twelve dynamics cases passed, but
the standalone reset/dynamics supervisors remain failed overall because one USD
reference-count warning persists. Two candidate lifecycle fixes did not remove
it. The Lab task passed without that warning. Stage A is still not fully closed;
do not label scene rebuilding, highway speeds, GUI endurance or sensors clean.
The [lane-following increment](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/lane-following.md) now adds analytic geometry and
a scripted driver: all six 100 m straight/curved physical cases passed, with
curved-route RMS about 0.01841 m and max error 0.04866 m. The same lifecycle warning
still fails the separate overall gate. Next is physical-car LiDAR, while retaining
the lifecycle investigation and unimplemented SUMO/Isaac map-correspondence check.

| Step | Deliverable | Measurable exit gate |
| ---: | --- | --- |
| 1 | Preserve the working SUMO/LiDAR and Leatherback baselines | Record baseline commit, commands, versions, and evidence; run the existing CPU test suite; keep historical outputs and source snapshots unchanged. Record any current-runtime regression separately. |
| 2 | Versioned state and control contracts | Unit tests cover identity, episode reset, meter/radian conventions, pose reference, one owner, sequence ordering, expiry, non-finite values, and invalid commands. Transform round trips are within 1 mm and 0.01 degrees on fixed fixtures. |
| 3 | Simple full-size physical vehicle | Record chassis dimensions, mass/inertia, wheelbase, wheel radius, suspension, friction, collision shapes, and solver rates. During a 10 s settled test the chassis stays supported without persistent ground penetration or tipping; report contact and pose traces. |
| 4 | Steering/propulsion/brake adapter and runtime compatibility | Commands obey configured limits and steering slew rate. Brake overrides propulsion; stale/invalid/wrong-identity commands cannot produce drive torque. No episode-time chassis pose or velocity writes bypass physics. Demonstrate one installed Isaac Lab step/reset path or keep Lab compatibility explicitly open. |
| 5 | Low-speed dynamics and repeat suite | At 1 and 3 m/s, measure acceleration, coast, turn, and full braking. Proposed 3 m/s stop distance is at most 4 m from command issue, then speed below 0.05 m/s for 5 s. Steady low-speed turn radius is within 10% of the declared reference, with roll/pitch below 5 degrees. Ten same-config resets agree within 0.10 m final position and 0.05 m/s final speed. |

The first milestone excludes lane changes, traffic, LiDAR-based control, V2V, PPO,
asset polish, and highway-speed claims. The initial exploratory spike used a
3 m/s target. Complete the 1 and 3 m/s characterization before extending to 6 m/s.
Highway speeds need a later explicit validation envelope; do not scale the RC
vehicle's gains.

### Stage B — Road following, sensing, and two interacting cars

Step 6's analytic geometry and step 7's nominal 3 m/s lane-following subset now
have [recorded evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/lane-following-results.json). SUMO route correspondence,
general perturbed-start robustness and lane changes remain unverified. The later
[60 m Lab task](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/lab-lane-following.md) checks only its declared ±0.15 m/±0.035 rad
reset corners; it does not replace the historical 100 m route gate. The
[visible physical-car fixture](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/physics-lidar-view.md) advances a bounded subset
of step 8: known-map steering plus RTX-return emergency braking, an explicit
physics/render clock and sensor-loss testing. Overview/follow cameras and planned
path overlays bring forward a small part of step 20 without detailed assets.
The full step-8 60-s sensing/reset gate and steps 9–13 remain open; this is not
LiDAR road perception, general avoidance or a hybrid fleet.

The [adaptive obstacle-path increment](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/obstacle-bypass.md) adds a separate
single-car scripted bypass fixture: fresh RTX bounds select a left detour and
return, and the cyan preview is that actual driver path. It relies on a known
straight road, privileged odometry, an empty adjacent corridor and explicit
static-object extent priors. Its bounded checks do not close moving-obstacle,
occupied-lane-change, multi-car or real-time gates.

| Step | Deliverable | Measurable exit gate |
| ---: | --- | --- |
| 6 | Shared lane and route geometry, independent of road art | Centerlines, widths, curvature, and coordinate transforms are fixture-tested. SUMO/Isaac route correspondence is within 0.05 m on sampled reference points; static road rendering does not redefine the driving map. |
| 7 | Scripted behavior, trajectory planning, and low-level control | At up to 3 m/s, complete straight and curved 100 m routes with lane-center RMS error at most 0.20 m, maximum at most 0.50 m, no road departure, and no contact. Only then test planned lane changes under a declared acceleration/jerk envelope. |
| 8 | LiDAR on the physical chassis | Preserve extrinsics, vehicle/episode ID, acquisition interval, frame, and delivery time. In a 60 s moving fixture no future or wrong-episode scan is accepted; timestamp alignment error is at most one physics tick. Scans older than the configured 0.20 s limit trigger fallback within one control tick. Validate obstacle stopping without using hidden simulator labels as controller inputs. |
| 9 | Fixed-step multi-rate scheduler | Use one simulation clock. Over 120 simulated seconds, planned physics/control/SUMO/sensor counts match their schedule, drift is at most one physics tick, no step is applied twice, and late data never rewinds motion. Record wall-time p95/p99/worst delays separately from simulated time. |
| 10 | Two-way SUMO/Isaac bridge | For one physical car and one background car, record exactly one owner each. Shadows match physical state at synchronization boundaries within 0.05 m and 0.5 degrees. Spawn/remove events occur once; SUMO speed commands never overwrite the physical car. Inject stale state and verify bounded braking or a stopped trial. |
| 11 | One physical car interacting with one SUMO car | Matched following, sudden-braking, and cut-in fixtures complete without contact under declared feasible initial gaps. Background traffic must react to the physical car's shadow. A deliberate impossible-stop/contact case is correctly counted as failure, not a physically realistic impact. |
| 12 | Two physical cars, with optional SUMO background | Repeat braking/following/obstacle fixtures with two physics-owned cars and sensor mounts. The two-car fixture must also start, run, and produce metrics with SUMO absent and no TraCI connection. Repeat tolerances and contact criteria remain explicit. |
| 13 | Communicating-driver mode and failure tests | Compare no, ideal, delayed/lossy, duplicate, out-of-order, stale, and disconnected V2V. A stale message cannot override local safety; one car losing communications still follows its independent fallback. Log every delivered/dropped/expired message and finish or safely stop each case with no unreported contact. |

### Stage C — Matched mixed-traffic evidence and measured scaling

| Step | Deliverable | Measurable exit gate |
| ---: | --- | --- |
| 14 | Human-like, independent AV, and communicating AV drivers | A four-car fixture realizes exactly 0/1/2/3/4 AVs. The same seeded ordering assigns roles across ratios; fixed physics and sensor allocations are recorded independently. Human variation samples bounded reaction time, headway, speed preference, and control error without making unsafe spawn states. SUMO-background AVs must run an actual declared AV controller. |
| 15 | Seeded demand, route, entry, and removal manager | Repeat demand produces identical requested departures/routes/role draws. Track queued, inserted, completed, failed, removed, and still-active trips so accounting sums to requested demand. Reject unsafe insertions, retain waiting demand, and never reuse an ID in an episode. |
| 16 | Backend-neutral metrics | Hand-checked fixtures validate time, distance, throughput, travel delay, queueing, contact/near-contact, braking/jerk, overrides, communication cost, and compute. Include unfinished trips and group-level fairness. SUMO and physical metrics use the same definitions where comparable; model-specific quantities are labeled. |
| 17 | Matched scripted comparison study | Freeze at least five evaluation seeds before running the four-car ratio/mode matrix. Hold demand, assignments, physics/sensor allocation, horizons, safety gates, and observation provenance fixed. Publish all attempts, paired per-seed differences, dispersion, safety outcomes, and unfinished trips; no success claim from reward alone. |
| 18 | Scale total fleet 4, then 10, then 20 | Begin with no more than two independent LiDARs and a fixed small physical subset. Each tier must pass a 120 s headless test, then a separately measured GUI endurance case before promotion. Target paced RTF 0.95–1.05, p99 control completion within 100 ms, no stale-data safety violation, and whole-GPU memory below the configured 90% stop guard. Report startup time, peak RAM/VRAM, and fitted memory growth; sustained unexplained growth blocks longer operation. |

For the endurance case, predeclare a bounded 10-minute target after short tests
pass, save periodic state/telemetry, and stop on the resource guard or timing/safety
failure. Do not disable freshness checks to reach real time. Record skipped or
early-stopped endurance tests as incomplete. Large-car-count probes remain
separate from claims about the number of validated physical agents.

### Stage D — Learning and presentation

**User participation gate:** before starting Isaac Lab policy training, work with
the user to explain and agree on observations, actions, rewards, algorithm,
training budget and held-out evaluation. Scripted plumbing/validation may proceed;
do not launch unattended training under the current authorization. Existing
single-environment Lab compatibility evidence is not a trained driving policy.

The October 19 lane-task matrix now closes the bounded single-environment
scripted task/space/reset/termination prerequisite, with actual terminal metadata
checked through the local SB3 wrapper. There are no optimizer steps, trained
checkpoints or learned-policy outcomes in that milestone. The proposal's
algorithm, reward, observations, training budget and held-out evaluation must be
agreed before proceeding; vectorized cloning remains a separate validation gate.

| Step | Deliverable | Measurable exit gate |
| ---: | --- | --- |
| 19 | Isaac Lab training and held-out evaluation | Pass task reset/step/space/termination checks and single-environment smoke before vectorized training. Train independent control before coordinated control. Freeze checkpoint selection and compare to scripted drivers on unseen matched seeds, with safety/fairness/compute reports and explicit privileged-state versus sensor-derived observations. Old SUMO policy weights are not claimed transferable without re-evaluation or retraining. |
| 20 | Assets, teammate environment, cameras, overlays, ovrtx | Swap detailed assets without changing the declared physical model or observation interfaces unnoticed. Overview/follow controls do not change the experiment state. Path overlays identify planned versus executed paths. Re-run collision/sensor/performance gates after each material geometry change; verify ovrtx independently instead of equating it with Isaac RTX. |

## Planned controller boundaries and rates

Initial design targets, to be resolved in each fixture configuration:

- **Behavior:** approximately 10 Hz; selects lane/route/speed intentions from an
  explicit observation source. It does not write the vehicle pose.
- **Trajectory planning:** approximately 10–20 Hz; emits timestamped world-frame
  position, heading, curvature, and speed references with a validity interval.
- **Low-level control:** 60 Hz initially; tracks the reference and commands
  steering in radians (positive left), normalized propulsion and braking in
  `[0, 1]`. The adapter converts these to a documented physical actuator model.
- **Physics:** 120 Hz initially. SUMO remains at its configured fixed traffic
  step, initially 10 Hz. Sensor acquisition/render cadence is explicit and need
  not equal control cadence; record acquisition and delivery separately.
- **Fallback:** invalid/expired commands stop propulsion and apply bounded
  braking; invalid observations do not become zero-distance or clear-road data.
  Steering hold/centering rules and braking limits are declared per vehicle and
  tested, not guessed by the bridge.

The lane fixture implements the 10/10/60/120 Hz subset with timestamped immutable
route references (not a general time-parameterized trajectory optimizer).
The integrated SUMO/sensor scheduler and its step-9 endurance gates remain planned.
Never hide control rate or sensor fidelity changes inside an AV-ratio experiment.

## First useful implementation and open decisions

Create a simulator-independent command contract and unit tests, an Isaac-only
physical-car fixture, and a bounded launcher that saves unique immutable results.
Keep them separate from `scripts/cooperative_lidar_drive.py` and the preserved
Leatherback environment. Expected boundaries are `traffic/` for control contracts,
`scripts/` for the Isaac runner, `experiments/` for configuration/supervision,
`tests/` for CPU tests, and `documentation/` for the verified learning note.

Use installed Isaac/PhysX first, without altering the runtime installation.
Evaluate the installed native PhysX vehicle implementation for an explicit
wheel-torque/brake/steer fixture; verify its compatibility with the installed
Isaac Lab version before committing to large-scale training. An articulated-wheel
alternative remains available if that compatibility fails. The choice must be
documented with actual test results, not inferred from the Leatherback prototype.

Remaining decisions include calibrated chassis/suspension/tire parameters,
actuator units and torque allocation, per-axis coordinate adapters, Lab vehicle
state/reset access, the maximum validated speed, and the initial fallback braking
profile. These are bounded engineering gates, not reasons to add detailed assets
or train a controller before a physical baseline is trustworthy.

Use the [workflow](workflow.md) and [iteration record](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/templates/iteration.md) to
link each accepted gate to source, configuration, measurements, failures, GitHub
review, and the Google learning-document update.

## Preview timing checkpoint (October 6)

The [optional lightweight preview](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/realtime-preview.md) now exposes 1x-target
pacing and measured lag. Physics and safety regressions pass, but consistent
real-time GUI playback remains **in progress**. The next performance task is a
native window/render trace with matched desktop load, not larger timesteps or
weaker sensor/safety gates. This does not advance physical-fleet, shared-map,
highway-speed or new-training milestones above.

## Scene-authoring requirement (October 6)

All future scene/asset work follows [OpenUSD conventions](../usd/SCENE_STRUCTURE.md).
Before expanding the current physical prototype, migrate its generated hierarchy
to explicit reusable asset boundaries and a versioned path interface. Preserve
the current demo/evidence and verify wheels, controller paths, collision/sensor
relationships and timing after restructuring.

October 8: the [one-car bypass migration](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/physical-scene-composition.md) now has
referenced assets, a versioned path interface, exact pre-runtime preservation
checks and bounded physical/sensor evidence. Other physical/Lab fixtures retained
their legacy contracts at that checkpoint; historical results are untouched.
Interactive Stage/layer inspection and camera/point controls remained open at
that checkpoint.

October 19: the new Lab lane task uses the same stable composed vehicle paths,
one Lab-owned `/World/Physics/Scene`, reusable asset references and separate
runtime opinions. Actual exported ordinary/contact scenes pass fresh-process
portability and static-hash checks; original screenshots show the native hierarchy
and layer stack. The legacy compatibility probe is preserved separately.
Plain OpenUSD audits through the installed runtime still use a `kit.exe` Python
process and must run outside native process-isolation measurement windows.

For the Lab task, the approved pilot, frozen checkpoint selection and matched
held-out evaluation are complete. Review the observed stationary-policy failure
and action clipping/conflicts before choosing a new longitudinal-action or
warm-start experiment; no extension or second training run is authorized.
Broader scene work still includes live-window timing under matched desktop load
and reuse of the scene/control boundary for a two-car/hybrid fixture. Library
promotion and cloning/reset validation are required before expanding beyond the
tested single-car task. This scene milestone does not advance highway-speed,
physical-fleet or hivemind-effectiveness claims.


October 26: [MAPPO v03 communication/wave setup](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sumo-mappo-v3.md) adds explicit delivered messages and a reproducible SUMO braking pulse. 124 targeted tests and no-learning native preflight pass; policy training awaits reviewed configuration. This advances SUMO communication plumbing only, not physical V2V, merging, shorter headways or learned wave suppression.

### 2026-10-27 checkpoint: frozen v02 in 3D

Completed the bounded recorded-motion gate for v02: four actors, 60 seconds, seed 410001, exact original metrics and visible vehicles in Isaac captures. Evidence: [MAPPO v02 3D validation](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/mappo-v02-3d.md). Physical closed-loop transfer remains open; no training was started.

### 2026-10-27 checkpoint: prepared-car replay sensing

The v14 main-car sensor replay gate passed for 60 seconds: seven cameras, five LiDARs, 120 saved capture sets. Data and performance are retained in [sensor evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/mappo-v02-sensors.md). Measured LiDAR lag is 66.7 ms; moving-object deskew and physical closed-loop control remain open.

### 2026-10-29 checkpoint: v04 passing/cooperative-following setup

[MAPPO v04](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sumo-mappo-v4.md) now supports acceleration plus masked lane requests, guarded short-headway eligibility and explicit passing metrics. Native no-learning setup gates pass; the pilot config is ready for review. Learned passing/cooperation, achieved short highway gaps, staged curriculum and physical policy transfer remain unverified. The stopping-distance floor dominates the 0.8-second target at highway speeds.

## October 29: v04r1 SUMO passing refinement

Imitation-assisted MAPPO now passes slower cars in all 50 fresh held-out episodes (82 passes), with 4.9583% aggregate safety interventions and zero collisions/overspeed/required-gap deficits. One episode exceeds the lane-change-frequency limit, so full v04 acceptance remains open and accepted v02 is preserved. Training used the declared one-million-transition budget without runtime errors or agent monitoring. Checkpoints, per-seed metrics and optimization curves are retained; see [v04r1 evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sumo-mappo-v4-refinement.md). Next behavior gate is unnecessary lane switching. No new 3D, physical-steering or causal communication benefit is established.

## October 29: v04r2 passes declared SUMO checks

The selected v04r2 neural actor passes all acceptance gates on 50 fresh scenarios: 74 passes, at least one per episode; 3.175% aggregate overrides; maximum two lane changes/car/minute; zero collisions, overspeed or required-gap deficits. Use the frozen policy/best checkpoint at update 175; the final checkpoint regressed. The declared one-million-transition run completed without runtime errors or monitoring, and all evidence is retained in [v04r2 results](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/sumo-mappo-v4-stability.md). Existing v02 integrations remain intact; physical steering, sensor inputs, 3D transfer and causal communication benefits remain separate gates.


## October 30 sensor milestone — semantic mask/LiDAR fusion v01

Verified calibrated front-camera semantic projection with all five RTX scanners:
static then moving 2/10 m/s fixtures pass, with per-actor support and retained
metrics/screenshots. See [fusion v01 evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/semantic-lidar-fusion-v01.md).
This adds an evaluated sensor-data product; MAPPO still uses its existing
observation contract. Learned segmentation, ego-motion compensation, robust
visibility, lane-marking/pedestrian validation and policy observation adaptation
remain open. No training was started.


## October 30 perception preview — frozen pretrained RGB segmentation

A pinned Cityscapes SegFormer B0 now produces real predictions on the existing
24 captures, shown alongside RGB, GT and errors. Scores and screenshots are in
[the preview evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/pretrained-segmentation-preview-v01.md). Road spillover,
oversized vehicle masks and unsupported lane/generic-obstacle classes remain
visible limitations. This is offline inference, not accepted driving perception.
Predicted-mask-to-LiDAR evaluation, more varied saved-scene comparisons and
policy adaptation remain separate work; no training or simulator run was started.


## October 31: Frozen perception refinement on saved captures

[Refinement v02](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/segmentation-refinement-preview-v02.md) compares three input
transforms and adds boundary metrics plus measured sparse occupancy. The 1024
variant has 86.06% shared mIoU; geometric generic-obstacle point recall is 89.28%
among eligible returns, while learned generic-obstacle semantics remain zero.
This is exploratory sensing evidence, not policy integration or driving
acceptance. A disabled [training proposal](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/segmentation-refinement-training-proposal.md)
requires varied data, a trainer and CUDA preflight before authorization.
No new training or simulator runs occurred.

## 2026-10-31 checkpoint — Segmentation training preparation v02

Dataset/trainer/runtime preparation is verified: 3,600 six-class captures, 180 scene
groups, reviewed split/hash checks, 139 CPU tests and a zero-update CUDA preflight.
[Final configuration and evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/segmentation-training-preparation-v02.md) retain
training disabled. Next gate is user review and explicit supervised-training launch;
then validation-only checkpoint selection and frozen held-out evaluation. No trained
six-class quality, new-corpus LiDAR fusion or driving-policy integration is claimed.
Instance/distance/temporal/calibration gates and broader scene diversity remain open.

## 2026-11-02 checkpoint — General highway curriculum, including I-110

[New graph-policy preparation](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-curriculum-v01.md) now covers cruise, dense
following, passing and merges across 2–5 through-lane training roads. Six-lane
and changed-speed/geometry conditions remain held out. Native no-learning
preflight and 129 CPU tests pass; high scripted dense-traffic intervention rates
are retained as a limitation. The new 81-field ABI is not compatible with v04r2
weights. Next gate is final-config review and the bounded MAPPO pilot, followed
by per-task validation and untouched transfer tests. No learned adaptation,
physical steering, sensor-policy integration or arbitrary-road competence is claimed.


## November 2 follow-up: completed highway curriculum pilot

The [first broad highway pilot](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-curriculum-training-v01.md) completed its
approved 500k-transition budget (499,998 usable joint transitions). It is not an
accepted controller: final validation passes the cruise and passing targets,
but merges are 0/6 and interventions are 96.44%. Ranking/recovery fixes are tested;
the final diagnostic export and original selected actor are both preserved.
No held-out seeds, new training budget or physical transfer were used. Next work
is a reviewed acceleration-tracking/merge-learning revision with training-only
demonstrations, retained guards and the same validation gates. Accepted v04r2
remains separate.


## November 2: living plan for sensor-driven training

The [persistent three-stage roadmap](sensor-driven-training-roadmap.md) now tracks
structured highway competence, robustness to imperfect observations and eventual
camera/LiDAR-driven physical control. AGENTS.md requires updates after relevant
progress and failures. The next gate is Stage 1 diagnostics/merge observations/
teacher preparation, followed by final-config review. All new learning budgets
are proposals; no training or simulator run started for this planning milestone.
The overall project roadmap remains this file.


## November 2, 2026: sensor-driven roadmap Stage 1 preparation

[Structured highway preparation v02](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-stage1-preparation-v02.md) adds the
93-field merge observation contract, feasible teacher, intervention diagnostics,
BC/MAPPO runner and corrected right-entry generated geometry. Historical failures
remain evidence. Preparation is distinct from learned driving acceptance: no new
training has started. The [living sensor-driven plan](sensor-driven-training-roadmap.md)
tracks exact results and the final configuration review before a launch.


## November 3, 2026: Stage 1 learning result

The [authorized Stage 1 run](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-stage1-training-v02.md) completed 499,992
transitions in 59m24s. The final actor merges and passes in validation, but the
18.15% pooled override rate fails driving acceptance. No held-out test or sensor/
physical transfer was run. The living plan now prioritizes intervention diagnosis
and a reviewed revision before a second attempt; all metrics and weights are retained.


## November 3, 2026: Stage 1 intervention revision prepared

[Stage 1 v03 preparation](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-stage1-v03-preparation.md) quantifies the
acceleration-fitting gap, validates the teacher on the same roads and adds
intervention-aware checkpoint ranking. Teacher conservatism remains a measured
speed/throughput tradeoff. The new BC/teacher-retention configuration is disabled
pending review; Stage 1 driving remains unaccepted and sensor uncertainty is next
only after that gate. The published policy catalog remains frozen.


## November 3, 2026: Stage 1 v03 learning result

The [approved v03 attempt](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-stage1-training-v03.md) completed after one
checkpoint-file access failure and recovery. Selected validation retains 6/6
merges and 12 passes, with 14.97% pooled overrides and five failing cases.
Per-case regressions and lower-intervention intermediate candidates remain in
the evidence. Stage 1 is still unaccepted; diagnose following/passing errors
before proposing more training or advancing to sensor uncertainty. The new
[frozen catalog version](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/policies/versions/highway-stage1-v03/README.md) is
experimental and preserves prior packages.


## November 4, 2026: Stage 1 v04 training plan

The [new training plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-stage1-v04-training-plan.md) starts with saved-data
diagnosis, then proposes a paired comparison of current-only imitation and
retained acceleration corrections. Each arm is capped at 100k new training
decisions or 30 minutes, with a shared frozen warm start and fixed evaluation.
Screening progress is separate from nominal acceptance. Stage 1 remains open;
implementation, final configuration review and launch authorization are next.


## November 4, 2026 — population adaptation pilot

The user requested training for variable autonomous-car allocation. [Population v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-population-training-v01.md) now has tested reset-based cohorts, a shared 93-input actor, masked critic and bounded 100k/30-minute configuration. No live slider handoff or arbitrary fleet-size capability is claimed. The separate v04 correction-memory comparison remains planned. Next action is the authorized pilot and retained per-population comparison.


## November 4, 2026 — variable-population result

The [population pilot](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-population-training-v01.md) completed 99,999 decisions but regressed from 20.64% to 31.70% pooled interventions. It remains unaccepted despite 4/4 controlled merge targets and 14 passes. Save this candidate as evidence, preserve older policies and diagnose lane-end emergency warnings plus acceleration corrections before another proposal. Actual training covered 1/2/4/6/8 AVs, total cohorts 8/16/24 and 0–6 received peers; this does not establish live slider adaptation.


### November 4: population v02 retraining completed

[Population v02](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-population-training-v02.md): 99,998 decisions in 514.516 seconds. Pooled overrides 29.97%, worst 86.75%; twelve failing cases. Rejected for promotion. Metrics, native warnings and experimental weights retained. Next: diagnose acceleration errors before another revision. Google guide sync pending.


## November 4: population analysis checkpoint

The [AV comparison](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/policy-baseline-av-comparison.md) restores the phase-0 reference and prioritizes action-interface calibration and objective diagnostics before more learning. Population v02 remains rejected. Follow the living sensor-driven roadmap; no new learning or physical-transfer capability.


## November 4: frozen control and loss diagnosis completed

[Steps 1 and 2](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/population-control-diagnostics-v01.md) now have training-only acceleration calibration, identical-observation loss gradients, retained metrics/plots and independent review. No timing/duration bug was found; ordinary native following saturation, near-limit/merge response gaps, target disagreement and shared clipping need deliberate correction. Twelve historical native lane-end emergencies were missed by sampled counters. Keep the phase-0 parent frozen and Stage 1 unaccepted. Next: target consistency and post-warm-up actor/critic telemetry, followed by a reviewed configuration before any new training. The Google guide and Markdown mirror are synchronized.


## November 4: population v03 control setup ready for configuration review

[Population v03](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/population-control-v03.md) implements near-limit/first-entry corrections, a shared teacher/reward target, separate actor/critic diagnostics and native emergency accounting. Bounded teacher passing/merge checks reach zero overrides, while the unchanged actor remains unaccepted at 11.17% merge overrides. 150 tests and a zero-update final preflight passed; the 100k-decision/30-minute configuration is prepared with training disabled. Review the configuration before a new launch. No held-out qualification, arbitrary fleet-size guarantee or sensor/physical transfer follows from these development checks.

## November 5, 2026: physical policy execution calibrated

The [frozen MAPPO adapter](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/mappo-physical-adapter-v01.md) now translates acceleration/lane intent into physical wheel controls. Ordinary actuator calibration and scripted 6/12/18 m/s lane changes/stopping pass. The unchanged actor cruises and passes a scripted car but fails intervention gates (82.11%/27.76%, speed-ceiling corrections). Preserve both attempts and the frozen weights; no training or policy promotion occurred. The living sensor roadmap records the remaining near-limit, curved-road, reactive-traffic and sensor-transfer gates. Physical truth-based execution is demonstrated only in this bounded straight-road surrogate fixture.


## November 5, 2026: near-limit learning correction ready for review

[Population v04](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/population-near-limit-v04.md) adds a localized raw-acceleration objective, four episode speed ceilings and eight lower-limit validation cases. Frozen diagnosis confirms meaningful at-limit acceleration errors and previous-request sensitivity. 171 tests and a zero-update SUMO preflight pass, with the teacher-fixture background emergency retained. Review the disabled 100k-decision/30-minute configuration before learning. Stage 1 and physical transfer remain unaccepted; no policy weights changed or training launched.


## November 5, 2026 — I-110 merge visualization checkpoint

[Final Stage 1 v03 replay](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/i110-merge-visual-v01.md) completes two ramp merges in a predeclared I-110 test and provides an 11-second merge-focused 3D video with actual screenshots. Final v03 was selected for merge-specific performance; the phase-0 population reference remains separate. Full-run interventions are still 10.56%, above the 5% target, despite no recorded collisions, teleports, overspeed or native emergency warnings. SUMO owns motion on provisional reconstructed road geometry; this is not physical or sensor-driven validation. No learning or checkpoint changes. The [living sensor plan v13](sensor-driven-training-roadmap.md) preserves review of the disabled population v04 setup as the next training action.


## November 5, 2026 — environment v05 milestone

[Continuous-maneuver environment v05](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-environment-v05.md) implements the next structured-driving step: continuous native lane changes, observed overlapping traffic, stable-merge/full-route metrics, independent AV participation and traffic density, varied ramp geometry and competence-based task mixtures. 256 targeted checks and final source-matched SUMO readiness pass. The I-110 scripted baseline retains its 5.34% intervention failure; no driving acceptance or physical/sensor transfer is implied. The user-authorized 250k-decision/one-hour pilot is queued after saving this checkpoint. Track results and next actions in the [living sensor-driven roadmap](sensor-driven-training-roadmap.md).


## November 5, 2026 — v05 learned candidate remains unaccepted

The [v05 pilot](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-environment-v05-results.md) completed 249,999 active-agent decisions within the original budget, retaining both failures and consumed time. Stable merging improves 2/9→8/9 but intervention dependence worsens 13.37%→19.83%; I-110 remains unmerged. The separately versioned 99-field actor is rejected, not a replacement for accepted historical fixtures. [Living roadmap v15](sensor-driven-training-roadmap.md) now calls for a train-only native-response/entry diagnostic before another reviewed training configuration. No held-out or physical/sensor acceptance is claimed.


## November 6, 2026 checkpoint: I-110 entry blockage corrected

The [matched frozen-policy diagnostic](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/i110-merge-blocking-v01.md) isolates an overbroad junction conflict matrix: the ramp yielded to four non-crossing through lanes. A versioned lane-specific rebuild retains the actual auxiliary-lane yield and unchanged geometry/demand/guards. The same v05 actor now completes a stable merge, with zero focal stopped samples and all eight controlled routes finished. Fleet interventions improve 30.53% to 8.52% but still fail 5%; the original rejected 24-case results remain intact.

The SimReady main-car visual rerun is complete, with full 80-second metrics and actual screenshots retained. No training or physical/sensor qualification occurred. [Living roadmap v16](sensor-driven-training-roadmap.md) prioritizes remaining acceleration-realization differences on training fixtures before a separately reviewed configuration. Google guide and Markdown mirror are synchronized from verified full readback.


## November 6, 2026 checkpoint: control mismatch and smoothness proposal

The [completed control audit](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-smooth-control-v01.md) attributes the corrected-I-110 case's remaining 244 interventions to ordinary following and entry responses. Current MAPPO remains at 8.52%, above the unchanged 5% gate. A separate training-only reference comparison shows zero interventions from the existing teacher but a 65 m/s³ peak jerk; neither that teacher nor the frozen actor demonstrates the desired smooth motion.

A fresh SimReady main-car replay and full metrics are saved. [Living roadmap v17](sensor-driven-training-roadmap.md) now prioritizes the [disabled smooth-reference and reward proposal](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-smooth-training-plan-v01.md): prepare and test anticipatory entry and recovery, then present the resolved configuration before explicit training approval. The proposed matched pilot is bounded at 100k total decisions/one hour. No learning, policy acceptance, native safety changes or physical/sensor qualification occurred.


## November 6, 2026 — Smooth-control preparation v01

The [implementation and six-fixture results](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-smooth-preparation-v01.md) complete preparation code and native/visual testing. The retained scripted reference meets every original safety/task/5% intervention check, including a continuous I-110 merge, but four strict comfort gates remain failed. The frozen learned actor is unchanged. No optimizer steps, held-out promotion or training launch occurred.

The [living sensor-driven roadmap](sensor-driven-training-roadmap.md) is now v18. Next: diagnose the remaining native-response peaks and establish a reference that meets comfort and progress gates before reviewing/authorizing the disabled matched 100k-decision MAPPO pilot. Metrics, failed revisions and two SimReady replays are retained; selected screenshots and compact evidence are in Git. The Google engineering guide and Markdown mirror were updated together.


## November 6, 2026 — Audit replaces the next training recommendation

[Highway training rethink v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-training-rethink-v01.md) explains why fewer overrides and an earlier focal merge did not improve the scripted traffic: early low-speed travel, an unnecessary ending-lane pass, and delayed braking after leader/occupancy changes. Seven actor/checkpoint identities are intact; narrow curriculum exposure and misaligned references matter more than a blanket weight-corruption theory.

[Living roadmap v19](sensor-driven-training-roadmap.md) now prioritizes a reviewed zero-learning roadway/reference diagnostic before a new training contract. Preserve all historical failed results and the disabled smooth bundle. The new proposal separates longitudinal learning, route/merge behavior and communication/population robustness, with every car's progress and full-cohort delay checked. Only documentation and saved-file analysis were produced; no new simulation or training.


## November 6 checkpoint: flow preparation tested, training not ready

[Flow preparation v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-preparation-v01.md) implements the new local/map contract, route-aware reference and one-factor paired MAPPO setup. The full diagnostic allocation retains failed attempts, compatibility checks, all-car outcomes and four SimReady replays. Low overrides do not qualify the reference: nominal comfort/task gates and the main-car flow limitation remain unresolved. The [living sensor roadmap](sensor-driven-training-roadmap.md) is v20; no training or policy promotion occurred. Requalify the target before initializer selection and final launch approval.


### Flow approach follow-up — November 6, 2026

[Two focused approach ablations](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-preparation-v01.md#focused-approach-ablation--november-6-2026) were rejected and baseline restored. Main-car slot alignment remains the next prerequisite; training remains disabled. Metrics and failed source snapshots are preserved.


### GPUDrive pretrained transfer — November 6, 2026

[One frozen I-110 transfer test](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/gpudrive-i110-v01.md) failed road-boundary/speed criteria; retained as external-policy evidence, not an accepted replacement. CPU inference and a SimReady replay are verified. No training; map/goal transfer and speed enforcement remain unresolved.


### GPUDrive native-safety follow-up — November 6, 2026

[Guarded v02 evaluation](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/gpudrive-i110-v02.md) applies60mph/lower-road limits and the existing native safety stack. Zero recorded collisions/overspeed, but failed merge/progress and intervention checks. Existing accepted policies unchanged; no training.


### 2026-11-06 — bounded continuous GPUDrive repair

[GPUDrive v03](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/gpudrive-i110-v03.md) fixes the steering-to-lane reinterpretation and retains explicit limits; its 1.1-second diagnostic still ends at an unsupported route association, not a completed merge. 23 tests plus 4 subtests pass. Metrics and initial failure preserved; no training or rendering. SUMO-native MAPPO remains the primary path. See living sensor roadmap v24; guide sync pending.


### 2026-11-06 — continuous route repair validated

[GPUDrive v04](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/gpudrive-i110-v04.md) removes the route-mapping blocker while keeping the fixed destination, continuous steering and safety limits. The short CPU run merges and reaches the goal in 28.5 simulated seconds; acceleration interventions and jerk still fail qualification. Tests and full metrics retained. No training, rendering or policy promotion. See living roadmap v25; incremental guide sync pending.


### 2026-11-07 — early crossing found; longitudinal comfort improved

[GPUDrive v05](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/gpudrive-i110-v05.md) reduces scalar longitudinal jerk with a transparent external filter while retaining all final guards. One short CPU run and saved baseline metrics show continued arrival but an unconnected early ramp exit in both versions. Mainline occupancy was insufficient to certify proper merging. Raw actions are still changed99.29%; no acceptance/promotion/training. Forty tests plus 16 subtests pass. See living roadmap v26; next transfer work is merge-corridor/steering validation. Guide sync pending.


### 2026-11-07 — MAPPO plan from GPUDrive findings

[The saved plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/mappo-gpudrive-lessons-plan-v01.md) transfers merge validity audits, transparent control-stage metrics and anticipatory smooth gap alignment to flow117/SUMO MAPPO. Reference qualification remains blocked; training stays disabled and no initializer is selected. Proposed cheap checks precede existing full gates and the paired pilot within its reconciled budget. No runtime changes or runs this milestone. See living roadmap v27; guide sync pending.


### 2026-11-08 — Teacher-free MAPPO learning and bounded restart completed

[Flow RL v01](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v01.md) is the first trained flow117 experimental actor, with native SUMO motion and no teacher losses/alignment reward. Two sequential rounds with terminal review reduce four-case pooled interventions to 7.61%, including a stable I-110 merge at 0.67%; comfort and broader acceptance remain open. Original teacher-assisted qualification failures are preserved. [Actor/contract](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/policies/versions/highway-flow-rl-v01/README.md) published without promotion; living roadmap v28 records next actions. No third run, held-out test or physical validation. Guide incremental sync pending.


## November 8 - Recorded flow117 SimReady merge replay

[Final pilot video](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v01.md#november-8-frozen-policy-merge-video) shows the round-two actor on its matched I-110 development case, with SimReady main car and lightweight traffic. Exact metric reproduction, 25 seconds at normal speed, verified video/poses/assets. Visualization only; no training, sensors, physical validation or acceptance promotion.


## November 8 - MAPPO velocity diagnosis

[Offline speed and command analysis](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-velocity-analysis.md) separates native entry braking from learned speed/route problems. Next: isolate minor-junction behavior, then ending-lane detours and cruise behavior, retaining full-route/per-car metrics. Saved CSV and charts; no new simulation, training or promotion.


## November 8 - Next flow117 improvement plan

[Flow117 v02 proposal](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v02-plan.md) separates native junction modeling from learned route/speed behavior. Keep collision/right-of-way protection, test counterexamples and whole-route performance, then present a resolved configuration before learning. Planning only; existing results and actors preserved.


## November 8 - Flow117 v02 prepared for review

[Implementation and configuration](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v02.md) separates native visibility behavior from learned speed/route choices. Zero-update runtime checks and 158 tests pass; the frozen policy remains unaccepted and its full-route replay exposes the ending-lane stop. New cruise and detour rewards are ready for a bounded 30,000-decision / 900-second pilot after configuration approval. No training or held-out evaluation occurred; metrics and failures are preserved.


## November 8 - Adjacent native traffic comparison

[Saved-replay comparison](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v02.md#november-8---speed-comparison-with-adjacent-native-traffic) shows the frozen MAPPO car still has speed oscillations while its native neighbor accelerates steadily. Metrics and unsmoothed plots are retained; different starts and route duties are explicit. No new simulation or learning. Next action remains review of the v02 training configuration.


## November 8 - Reward revision plan after native comparison

[Proposed reward revision](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-reward-revision-plan.md) replaces the ineffective-in-dip cruise addition with a context-valid speed objective, reshapes comfort and strengthens the optional-detour penalty. Saved-state audit and target qualification come before final configuration or training. Research informs the design; candidate weights are not validated. Existing safety gates, policy ABI and study budget are preserved. No new simulation or learning.

## Historical sensor milestones integrated November 8

October 26: [seven-camera v09 source](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/seven-camera-v01.md) passed bounded native
capture, projected-target visibility, composition and moving-mount checks. This
is a camera-rig milestone only; learned surround perception, Cosmos, sensor
fusion and camera-policy training remain open. No new training was launched.

October 26: [v10 roof LiDAR](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/roof-lidar-v01.md) passed combined capture with all
seven cameras and tall targets around the car. Small side targets at 2–6 m were
missed; near-field sensing remains open. No new training or actor change.

October 26: [v11 body-mounted cameras](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/body-camera-v01.md) removes camera roof
stalks, seats compact housings against measured body geometry and retains roof
LiDAR. Combined capture passes; near-field LiDAR and learned fusion remain open.


## November 9 - Smooth speed recovery reward plan

[Review-ready reward plan v03](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-smooth-reward-plan-v03.md) targets the latest highway actor, distinguishes its uncapped absolute jerk from the older v04r2 reward, and defines safe-target-speed/Huber-comfort/detour coefficients plus qualification and evaluation gates. Living roadmap v35 records the next action. These are unvalidated proposed weights; implementation and a resolved configuration come before training approval. No new simulation or learning; guide sync pending.


## November 9, 2026 - v03 reward implementation and saved-trace qualification

Implemented a separate MAPPO v03 objective: pre-action safe-target error (0.30),
uncapped Huber jerk (0.09, 2 m/s3 scale), and first-motion optional ending-lane
detour cost (2.0). Native safety, controls, masks and actor ABI remain unchanged.
89 focused CPU tests pass. Rescored 18,492 saved development decisions; 17,669
have qualified target evidence. The later focal I-110 dip flags 14 avoidable
braking decisions; the tight-gap first dip flags none. Raw CSVs, hashes and
component metrics retained; no new simulator runs or learning. v03 training
remains disabled pending final configuration review and fresh native preflight.
The existing ledger now totals 121.328 seconds; no budget reset.
[Implementation and final config](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v03.md). Guide sync pending.


## November 9, 2026 - v03 round-one training completed, candidate rejected

User authorized the final configuration. A fresh native zero-update preflight
passed; the pilot completed 29,999 active-agent decisions in 294.859 seconds
(18 updates, 444 optimizer steps) without a runtime error. Six matched
development cases retain zero collisions/teleports but fail all case-level
acceptance checks: pooled overrides rise from 4.74% to 10.21%, maximum
uncensored jerk rises from 57.10 to 59.73 m/s3, and stable merges fall from 2/2
to 1/2. The I-110 focal car removes its flagged braking event and optional detour
but worsens interventions and jerk. No promotion, held-out run or second round.
Actor, full checkpoint, traces and per-car metrics are preserved locally; compact
comparison and checksums are committed. Study costs total 418.687 seconds.
[Results](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v03.md#round-one-training-result). Guide sync pending.


## November 9, 2026 - authorized extended v03 continuation

Prepared the user-requested longer continuation: 300,000 additional decisions,
up to eight PPO epochs, 90-minute round cap. Same rewards/safety/scenarios;
warm-start round-one actor/critic, fresh optimizer. The explicit budget profile
preserves all prior ledger costs and adds one required native preflight.
95 CPU tests and fresh zero-update native preflight pass. No third round or
held-out evaluation. [Configuration](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v03.md#authorized-longer-continuation).


## November 9, 2026 - extended v03 completed after spawn repair

The longer eight-epoch continuation completed 298,400 actual learning decisions
(300,000 charged including a 1,600-decision interrupted rollout), 177 updates and
7,130 optimizer steps in 1,738.281 seconds across two training processes. A
short-ramp departure failed after 115 updates; fixed reaction-plus-braking
insertion feasibility, preserved model/optimizer/RNG through an explicitly
recorded checkpoint migration and resumed. The one changed development spawn
was re-baselined. Fleet overrides improve 10.50% to 4.33%; stable merges 1/2 to
2/2; zero collisions/teleports. All six case gates still fail; I-110 focal
overrides remain 32.79%. Candidate retained, not promoted. 127 focused tests
pass; raw journals, checkpoints, costs and compact evidence saved. No third
round or held-out run. Study total: 2,169.579 seconds.
[Results and repair](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-flow-rl-v03.md#longer-continuation-result-and-spawn-repair).


## November 9, 2026 - offline audit of the long v03 policy

Replayed 17,230 saved decisions through the full and exported actors; actions
match, observations are finite and runtime/input hashes verify. The focal
car's 180/549 overrides include 173 lane-end guard decisions. Its speed target
is ineligible on 344 decisions, and no left merge is permitted until 26.4 s;
it requests all four permitted opportunities but stops for 13.6 s. Only 10.51%
of learning samples belong to merging cars; 103/177 rollouts truncate and reset.
Recorded actual reward contributions, optimizer/credit-horizon diagnostics,
mask/native timing differences and evaluation limits. Proposed fixes prioritize
gap formation, full episode coverage and compatible maneuver feasibility before
scalar weight tuning. No runtime changes, training, simulator run or promotion.
[Full audit and metrics](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-policy-audit-v01.md). Guide sync remains pending.


## November 10, 2026 - v04 merge rewards and full-episode training setup

Implemented current-evidence gap preparation and speed targets, potential
shaping, stricter rolling-merge quality, and projected 3.1 s lane-gap masks.
Training now reserves full physical-time episodes and interleaves focused merge
rows. User authorized a 4M-decision / eight-hour run with up to 20 epochs per
update; KL safeguard retained. 116 focused tests and final zero-update native
preflight pass; repeated smoke journals match. Saved-state target coverage rises
205/549 to 545/549, but the frozen-policy full merge still stops 11.7 s and fails
quality. Corrected and retained an initial reporting serialization failure.
Prepared unattended launch, automatic validation and best/latest snapshots;
training results pending, no promotion. [Configuration and evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-rewards-v04.md).
Google engineering-guide sync remains pending.


## November 10, 2026 - v04 long training completed

Completed normally at the declared wall limit after about 7h47m: 3,643,488
learned decisions, 1,298 updates and 34,192 optimizer steps. The final partial
1,600-decision reservation remains charged. Final development results: fleet
overrides 0.42%, I-110 focal overrides/stopped time both zero, stable merges
2/2, zero collisions/teleports. All six final case gates still fail, primarily
jerk; the retained best candidate (update 1078) passes 1/6. Final and best
actors/checkpoints, raw metrics and source hashes preserved; no promotion,
held-out test or additional training. [Results](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-rewards-v04.md#completed-long-run---november-10-2026). Guide sync pending.


## November 11, 2026 - v05 step: peak-jerk diagnosis (saved traces only)

New step on branch `highway-jerk-diagnosis-v05`. Labeled all 26 samples above
5 m/s3 in the v04 final-validation traces. 11 of 16 failing cars exceed the
limit only on their first controlled decision (startup handoff). The 50.76 m/s3
fleet maximum comes from SUMO's own unattributed maximum braking on on-ramp
`mlk_on_0` and its release, not from the actor's request. Policy-owned peaks are
at most 8.46 m/s3. The uncommitted Nov 10 "continuity v05" draft is absorbed as
starting material (no training authorized). No simulation, training or
promotion. [Diagnosis](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md). Guide sync pending.


## November 11, 2026 - v05: native ramp braking explained

The 50.76 m/s3 peak comes from SUMO's minor-link approach rule at junction `n1`.
A ramp car on a yield (`m`) link must stay able to stop at the stop line until
it is within 4.5 m visibility, even with an open link and no conflicting car.
A bounded open-loop replay reproduces the saved run exactly (39/39 steps).
Clearing only the right-of-way speed-mode bit removes the braking. All six
ramp networks in the v05 bank share this junction design (10/20 v04 training
rows). Network, actor-guard and metric-attribution options are listed for
decision; none implemented. No policy, training or promotion.
[Explanation](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#native-braking-on-mlk_on_0-explained-november-11-2026).


## November 11, 2026 - v05: ramp-started acceleration lane networks

Built corrected copies of all six v05-bank ramp networks where the ramp
becomes the acceleration lane (no upstream `sb1_0`), with a parallel final
approach. The ramp link is now priority (`M`) with no foes. Replaying the
saved ramp120 commands removes SUMO's braking entirely (lowest realized
acceleration 0.0 m/s2 instead of -4.5). The only remaining difference is the
ramp's legal speed cap, an open-loop artifact. Historical bank unchanged; no
closed-loop run or training. Closed-loop use needs the `sb1` lane-ID shift
integrated first. [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#corrected-ramp-networks-acceleration-lane-starts-at-the-ramp-november-11-2026).


## November 11, 2026 - v05: frozen actor on ramp-started networks

Integrated the ramp-started networks; lane identities already handle them, so
the change is config-only, now covered by a regression test. The frozen v04
final actor ran on all six ramp layouts, historical vs ramp-started, with the
same merge row and seed (12 episodes, no training). On the corrected networks,
overrides went from 1.25-17.35% to 0%, peak jerk from about 51 to about 12
m/s3 (startup handoff only), and mean speed rose to 0.94-0.96 of the limit.
There were zero collisions, and every case merged. Gates still fail on startup
jerk and merge quality (46% vs 90%). Generalization to other merge designs is
not demonstrated; no held-out geometry exists yet. A stale draft ledger
segment was reconciled conservatively. [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#frozen-actor-on-ramp-started-networks-november-11-2026).


## November 11, 2026 - v05: held-out merge geometry bank

Built and froze the project's first held-out *geometry* bank (earlier
held-out rows only changed demand seeds). It has eight ramp-started merge
layouts outside the trained family: a short 180 m and a long ~1,260 m
acceleration lane, six lanes, a strong curve, a 45 mph road, 3.65 m lanes, a
short ramp, and a long 45 mph ramp. All pass structural checks, and all run in
the environment with native SUMO driving (no policy). Left entries, no
acceleration lane, lane drops, weaving, consecutive ramps and loop ramps need
environment changes and are listed, not faked. The policy has not been
evaluated on the bank yet. [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#held-out-merge-geometry-bank-november-11-2026).


## November 11, 2026 - v05: startup handoff ramp

Added an opt-in `startup` environment mode: legacy behavior, plus a 4 m/s3
comfort ramp only until the car catches up with the actor's first command
(max braking and lower safety ceilings bypass it). Also committed the draft's
missing conditioning hook. On 5 of 6 ramp-started layouts, the frozen v04
actor's peak jerk fell from about 12.5 to 4.0 m/s3 and every per-car check
passes; only merge quality (27-49% vs 90%) fails. On `train-2-lane-ramp120`
the slightly slower start closed a borderline projected-gap lane mask. The
actor then stayed in the acceleration lane until its end (17.9% overrides,
28.9 m/s3), exposing fragile merge decisions. No training. The dev-case run
was blocked by the 60-episode diagnostic budget. [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#startup-handoff-ramp-november-11-2026).


## November 13, 2026 - v05: startup mode on v04 development cases

User raised the v05 diagnostic episode cap from 60 to 80. The frozen v04
actor in `startup` mode on the six v04 development cases: 2/6 cases pass every
gate (v04 final 0/6, best 1/6), and failing cars fell from 18 to 7, with zero
collisions. Remaining failures: historical ramp120 gore braking, I-110
mid-episode jerk (5.3-10.5 m/s3), one following-car intervention and one
avoidable-braking car. Merge quality still fails. No training. [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#startup-mode-on-the-v04-development-cases-november-13-2026).


## November 13, 2026 - v05: remaining jerk peaks explained

Analysis of all 10 remaining jerk peaks in the startup development run, using
policy inputs, policy outputs and SUMO state. Four are the known gore yield on
the historical ramp network. Two are SUMO's ACC car-following law capping
commands that the actor's own guard allows. One is a leader leaving at the end
of the road. Two are the policy reacting in one step to merge inputs switching
on or off at lane transitions, which training barely penalizes (jerk weight
0.0, huber 0.09, against shaping swings of about 1). Fix options are recorded
for decision. No simulation or training. [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#remaining-jerk-peaks-explained-november-13-2026).


## November 13, 2026 - v05: native car-following and road-end fixes

Added two opt-in options. `controlled_car_follow_model: Krauss` stops SUMO's
ACC comfort law from overriding AV commands. `road_end_leader_exit_rule`
exempts only the decision right after a leader leaves the road end. The gate
function is unchanged; a wrapper applies the rule. Frozen v04 actor with
startup mode and both fixes: 3/6 development cases pass (was 2/6), failing cars
fell from 7 to 3, interventions from 0.60% to 0.26%, with zero collisions. Side
effect: on one ramp layout a native car cut in 3 m ahead, because Krauss gives
slower AVs no secure gap (headway 0.34 s, TTC 38 s). No training. [Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-jerk-diagnosis-v05.md#native-car-following-and-road-end-fixes-november-13-2026).


## November 13, 2026 - v06: merge training plan proposed

Proposed plan for merge speed matching (42% and 48% vs 90%), missed-gap
recovery, merge-input jerk spikes and avoidable braking, building on the
never-completed v05 `full` variant. Phases: environment and measurement fixes
with a frozen-v04 re-baseline under the original gate rules, implementation
with tests, an offline reward audit, then a training configuration for user
approval. Nothing implemented, run or authorized. [Plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md).


## November 14, 2026 - v06 Phase 0: Krauss cut-ins and merge-target feasibility

User chose Krauss and raised the diagnostic cap from 80 to 100. A direct SUMO
query shows no Krauss setting prevents the cut-in: when the AV is much slower
than the car cutting in, Krauss requires no gap at any tau. That only happens
after a missed merge, which training targets. An offline audit finds 90% merge
speed matching reachable on I-110 (99% possible; the actor reaches 48%), but
unreachable on every ramp-started layout (49-69% at best), because the
acceleration lane is too short to reach mainline speed. No episodes used.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#phase-0-progress-november-14-2026).

## November 14, 2026 - v06: no network rebuild

User decision: do not rebuild the ramp-started layouts; use only the road
geometry already in GitHub, and train a policy that works on any on-ramp. The
gate stays unchanged, so ramp-started merge-quality failures are expected under
the original rules. Each merge result will be reported beside its physical
ceiling from the feasibility audit (diagnostic only), and training mixes all
existing layouts. The re-baseline now waits only on the road-end decision.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#phase-0-progress-november-14-2026).

## November 14, 2026 - v06 Phase 0c: original-rules baseline

User kept the original road-end rules (no exemption). The frozen v04 baseline
was rescored from saved reports with the unchanged gates, using no new
episodes: development 2/6 cases pass, 4/27 cars fail; ramp-started 0/6, all
failing only the 90% merge-speed rule except ramp120. Each merge is shown beside
its physical ceiling (I-110 0.48 of 0.99; ramp layouts 0.27-0.65 of 0.49-0.69).
Phase 0 complete; Phase 1 next.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#0c-frozen-v04-baseline-under-the-original-rules).

## November 14, 2026 - v06 Phase 1: merge objective implemented (not trained)

New v06 environment and reward module. The merge speed reward tracks the
gate's own target, actor merge inputs fade over 1 s (safety keeps raw values),
the jerk penalty is stronger and paired with a raw-request jerk check, the
merge-guidance potential is continuous, avoidable braking has a small cost, and
an optional missed-gap demand mode exists (a mainline car beside the ramp car in
33/47 native SUMO runs vs 0/48 normally). Weights are provisional pending the
Phase 2 audit. 374 tests pass. No training or policy episodes.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#phase-1-progress-november-14-2026-implemented-not-trained).

## November 15, 2026 - v06: whole-episode command rate limit

User decision: v06 keeps the 4 m/s3 command rate limit for the whole episode
(`rate_limit='full'`, already the default); maximum braking and lower safety
ceilings bypass it, and evaluation still checks the policy's raw requested jerk.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#phase-1-progress-november-14-2026-implemented-not-trained).

## November 15, 2026 - v06 Phase 2: reward weights from offline audit

All v06 terms were re-scored on the 12 saved baseline episodes (34 cars), with
no simulation. Weights: merge_tracking 0.25, jerk_excess 1.50, avoidable_braking
0.25. New: the jerk cost is capped at 10 m/s3, because uncapped emergency braking
outweighed a whole episode. All new terms are costs and none can be farmed. A
smooth merge gains +7 to +25 over the recorded ones. Not trained.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#phase-2---offline-reward-audit-november-15-2026).

## November 15, 2026 - v06 Phase 3: training proposal ready (not authorized)

V06 runner, launch contract and resolved config prepared. MAPPO from v04 best,
20k critic warmup, 300k decisions / 5,400 s in one round, 20 training rows (25%
of merge rows missed-gap), stop rules on any collision or merge speed matching
below the frozen-v04 0.3128. Zero-update preflight passed (1 diagnostic
episode, 79/100). Training waits for user approval.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#phase-3---resolved-training-proposal-november-15-2026-awaiting-approval).

## November 15, 2026 - merge/cut-in revision

[November 15 merge/cut-in revision](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-cutin-2026-11-15.md): approved one-round SUMO MAPPO refinement on existing corrected roads, with explicit native/AV lane-change gaps and actual-decision sampling. 155 tests pass, native qualification remains a launch gate. Preserve existing 3D demos and every historical gate/failure; no new rendering or Isaac job.

## November 15, 2026 - v06 round 5 trained: no improvement, nothing promoted

The approved round completed (289,563 decisions, 2,489 s, no collisions, no
stop rule). Best validation was the starting v04 policy. The final policy
passes 1/8 original-rule cases (start 4/8) and lost 2 of 4 stable merges.
Its requests became jumpier (raw requested jerk up to 20.8 m/s3), and merge
speed matching fell to 0.25. Finding: the whole-episode rate limit alone lifts
the old policy from 2/8 to 4/8. Learning was KL-throttled, with 1-4 optimizer
steps per update. No promotion; no held-out run.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#round-5-training-result-november-15-2026-no-improvement-nothing-promoted).

## November 15, 2026 - merge/cut-in training result

[Retained results](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-cutin-2026-11-15.md#training-outcome-stopped-at-the-declared-regression-gate): 100,728 decisions, nominal merge matching 43.52% -> 39.66% triggered the approved stop; stable merges 4/4, zero collisions/teleports, nominal overrides 0.327%. Raw requested jerk and merge quality remain failures. Only two actual cut-ins in 11 training stress episodes; none in the latest stress validation, so recovery improvement is unproven. Full checkpoint, experimental actor, per-case CSV, metrics and hashes retained. Previous policy remains in place. Next: reliable cut-in exposure and corrected-ramp objective diagnosis before another reviewed configuration. Guide synchronization pending.

## November 15, 2026 - v06 round 5 diagnosis

Read-only diagnosis of round 5. The raw-request jerk failures are almost all the
car's first decision (inserted at 0 m/s2): 14/15 failing cars at the start and 18/20
at the end. Excluding that decision, the start would pass 3/8 rather than 1/8.
The 31-36 m/s3 peaks come from one I-110 car reaching the lane end unmerged and
stopping. Most interventions are the speed-limit guard (3 to 1,644): the
final policy asks for about +0.05 m/s2 at the limit. KL early stopping ended
98/99 updates (median 11 optimizer steps, not 1-4 as first reported). An
acceleration-change action is not indicated.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#round-5-diagnosis-november-15-2026).

## November 15, 2026 - v06 round 6 prepared (not authorized)

Following the round-5 diagnosis (user choice: fix scoring and updates):
- raw-request jerk scored from each car's second decision, with the
  every-decision result still reported;
- 4 complete episodes per PPO update, KL target 0.03 with 10 epochs;
- stop rules: merge speed match below 0.4167, or periodic-validation
  interventions above 5%.

The rest of the configuration is unchanged from round 5. 557 tests pass; a
SUMO smoke run verified the metric and a real merged update. `training_authorized`
is false; this awaits user approval.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#round-6-proposal-november-15-2026-fix-scoring-and-updates).

## November 15, 2026 - v06 round-6 profile launches as round 7

Round index 6 was already charged in the shared ledger by the v07 cut-in run
(100,728 decisions, stopped at its regression rule). With user approval, the
approved profile runs as round 7. The remaining study budget is 6,400 s and
264,622 decisions, which this round will essentially use up.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#launch-correction-runs-as-round-7-november-15-2026).

## November 15, 2026 - v06 round 7 stopped by its merge stop rule

The round-6 profile (run as round 7) stopped at the 100k periodic validation.
Merge speed match fell from 0.437 to 0.343 because one ramp180 car failed its
post-merge window on speed-limit interventions; the other merges were near
their starting values, and I-110 improved from 0.534 to 0.565. Original rules
stayed at 4/8, with peak jerk 4.0 m/s3 and no collisions. Corrections: the
insertion effect lasts 3-4 decisions, not one, so the second-decision rule passes
1/8 at start rather than the predicted 3/8. Updates remain KL-limited because
the policy's action std is 0.04, so a 0.03 KL allows about a 0.03 m/s2 mean
shift per update. Nothing promoted; 5,486 s and 164,372 decisions remain.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#round-7-result-november-15-2026-stopped-by-the-merge-stop-rule-at-100k).

## November 17, 2026 - v06 round 8 (final round) proposed, not authorized

Proposed on the remaining study budget (164,372 decisions, 5,486 s):
- raw-request jerk scored after a fixed 5-decision insertion lag (round-7
  validations: the lag lasts at most 4 decisions; the starting result becomes
  3/8 instead of 1/8);
- KL target 0.1, scaled to the warm start's 0.04 action std (about 0.06 m/s2 of
  mean shift per update instead of 0.03);
- the merge-speed floor reported rather than enforced, because no budget
  remains for another round.

Collision and pooled-intervention stops stay, and speed-limit trims are left to
the existing −0.2 penalty. The config `highway-flow-rl-v06-round8.json` has
`training_authorized=false` and awaits user approval.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#round-8-proposal-november-17-2026-final-round-on-the-remaining-budget).

## November 17, 2026 - merge recovery retrain

[November 17 recovery revision](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-recovery-2026-11-17.md): adds unsaturated merge tracking, safe acceleration alignment and explicit speed-ceiling request cost; learns true command slew while preserving historical gates. Seeded native cut-ins must already be moving at reset and complete into the intended lane. 151 tests, zero-update preflight and three measured cut-in checks pass. Approved round 8: 300k/90min within the existing shared study ceilings, lower actor LR, wider exploration, four episodes/update. Next: review only after completion/failure, retain all outcomes and actual event coverage. No learned improvement claimed; guide synchronization pending.

## November 17, 2026 - v08 finished, previous policy retained

[Completed v08 evidence](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-recovery-2026-11-17.md#completed-retrain-cut-in-coverage-fixed-merge-regression-remains): all 34 training cut-ins and eight validation exposures occurred; 298,361 decisions completed with no collisions/teleports. Final merge matching regressed to 39.36% from 43.52%, despite an early 51.44% result. The final actor failed acceptance and remains experimental. Raw traces, checkpoints, configuration, hashes and compact metrics are retained; no extra training or 3D evaluation. Next: per-scenario/final regression protection and saved-trace diagnosis of I-110 deterioration. Guide synchronization pending.

## November 17, 2026 - v06 final round launches as round 9 under the shared ceilings

Round index 8 was charged in the shared ledger by the v08 merge-recovery run
(298,361 decisions). That run also took the ledger past the v06 study ceilings
(4.63M decisions / 41,400 s). With user approval, the round-8 profile runs as
round 9 under the shared ceilings already used by v07/v08 (4.93M / 46,800 s),
leaving 166,011 decisions and 7,108 s.
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#launch-correction-runs-as-round-9-under-the-shared-study-ceilings-november-17-2026).


## November 17, 2026 - shared training ownership and comparison

[Shared training plan](shared-training-plan.md) and [saved comparison](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/evidence/training-coordination-2026-11-17/comparison.json) now define one Claude/Codex handoff, source ownership, canonical ledger/lock, matched evaluation and completion-only review. Claude-authored v05 lineage is identified; latest separate v06 round 7 is terminal, round 8 is an unauthorized proposal, and no active local training job was found. Later v06 launcher attribution remains unconfirmed. No training/source changes, simulator runs or interruptions; neither candidate promoted. Discovery pointers are installed in both the canonical checkout and existing worktree. Claude acknowledgement and any external run location remain pending; guide synchronization pending.

## November 17, 2026 - v06 round 9 (final round) complete: small merge gains, gates unchanged

The final round ran to the end of the budget (157,957 decisions, 1,523 s, 13
merged updates, 4,608 optimizer steps; round 7 had 236). Merge speed matching
rose from 0.437 to 0.454; I-110 rose from 0.534 to 0.590. All stable merges
held, interventions stayed at 0.26%, and peak jerk was 4.0 m/s3, with no
collisions. Gate counts did not change: original rules 4/8, raw check after the
insertion lag 3/8. The warm start stays "best" on the rank tie-breaker, and the
final actor is kept. Nothing is promoted, and the shared study budget is used
up (8,054 decisions left).
[Details](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#round-9-result-november-17-2026-full-updates-small-merge-gains-no-gate-change).


## November 17, 2026 - common evaluation proposal ready

Verified Claude acknowledgement and round-9 results: both 5c56f76 and b5378eb already existed on the remote shared branch at inspection. Round 9 reports 45.43% merge matching, 4/4 stable merges and 4.0 m/s3 realized peak, but still fails acceptance and uses different lane/scoring semantics. [Shared plan](shared-training-plan.md) now links a disabled, hash-pinned [common evaluation proposal](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/configs/evaluation/highway-shared-2026-11-17.json): three actors, eight nominal plus two cut-in cases, proposed 30 episodes / 900 seconds. No new training/evaluation, branch switch or runtime edits. Isolated Claude worktree and evaluation approval remain pending; old training authorizations are spent. Guide sync pending.


## November 17, 2026 - v09 round-11 proposal awaiting approval

Claude drafted [v09 round 11](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v09.md), a reward-only change on the v06 environment, warm-started from the complete round-9 final checkpoint. Round 9 plateaued because merge-speed tracking is flat after 2 m/s of error (saturated on 37% of I-110 and 53-63% of ramp-start merge decisions), the all-or-nothing quality bonus is never paid, and 99.6% of jerk-excess charges fall in the 5-decision insertion lag. V09 keeps the tracking slope out to 8 m/s, adds a graded quality payment (5 x speed match x neighbor-calm fraction, own-car conditions required), and stops charging the raw request during the insertion lag. Everything else is validated against the round-9 profile. The resolved config (SHA-256 918c313f...) has training_authorized=false; it needs user approval and a +300,000 study decision ceiling (wall clock unchanged, about 2,900 s expected). The merge floor (0.4343) now stops the run. 26 v09 tests pass; two v07/v08 tests fail only because a fresh worktree has no outputs/ network files. No training, staging, preflight or ledger write. Guide sync pending.


## November 17, 2026 - v09 round 11 stopped by the merge floor

The user approved [v09 round 11](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v09.md#round-11-result-november-17-2026-stopped-by-the-merge-floor-at-100k) (config c02a2c33..., the proposal 918c313f... with only the authorization changed). The preflight passed (zero updates, 3.4 s). Training stopped itself at the first periodic validation: 100,457 decisions, 1,084 s, no collisions, merge-speed match 0.211 against the 0.4343 floor. Two of four merging cars lost their stable merge to post-merge override counts (a 5% gate): I-110 merged 6.1 s later and then had 32 of 81 native-realization overrides; the 2-lane ramp-180 car hit the speed ceiling on 6 of 81 decisions. The two ramp cars that stayed stable improved by only 0.007 each. Gate counts unchanged (4/8, 3/8); interventions 0.26% to 0.51%; peak jerk 4.0. The round-9 policy stays best; nothing promoted. Ledger: 5,022,403 of 5,230,000 decisions, 42,600 s of 46,800 s, diagnostic episodes 126/126. Guide sync pending.


## November 17, 2026 - v10 round-12 proposal awaiting approval

Claude drafted [v10 round 12](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v10.md) after v09 round 11 was stopped by its merge floor. Diagnosis from round 11's own records: two validation merging cars failed the stable-merge gate (at most 4 of 81 post-merge override decisions), and training episodes 16-43 had 6 of 17 stable-merge failures (round 9: 2 of 17), four with 47-54 native-realization changes as cars kept requesting small positive acceleration behind slower leaders. Each override cost only 0.2. V10 keeps the v09 terms and adds one: -1.0 per decision the stable-merge tracker counts as an intervention in its 8 s post-merge window, so failing the gate costs more than the largest graded payment. Warm start is round 9 again. One 200,000-decision round fits in the 207,597 decisions left, so no new ceiling; wall clock unchanged (about 2,100 s of 3,300 s); diagnostic-episode cap 127. Config SHA-256 08730eaf... has training_authorized=false. 22 v10 and 26 v09 tests pass; two v07/v08 tests fail only because pytest's temp directory is outside outputs/ (they pass with --basetemp inside it). Expected gain is small. No training, preflight or ledger write. Guide sync pending.


## November 17, 2026 - v10 round 12 stopped by the merge floor

The user approved [v10 round 12](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v10.md#round-12-result-november-17-2026-stopped-by-the-merge-floor-at-100k) (config 779181ac..., the proposal 08730eaf... with only the authorization changed). The preflight passed (zero updates, 3.0 s). Training stopped itself at the first periodic validation: 101,292 decisions, 1,164 s, no collisions, merge-speed match 0.240 against the 0.4343 floor. The new post-merge override cost fixed the round-11 failure: I-110 kept its stable merge (0.590), and training-episode stable-merge failures after updates fell to 1 of 16 (round 11: 6 of 17; round 9: 2 of 17). Two ramp cars instead failed on speed-ceiling clamps at the speed limit (5 and 11 of 81 post-merge decisions; the gate allows 4) from requests alternating around zero. The round-9 actor itself failed the gate in 2 of 9 critic-only training episodes, so one validation seed per case cannot separate this from noise. Merge matching on stable cars did not change. Round 9 stays best; nothing promoted. Ledger: 5,123,695 of 5,230,000 decisions, 43,766 s of 46,800 s, diagnostic episodes 127/127. Guide sync pending.

## November 17, 2026 - Round 9 replay video on the I-110 merge

At the user's request ("use it on the 110 merge and show me a video"), Claude recorded one deterministic episode of the round-9 final policy (`outputs/highway-flow-rl/v06/round-09/last.pt`, 8f056b40...) on the I-110 validation case (seed 6900019) in round 9's own v06 environment, and rendered it as a top-down video. The recording reproduced round 9's validation result for that car exactly: merge-speed match 0.590, merge entry 16.9 s, lateral merge 18.4 s, stable merge passed at 26.5 s, no collisions, interventions 0.46%, peak jerk 4.0 m/s3. The video shows where the 0.59 comes from: the car holds about 33 mph in the acceleration lane from 5 s to 17 s while the merge target rises to 38-40 mph, so it falls below the 2 m/s band from 10.9 s until just after the merge (18.3 s), then reaches 40 mph. The episode was charged to the shared ledger as command `visual_recording` (1 preparation episode, 15.2 s, no training decisions). It is one diagnostic episode beyond the 127 cap, raised by exactly one for this command only; the count is now 128. Scripts: `scripts/record_highway_flow_rl_round9_episode.py` and `scripts/render_highway_flow_topdown.py` (a schematic SUMO top-down view from recorded poses, not photoreal). The recording, frames and MP4 stay in the worktree's `outputs/highway-flow-rl/v06-replay/round9-i110-merge-01`. No training; nothing promoted. Guide sync pending.

## November 17, 2026 - Round 9 replay in Isaac Sim 3D, with published evidence

The user asked for the 3D version of the round-9 I-110 replay and asked that GitHub stay updated in the existing layout. Claude replayed the same recorded episode in Isaac Sim 6.0.1-rc.7 with `scripts/render_i110_merge_replay.py`: 30 s (simulation 2.0-31.9 s), follow camera, Americano v14 SimReady as the followed car. Validation passed: 300 frames encoded and decoded, 0.0 m pose error, static layers and the prepared asset unchanged. It is a kinematic replay of SUMO motion, not a physics test or sensor capture. The renderer gained an optional `--camera-offset` (default unchanged); the sent video uses `30 22 32`. `scripts/stage_highway_flow_isaac_replay.py` stages the recording for the renderer with frames unchanged. Published in the repository layout: a section in the [v06 plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v06.md#round-9-replay-videos-on-the-i-110-merge-november-17-2026), [round-09-replay-video.json](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/evidence/highway-merge-training-v06/round-09-replay-video.json) and three screenshots. The record proves the replay equals the round-9 final validation of that case on all nine compared values, including the full decision journal. Five new tests pass. The MP4 files stay local in ignored `outputs/`. No simulation beyond the one episode already charged, no training, nothing promoted. The clean-clone CI on this branch fails on two inherited tests (`test_highway_merge_cutin_v07`, `test_highway_merge_recovery_v08`) that need local-only ramp networks; the same failure is on the parent Codex branches and is left to their owner. Guide sync pending.

## November 17, 2026 - Highway work through v10 put on main

The user chose to put the current work in `main` instead of opening another stacked pull request ("actually just put it in main", then "Fix tests, then merge"). `main` (`dd640a1`) is an ancestor of `2026-11-17-claude-policy-candidate`, so this is a fast-forward with no conflicts. It carries 54 commits beyond `main` plus this one: the v03 to v10 highway work behind PRs 109, 110, 111 and most of 112, and the round-9 replay evidence. Codex's last three commits on `2026-11-17-codex-merge-recovery` are not included. To keep the clean-clone check green on `main`, two inherited tests now skip, with a stated reason, when their locally generated ramp networks are absent: `test_sparse_five_lane_missed_gap_keeps_a_blocker_without_reseeding` (v07) and `test_seeded_cutins_are_real_adjacent_spawn_pairs` (v08). Those networks live under ignored `outputs/`, so a clean clone never has them; with the networks present both tests still run and pass (15 of 15 in the two files). The skip does not make them pass in CI: that coverage exists only on a workstation that has generated the networks. `main` is moved only after this branch passes the clean-clone check. No training, no simulation, nothing promoted. Guide sync pending.

## November 17, 2026 - v11 merge rule and shield projection: 7 of 8 development gates

The user chose "Test merge rule" and gave Claude autonomy to keep iterating on training, rewards and weights until the development gates are acceptable (held-out evaluation not included). Saved round-9 journals showed the cause of the low ramp merge scores: the policy starts its lane change on the first decision the mask allows, 0.1 s after entering the auxiliary lane, at 29 mph into 50-55 mph lanes. [v11](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v11.md) adds one mask rule: a car that must leave its lane may start that lane change only after matching the gate's own speed target for 4 s, released near the lane end. With the frozen round-9 policy that alone moves the 8 validation cases from 3 to 5 gates (round 14; a 10 s release in round 13 made the I-110 car miss its gap, which is recorded). PPO under the rule (round 15, 197k decisions) regressed to 2 of 8 and was discarded. Round 16 replaced PPO with a supervised projection of the round-9 actor onto the band the command filters would pass: **7 of 8 gates**, pooled merge match 0.876, interventions 0.06%, peak jerk 4.8, no collisions. Only I-110 merge fails. Scripted probes show that gate is reachable when the merging car tracks the gate's target about 0.7 m/s under it while waiting (match 0.994); a guided projection (round 17, scripted labels on pending merges) did not teach the actor that and was not kept (6 of 8). All results are one seed per case; nothing is promoted. Ledger: 5,627,084 of 6,230,000 decisions, 48,251 of 61,200 s, 162 of 168 diagnostic episodes (bounds Claude set for this decision). Google guide sync remains pending.

## November 18, 2026 - Project skill for tuning highway training

At the user's request, a repository-authored agent skill, `tune-highway-training`, was added to `.agents/skills/`. It records how to tune this project's training: name the failing gate and car, read the saved journals, classify the failure layer (measurement, mask timing, filter band, reward shape, optimizer, data coverage, observation), check reachability with a scripted probe, then make one change sized to the shared ledger and judged without tuning on held-out data. Its reference lists rounds 3 to 17 with each change, result and lesson. It authorizes no training. [Project skills](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/project-skills.md#repository-authored-skill-tune-highway-training). Google guide sync remains pending.

## November 21, 2026 - v14 rounds 20 and 21: the stop fix

On the model-exact LA roads (v12–v14 plans), v14 made the policy the only controller of its cars (SUMO's own checks off) and added an optional grade-aware drive limit. Round 20 trained v14 with the drive limit on (194,856 decisions): gates 8 → 7 of 14, merge speed match 0.485 → 0.245, and some cars braked to a stop on open road while their merge target was 14–20 m/s. Re-running its saved actors on its traces showed why: each request mostly repeats the previous request and acceleration, so a small shift becomes steady braking; v06's avoidable-braking cost never applies during a pending merge; and v12's band cost is capped. At the user's direction ("Yes, build and train"), round 21 added a merge-braking cost, a band tail past the cap and a free-road stop rule, with 200,000 more study decisions. Result (193,714 decisions, no stop rule fired): still 8 of 14 gates; pooled interventions 0.86% → 0.46%; stable merges 9 → 10 of 12; no free-road stops in validation (round 20 ended with 180); merge speed match 0.485 → 0.461. All LA merge cases still fail and the focused northbound LA merge still collides. Round 21's checkpoints rank above the round-16 policy on development validation; nothing is promoted and there is no held-out evaluation. One seed per case. Ledger: 6,517,702 of 6,530,000 decisions, 57,275 of 61,200 s, 170 of 170 diagnostic episodes. [v14 plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v14.md#round-21-result). Google guide sync remains pending.

## November 22, 2026 - v14 round 22: a drive-aware reward target, stopped early

On the model-exact LA roads, every case that fails round 21's final validation fails rolling merge quality. At yield lines v14's target starts up to 4.5 m/s above the car and rises at 1.5 m/s², faster than the drive limit allows on the southbound ramp (1.0–1.4 m/s²). One car in each LA 8-car merge case could match at most 63% and 79% of its window even at the 2.0 m/s² cap (90% needed), so those two cases cannot pass that gate at their seeds, whatever the policy does. At the user's direction ("Yes, raise it": 200,000 more study decisions and 2 more diagnostic episodes), round 22 made the reward target and the actor's target inputs drive-aware at yield lines: they start at the car's speed and rise at most min(1.5 m/s², the drive ceiling). The gate and the merge-quality payments keep v14's target, and a diagnostic gate count on the new target is reported next to the gate. Its initial validation reproduced rounds 20 and 21's exactly. The free-road stop rule stopped it at its first check (update 31, 50,678 decisions): the southbound 8-car merge's cars braked to a stop on an open ramp again (21 free-road stopped decisions), and the 4-lane ramp-start case broke; gates 8 → 7, interventions 0.86% → 1.54%. The 120 m ramp-start case improved (overrides 111 → 0). Why case 9 broke is not established: one candidate is that the new target starts at the car's speed, so early braking costs little, but training rollouts were alike in both rounds. No physics recording was made: the round produced nothing better than its start. Nothing is promoted and there is no held-out evaluation. One seed per case. Ledger: 6,568,380 of 6,730,000 decisions, 57,893 of 61,200 s, 171 of 172 diagnostic episodes. [v14 plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v14.md#round-22-result). Google guide sync remains pending.

## November 24, 2026 - v14 round 23: a followable merge-quality gate, stopped early

At the user's direction ("yes redesign"), round 23 made the merge-quality gate one a car can follow. A scripted car that followed the old gate target at LA yield entries matched only 15–66% of its window (90% needed). From a car's first yield-entry decision, the gate now grades a reference that starts at the car's speed, moves toward the plan/road target at −2.0 to min(1.5 m/s², the drive ceiling) with at most 2.5 m/s³ jerk, and restarts from the car's speed after a yield. A car matches within 2 m/s of the span between the reference and the road target. The reward target and the actor's target inputs are the reference, capped by leader and lane-end bounds. In uncharged SUMO checks, a scripted car that follows it passes every gate in the one-car LA merges. Slow, lazy, crawling and stopped drivers fail. The round-16 starting policy keeps 8 of 14 gates, with the same pass/fail in every case. Training (no budget raise) held gates at 8 of 14. Speed match on the new gate fell 0.662 → 0.557 → 0.399, and the merge speed-match floor stopped it at update 56 (102,770 decisions). The southbound 8-car merge's cars braked to a stop again (14 free-road stopped decisions, under the limit of 20), as in rounds 20 and 22. Round 21 dipped at the same update and recovered; round 23 fell further. Why is not established. Nothing is promoted, and there is no held-out evaluation or physics recording. One seed per case. Ledger: 6,671,150 of 6,730,000 decisions, 58,974 of 61,200 s, 172 of 172 diagnostic episodes; any further round needs a budget decision. [v14 plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v14.md#round-23-result). Google guide sync remains pending.

## November 25, 2026 - v14 round 24: three seeds per case, a cut-in charge and drive saturation, stopped early

At the user's direction ("All three", then "approve full": 141,150 more study decisions, 3,500 s more wall time, 4,800 s per round and 2 more diagnostic episodes), round 24 tested the three changes the round-23 diagnosis supported. Each of the 14 validation cases now runs at its own seed and at two new seeds (42 rows). A background car braking harder than 3 m/s² within 40 m behind one of our cars charges that car 0.25 per m/s² of the excess. A clip caused only by the grade-limited drive no longer counts as an intervention. In uncharged SUMO checks, case 9's stable merges pass across request shifts from −0.2 to +0.2 m/s² (before: −0.15 to 0), and cases 9 and 11 fail only on their cut-in emergency at their own seeds. The round-16 starting policy passes 19 of 42 rows, 8 of 14 at the cases' own seeds, and only 4 cases at all three seeds; no merge case does. The free-road stop rule stopped training at its first check (update 32, 51,226 decisions, 3 actor updates): southbound LA merges braked to a stop again (43 → 101 free-road stopped decisions), cut-in braking grew from 279.9 to 422.4 m/s², and merge speed match fell from 0.537 to 0.492. Rows passed held at 19. Four of the last five rounds ended with the southbound merges braking to a stop after a few PPO updates; why is not established. Nothing is promoted, and there is no held-out evaluation or physics recording. Ledger: 6,722,376 of 6,871,150 decisions, 60,196 of 64,700 s, 173 of 174 diagnostic episodes. [v14 plan](https://github.com/hudsonkaneko/hivemind-traffic/blob/17ea4e4/documentation/highway-merge-training-plan-v14.md#round-24-result). Google guide sync remains pending.
