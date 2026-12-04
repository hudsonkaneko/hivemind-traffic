# How production AV stacks handle sensing, tracking, occlusion, control and safety layers (research note v01)

Date: 2026-12-04. Web research only: no code changed, no simulation run.
Labels used below: **[pub]** = stated in the cited source; **[inf]** = my inference or
arithmetic, not stated by any source; **[unverified]** = I could not confirm it from a
primary source in this pass.

## What to take for this project (ranked)

1. **Ramp creep/stop: stop requiring a detection before committing to ramp speed.** Plan the ramp approach against a *phantom* mainline car at the edge of what the car can see, moving at mainline flow speed, and keep a gap choice open until real tracks arrive (phantom agents, reachable sets, POMDP planners that count on *future* observations; §3). The human strategy you describe (come up at speed, adjust to a gap) is that policy. [inf, built from §3 sources]
2. **Ramp: first check that the lateness is real sensing, not a 2.5D model artefact.** 50 of 133 ramp cars more than 1 s late is long for a lidar plus radar suite whose radar is described as seeing hundreds of metres (§1). On an elevated, walled LA ramp a 2.5D sweep could occlude more than a real roof sensor would. [inf, unverified: needs a look at the late cases]
3. **Ramp: use what the fleet already shares.** Policy cars broadcast state, so ramp cars can fold mainline policy cars into their tracks before line of sight, and target a gap with the "virtual vehicle" mapping from the cooperative-merge literature (§6). For non-policy cars, use a prior on flow speed instead of "nothing there". [inf]
4. **Lead braking lag: give the sensor model a direct range-rate (radar Doppler) channel.** Production suites get speed from radar directly rather than from differencing positions (§1, §2). Adding a noisy range-rate measurement removes most of the alpha-beta velocity lag. [inf, from pub sensor descriptions]
5. **Lead braking lag: replace the fixed-gain alpha-beta (beta 0.2) with a constant-acceleration Kalman filter or a 2-model IMM (cruise / braking).** An alpha-beta filter has a built-in steady lag on an accelerating target (§2); an IMM switches its weight to the braking model within a few scans. [pub for the lag; inf for the expected gain]
6. **Lead braking lag, policy leaders: feed the leader's broadcast acceleration forward** (the CACC pattern, §6), so the follower starts braking on the message, not on the track. [inf]
7. **Guard overrides: make the planner budget for its own uncertainty RSS-style** (assume the leader may brake hard within a response time, widen the gap while the track is young or uncertain) so the planner, not the guard, brakes first (§5). Keep the guard independent, as Zoox does (§5). [pub for RSS/Zoox; inf for the mapping]
8. **PhysX jolts: controller side.** Feedforward of road grade from the known LA-model geometry, plus a disturbance observer or integral term for model mismatch, and a jerk-limited command (§4). [pub for the methods]
9. **PhysX jolts: road side.** If the jolts are wheel-contact events at mesh slope breaks (the project's tick log points that way), no controller removes them; real highways use vertical curves, so smoothing the mesh profile is the likely fix. [inf]
10. **Comfort numbers to grade against:** ISO 22179 (full-speed ACC) jerk limits of -5 / -2.5 m/s^3, and a measured jerk just-noticeable difference near 0.5 m/s^3 (§4). Use them to grade merges and the controller, and label them as sourced. [pub]

---

## 1. Sensor suites and simulated sensor models

**What companies publish**

- Waymo SimulationCity simulates both how other road users behave and how the sensors see; it renders effects such as raindrops on sensors and sun glare, and generates whole journeys. Waymo states the aim of closing the sim-to-real gap in both sensing and agent behaviour. [pub] https://waymo.com/blog/2021/07/simulation-city/
- Waymo's own Sim Agents benchmark simulates *object-level trajectories*, not sensor data, and says sensor-data generation was an early goal that use cases have moved past as perception matured. [pub] https://arxiv.org/abs/2305.12032 ; https://waymo.com/open/challenges/sim-agents/
- Waymo 5th-gen suite: lidar, cameras and imaging radar; radar measures velocity directly, works in bad weather and reaches very long range (a motorcyclist hundreds of metres away). [pub] https://waymo.com/blog/2020/03/introducing-5th-generation-waymo-driver/ . The 6th-gen post says imaging radar maps distance, velocity and size in all conditions. [pub] https://waymo.com/blog/2026/02/ro-on-6th-gen-waymo-driver
- NVIDIA DRIVE Sim (Omniverse/RTX) path-traces cameras, radar, lidar and ultrasonics, including lidar beam divergence and Doppler; its radar model covers field of view, antenna pattern, resolution, ambiguities and sensitivity, validated against the real sensor's specification. [pub] https://blogs.nvidia.com/blog/drive-sim-nvidia-omniverse ; https://developer.nvidia.com/blog/validating-nvidia-drive-sim-radar-models ; https://developer.nvidia.com/blog/validating-active-sensors-in-nvidia-drive-sim/
- Cruise used simulated sensors to choose sensor placement for the Origin and checked them against real data. [pub] https://medium.com/cruise/cruise-simulation-sensor-development-be57a5991fe6
- CARLA's ray-cast lidar has per-point noise and random drop-off parameters; its radar returns per-point velocity. [pub] https://carla.readthedocs.io/en/latest/ref_sensors/

**Object-level ("perception error") models: the cheap fleet-scale option**

- Perception Error Models (PEM) skip the sensors and corrupt ground-truth objects directly, with occlusion as one of the error causes (trucks hiding cars). [pub] https://arxiv.org/abs/2302.11919
- Hoss et al. survey perception-error modelling and include suppressing objects in zones out of range or occluded. [pub] https://arxiv.org/abs/2001.11695
- CoPEM extends PEMs to V2X cooperative perception, again at object level. [pub] https://arxiv.org/abs/2211.11175
- A patent describes measuring detection probability as a function of distance, angle and occlusion level and sampling from it in simulation. [pub, patent] https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12528479

**For us [inf]:** our model (2.5D occlusion sweep + detection probability fitted to RTX lidar + held misses) is already the PEM pattern. What production suites add that it lacks: (a) a *radar* channel with direct range-rate and long range, which mostly fixes the speed lag and helps the ramp case; (b) latency as an explicit parameter; (c) false positives. None of the sources gives numbers we could copy; fitting to our RTX runs remains the right approach.

## 2. Tracking and fusion

- **Alpha-beta lag is structural.** Fixed-gain alpha-beta(-gamma) filters are steady-state Kalman filters; the alpha-beta form assumes constant velocity and lags a manoeuvring target. Kalata's tracking index sets the gains from the ratio of manoeuvre uncertainty to measurement noise. [pub] https://en.wikipedia.org/wiki/Alpha_beta_filter ; https://researchdiscovery.drexel.edu/esploro/outputs/journalArticle/The-Tracking-Index-A-Generalized-Parameter/991019173672304721 ; https://www.transnav.eu/html,698.html
- [inf, my arithmetic, check against the code] For a target with constant acceleration a and scan period T, the alpha-beta steady velocity error is about a*T*(alpha/beta - 1/2). With beta 0.2 the lag grows with alpha and T; plug in our alpha and scan period. The onset transient (several scans) and the held misses add to it.
- **IMM**: automotive radar trackers combine a constant-velocity model with longitudinal and lateral acceleration models. [pub, patent] https://patents.google.com/patent/US7079991 . A Chalmers thesis compares motion models in an EKF-based IMM for automotive radar. [pub] https://odr.chalmers.se/bitstreams/88fa7ca2-966c-4276-a312-b7328b38cc52/download . IMM mixing can still lag at manoeuvre onset. [pub] https://arxiv.org/pdf/2511.20294v2
- **Doppler**: radar measures relative velocity directly (Waymo above; also https://arxiv.org/pdf/2609.13307). A classic radar paper notes radar does *not* measure acceleration directly, so acceleration still has to be estimated. [pub] https://apps.dtic.mil/sti/pdfs/ADA467466.pdf
- **Track management**: standard practice is tentative tracks confirmed by M-of-N hits or by an existence probability (JIPDA), coasting on prediction when unmatched, deletion after a miss count; tracks known to be undetectable (e.g. occluded) do not count misses. [pub] https://www.mathworks.com/help/driving/ref/multiobjecttracker.html ; occlusion-aware existence modelling: https://publikationen.bibliothek.kit.edu/1000081430/16215537
- [inf] Our "misses held for a couple of scans" + 1 s memory is coasting. The useful additions are: count a miss only when the track should be visible (our sweep knows this), and carry a covariance so the planner knows how much to trust a young or coasted track.

## 3. Occlusion reasoning and on-ramp merging

**Occlusion**

- Phantom agents: occluded areas get hypothetical road users at the visibility edge; FRENETIX-Occlusion and a reachability paper use them to set speed limits near occlusions. [pub] https://arxiv.org/html/2402.01507v1 ; https://arxiv.org/abs/2306.07004
- Occlusion-aware MPC uses forward reachable sets of possible hidden agents under worst-case assumptions. [pub] https://arxiv.org/abs/2211.09156
- A game-theoretic occlusion planner argues earlier methods ignore the ego's *future* ability to respond to things that are currently hidden, which makes them over-cautious. [pub] https://arxiv.org/abs/2105.08169
- Hubmann et al. (BMW) POMDP planner: approaches occluded areas far less conservatively than a current-field-of-view baseline, because future observations are part of the policy. [pub] https://researchgate.net/profile/Constantin-Hubmann/publication/335083227_A_POMDP_Maneuver_Planner_For_Occlusions_in_Urban_Scenarios/links/5d4dc57ca6fdcc370a89c91e/A-POMDP-Maneuver-Planner-For-Occlusions-in-Urban-Scenarios.pdf
- Mobileye RSS includes caution in limited-visibility areas among its rules. [pub] https://www.mobileye.com/technology/responsibility-sensitive-safety/

**Merging**

- Gap selection as a matrix game plus branch MPC (a trajectory tree over the other drivers' possible modes), tested on real merge data. [pub] https://arxiv.org/abs/2311.14916
- Leader-follower game controller with MPC for forced merges, 97.5% success in their simulations and NGSIM tests. [pub] https://arxiv.org/abs/2112.07624
- POMDP on-ramp merging. [pub] https://arxiv.org/abs/2412.07567
- Waymo began driverless freeway rides in Nov 2025 with the same stack and sensors as urban driving, tuned for highway speed. [pub, press reports, not Waymo's post] https://www.axios.com/2025/11/12/waymo-self-driving-cars-freeways

**For us [inf]:** the creep-then-stop pattern is what a planner does when "no track" is treated as "unknown, so slow down" and "stop at the merge end" is the only plan it can prove safe. The literature's fix: (1) phantom car at the visibility edge with mainline speed; (2) a speed profile that keeps *both* "speed up into the gap ahead" and "drop in behind" feasible until the tracks arrive; (3) stopping at the nose only as the fallback branch. No source found does exactly highway on-ramp + hidden mainline cars; this is assembled from the urban/intersection work.

## 4. Planner/controller split and low-level control

- Apollo (open source, Baidu): planning and control run as separate timer-driven modules; longitudinal control is a cascaded PID plus a calibration table mapping (speed, desired acceleration) to throttle/brake, built offline from about 20 minutes of data and updated online. [pub] https://apolloauto.readthedocs.io/en/latest/specs/Apollo_2.0_Software_Architecture/ ; https://apolloauto.readthedocs.io/en/latest/howto/how_to_tune_control_parameters/ ; https://arxiv.org/abs/1808.10134 . Commonly quoted rates (planning ~10 Hz, control ~100 Hz) [unverified in this pass].
- Road grade: an ADRC speed controller uses an extended state observer for total disturbance plus feedforward with slope from an HD map (road test error under 0.5 km/h). [pub] https://mdpi.com/2076-3417/9/16/3339/html . A disturbance observer estimates slope for truck platoons instead of a slope map. [pub] https://people.kth.se/~kallej/papers/vehicle_vsd19.pdf . Integral acceleration tracking removes static error under grade and model mismatch. [pub] https://www.mdpi.com/2075-1702/13/2/163 . Using *future* road grade improves tracking at grade changes. [pub] https://mediatum.ub.tum.de/doc/1486841/document.pdf
- Comfort: ISO 22179 (full-speed-range ACC) sets negative jerk limits of -5 / -2.5 m/s^3 without stated empirical grounds; a measured jerk JND of about 0.53 m/s^3. [pub, as reported by] https://eprints.whiterose.ac.uk/id/eprint/216873/ . A trajectory framework uses +/-0.9 m/s^3. [pub] https://arxiv.org/abs/2509.01291 . A simulator study found discomfort rises with acceleration amplitude. [pub] https://repository.tudelft.nl/record/uuid:843a40c2-0fc1-4478-b7ce-e1c9f1cc610e . ISO 15622 (ACC) deceleration/jerk numbers: [unverified], the standard is paywalled. https://www.iso.org/standard/71515.html

**For us [inf]:** our C3 controller (acceleration + path command to torque/brake/steer) is the Apollo pattern. The missing pieces are a grade feedforward from the known LA-model profile (preview of the coming slope, not only current slope) and a jerk-limited command. A slope *break* in the mesh is a step in grade; a feedforward follows it at best, and a wheel hitting a kink is a contact event the controller can't remove. Smoothing the vertical profile is the road-side fix.

## 5. Learned policy vs rules, and safety layers

- Waymo ChauffeurNet: pure imitation was not enough even with 30M examples; they added synthesized perturbations and losses for collisions and leaving the road. [pub] https://arxiv.org/abs/1812.03079
- Waymo Wayformer and MotionLM (motion forecasting), and a 2025 scaling study: loss follows a power law in compute, and the gains carry into closed-loop planning in simulation. [pub] https://arxiv.org/abs/2207.05844 ; https://arxiv.org/abs/2309.16534 ; https://arxiv.org/abs/2506.08228 ; https://waymo.com/blog/2025/06/scaling-laws-in-autonomous-driving/
- Waymo EMMA (Gemini-based end-to-end research model) lists limitations including no lidar/radar input and high compute. [pub] https://arxiv.org/abs/2410.23262
- Waymo safety methodology papers (process, not architecture). [pub] https://arxiv.org/abs/2011.00054 ; https://arxiv.org/abs/2505.09880
- Tesla FSD v12: Tesla's release notes describe an end-to-end network replacing over 300k lines of C++. [pub, via press quoting the release notes; Tesla has published no paper] https://electrek.co/2024/01/22/tesla-releases-fsd-v12-last-hope-self-driving/
- Zoox: an independent collision-avoidance system checks the main planner's trajectory with its own perception and algorithms and can intervene. [pub] https://jobs.lever.co/zoox/01ff8f1c-eda8-4c45-9cca-b4461d8757d5 ; patent https://patents.justia.com/patent/11124185
- Mobileye RSS: a formal model of safe distances (longitudinal distance from response time, max acceleration during response, min/max braking) and responsibility rules, including cut-ins. [pub] https://arxiv.org/abs/1708.06374 ; https://www.mobileye.com/responsibility-sensitive-safety/
- Aurora: safety case framework with a "fail-safe" principle. [pub] https://aurora.tech/blog/aurora-unveils-first-ever-safety-case-framework
- Motional nuPlan: sophisticated rule-based planners still beat purely learned ones in closed loop; an IDM-based rule planner (PDM-Closed) won the 2023 challenge. Caveat: that advantage shrinks with more reactive (learned) background agents. [pub] https://arxiv.org/abs/2403.04133 ; https://arxiv.org/abs/2306.07962 ; https://arxiv.org/abs/2511.10403

**For us [inf]:** our rule driver plus independent guard matches the Zoox/RSS pattern. A guard override is a symptom that the planner's own margins assume better state than it has. RSS-style margins computed from the *tracked* state plus its uncertainty should move braking into the planner.

## 6. V2V cooperative merging (brief)

- Survey of CAV coordination at intersections and on-ramp merges (centralized and decentralized). [pub] https://www.osti.gov/servlets/purl/1328275 ; https://www.ornl.gov/publication/survey-coordination-connected-and-automated-vehicles-intersections-and-merging-highway
- "Virtual vehicle" merging: project ramp and mainline cars onto one virtual lane before the merge point so merging becomes car following (Uno 1999; Lu, Tan, Shladover, Hedrick at PATH). [pub, as summarised in] https://arxiv.org/pdf/2103.15047v2.pdf ; https://escholarship.org/content/qt9sn473bg/qt9sn473bg.pdf . A 2025 paper says plain virtual-vehicle mapping ignores lane speed differences. [pub] https://web3.arxiv.org/pdf/2507.11621
- CACC review (feeding the leader's communicated acceleration forward). [pub] https://arxiv.org/abs/1809.02867
- Multi-agent RL for on-ramp merging in mixed traffic. [pub] https://arxiv.org/abs/2105.05701

**For us [inf]:** we already share state by message. With sensors on, the cleanest split is: own sensors for non-policy cars; messages for policy cars (with the late/lossy message model we already have); one tracker fusing both. The virtual-vehicle mapping gives the ramp car a gap target before it can see the mainline.

## Gaps and caveats

- No company publishes its fleet-scale sensor-noise numbers; all fitting has to stay ours.
- No primary source found on highway on-ramp merging with hidden mainline cars specifically; §3 recommendations are assembled from adjacent work.
- Search-tool summaries were used for some sources; claims above are kept to what those summaries and abstracts state. Read the full papers before quoting numbers in the paper.
