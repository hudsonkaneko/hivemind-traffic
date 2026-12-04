# The policy on the whole LA model, and scenes where its effect can be measured (ideas v01, nothing built or run)

Branch `2026-12-03-isaac-live-test`, December 3, 2026. The user asked two things:

> "think of how we can change the current setup to reflect that idea better. basically make it easier to show in
> data that the policy makes the traffic better. for example we could add artificial traffic somewhere and make the
> policy vehicles go through the traffic more efficiently"

> "the policy should drive on all sections wdym it's only on the adams section"

This note answers both. It is ideas only: nothing in it has been built or run.

## 1. Why the policy drives only on the Adams section today

The live scene runs the benchmark's own environment, `HivemindEnv`, and inside it the driver `rule:hivemind-v05`
(expert v12 plus calls). The driver itself is not tied to one road. It reads cars' positions, speeds, lanes and
routes, and a lane graph (`ContinuousMotionLaneGraph`) that is built from whatever SUMO network it is given.

The environment around the driver *is* tied to one corridor, in three ways:

- **Routes.** The population and merge environments build routes from five fixed road pieces and one ramp:
  - `environments/highway_population_env.py:42` and `:113`: `sb1 sb2 sb3 sb4 sb5` and `mlk_on`;
  - `environments/i110_merge_env.py:57`: the same.
- **Car slots.** The benchmark has 24 car slots (`agent_0` to `agent_23`, `traffic/live_loop.py:47`). So at most 24
  cars are ever the policy's.
- **Pinned files.** These files are pinned (fixed hashes), so the live test may not edit them.

Only two LA corridors were ever cut from the model for the benchmark: `la-110-sb-adams-onramp` and
`la-110-nb-pasadena-onramp`. On the rest of the model, SUMO drives.

## 2. Ways to put the policy on every section

| Option | What it is | Gain | Cost and risk |
|---|---|---|---|
| A. Both corridors | Run the Pasadena corridor as a second policy section next to Adams | Two sections, a day's work | Still two short stretches, still 24 cars each |
| B. A whole-model environment (recommended) | A **new** environment file over the whole LA network (`traffic/la_loop_network.py` builds it). Routes come from the loops, so no car leaves. It has N slots instead of 24 and uses the same driver code unchanged. No pinned file is edited | The policy can drive anywhere, at any share, up to 100% | v05's rules were made and checked for two merge shapes (a yield ramp and the I-110 lane end). The model also has weaves, lane drops and interchange ramps that the rules have never seen. The per-car lane distances (Dijkstra) run over 296 lanes instead of about 40, so speed is unknown. A probe has to come first |
| C. A light network-wide controller | v12's car-following and gap test plus the calls, applied over TraCI to any car, without the benchmark environment | Scales to hundreds of cars | It is no longer the benchmark's driver: results would not carry over to the benchmark rows |

**Recommended first step for B, a probe.** Build the environment and run 24, then 100, then 300 policy cars for
60 s on the whole model. Record:

- the step time;
- the driver's failures (exceptions, cars with no lane graph answer);
- collisions;
- where the cars stop.

If it holds, the live scene's share slider then covers the whole model, and the paper's sweep can use it.

## 3. Scenes where the policy's effect can show up in the data

Cooperation can only help where traffic is strained:

- **Light traffic.** Every driver does about as well, so a sweep there shows nothing, whoever drives.
- **Near capacity.** The benefits that published work on automated and cooperative vehicles reports appear near
  capacity, at bottlenecks and in stop-and-go waves.

So the change is to **give the scene the problems cooperation addresses**, and then measure. Ideas, with what each
would measure:

1. **Ramp at capacity (we already have it).**
   - What exists: the Adams ramp built a standing queue with every car SUMO-driven. In a 150 s headless check, all 8
     ramp cars stood at the ramp end at 50, 100 and 150 s. With 24 policy cars, 1 of 8 stood at 50 and 100 s and
     8 of 8 at 150 s.
   - Measures: ramp delay, queue length, merge rate per minute, and total delay of all cars, main road included.
   - Caveat: that is one ungraded check. SUMO's yield rule never finding a gap is also a known SUMO weakness, so a
     reviewer will want the baseline with SUMO's own cooperation settings raised (`lcCooperative`, `lcAssertive`) as
     well.
2. **A lane closure or work zone ("artificial traffic").**
   - The scene: close one or two lanes on a loop for a stretch, so traffic must zipper-merge, which is a cooperative
     merge.
   - Measures: discharge flow through the closure, queue length upstream, hard braking, and total delay.
   - Comparison: the same closure at shares of 0, 25, 50 and 100%.
3. **Stop-and-go waves on the loops.**
   - The loops are ring roads. At high density, SUMO drivers with their random imperfection (`sigma`) form waves.
   - Known results: Sugiyama et al. (2008) showed this jam with people driving on a circle. Stern et al. (2018)
     showed one automated car damping such waves.
   - Measures: speed variance, wave count, fuel or energy proxies, and throughput.
   - Caveat: v12 is a follower, not built to damp waves. This would need a smoothing rule, a new behaviour.
4. **A stalled car or a slowdown.**
   - The scene: one lane blocked for 60 s.
   - What cooperation could do: our cars tell each other early and change lanes ahead, so fewer cars brake late.
   - Measures: a braking cascade (hard brakes behind the incident), the queue, and recovery time.
5. **Close following raises capacity.**
   - The close line (hive-mind piece 1) held 7.9 m gaps at 60 mph in SUMO.
   - What to test: at high shares, more cars fit per lane, and the maximum flow rises.
   - Measures: a fundamental diagram (flow against density) for each share, which is a standard figure.
6. **A demand sweep.** For each scene above, raise the demand step by step until the road breaks down, and plot each
   measure against demand for each share. This shows *where* the policy helps, and also where it does not.

## 4. What keeps it honest

Making the effect *visible* is fair: it means choosing strained scenes and measuring all traffic. Making the result
*come out* a certain way is not, and a reviewer would catch it. Rules for any of the above:

- **Same baseline conditions.** The baseline drives the same roads, demand, closures and seeds. The only change is
  who drives our share of cars.
- **No weakened baseline.** SUMO keeps its default parameters. A second baseline with SUMO's cooperation settings
  raised shows the gain is not only SUMO's weakness. Expert v12, without calls, is the non-cooperative arm.
- **Measures fixed before running.** The measures and the pass rule are written down first. Report every scene,
  including any where the policy does not help.
- **The whole fleet.** Count every car, SUMO's included. An earlier result showed why: v06 made ramp cars merge
  3.9 s sooner, but the other cars lost 29.1 s against the ramp cars' 33.6 s.
- **Independent samples.** Count independent traffic patterns (road × seed × demand), not rows. Use paired
  comparisons with confidence intervals.
- **Label the method.** Everything is SUMO, then kinematic replay. Physics is a separate check.

## 5. Decisions for the user

1. Build option B's probe (a new environment file over the whole LA model, nothing pinned edited)? Recommended.
2. Which scenes to set up first? Recommended: 1 (ramp at capacity, already there), then 2 (lane closure). Scene 3
   needs a new wave-damping rule.
3. The paper's sweep plan (arms, measures, statistics, cost) is still to be written; it would use the scenes chosen
   here.

## 6. Any road, driving from sensors (the user's follow-up)

The user asked: "if we wanted it to work on any road how complicated would the setup and follow through be. think
like sensors".

**What the drivers read today.**

- *The rule drivers.* The chain is expert v3 → v5 → v8 → v11 → v12 → `rule:hivemind-v05`, which imports
  `traffic/hivemind_*`. These drivers read the simulator's ground truth: every car's position, speed, lane and
  route. They read the corridor's lane graph and its route distances, and they read the two merge shapes the
  scenario names (a yield line, the I-110 lane end). `hivemind_driver.py` alone reads `env.states` / `env.graph` /
  `.distances(` about 30 times, and v3 and v12 about 14 more.
- *Messages.* These are already modelled like a real radio (`traffic/hivemind_channel.py`): 250 m reach, a 0.1 s
  delay and loss.
- *The learned policies.* Their 99-field observation is already ego-centric: local features, merge features and six
  message slots. But the merge features assume the scenario's known merge point.

**A sensor-style stack that works on any road.** New files only; no pinned file is edited.

| Layer | What it does | Size and risk |
|---|---|---|
| 1. Map horizon | From any lane graph (`lanegraph.json` or a SUMO network), each car gets the next ~300 m of its own route: its lanes, lane ends, merges and their type (yield, zipper, weave), exits it must take, speed limits | Moderate. The work is classifying any junction into the few event types the rules know, plus the new types they don't (weave, exit, left-side merge) |
| 2. Sensors | An object list per car: cars within range (e.g. 200 m ahead, 100 m behind, about 100 m to the sides), put in the car's own lanes by the map. Optional noise, dropouts and occlusion. From SUMO (TraCI context subscriptions, which scale well) | Small for ideal sensors; more for realistic noise and occlusion. RTX lidar/radar in Isaac is a separate, costly step |
| 3. Driver on sensors | v12 and v05 rewritten to read only: their own state, the object list, the map horizon and delivered messages. A helper's distance to a merge point comes by message (each car sends its own horizon), not from ground truth | The largest part: about 1,500 lines across the chain. The rules were built and checked for two merge shapes only, so weaves, exits and lane drops are new behaviour, not just plumbing |
| 4. Generic environment | Any network, routes over its circulating set (done for the LA model), N slots, any share up to 100%, measures over all cars (delay, throughput, hard braking, time-to-collision, collisions) in place of the corridor's merge gate | Moderate. The measures are what a paper needs anyway |
| 5. Proof it carries over | (a) On the benchmark's Adams and Pasadena rows, the sensor driver must match v05's results before it is trusted anywhere. (b) Small test scenes, one per road shape. (c) The whole LA model. (d) One road it has never seen, e.g. another OpenStreetMap freeway, to back "any road" | The longest part. Every new road shape can show a new failure |

**Effort, my estimate, not measured.** Several weeks, done in phases. Most of it is layer 3 and step 5. Layers 1, 2
and 4 are plumbing measured in days.

**What it buys.**

- The policy drives everywhere, at any share.
- Every scene in section 3 becomes possible.
- The paper's claim becomes stronger: decisions use only what a car could sense or be told, not the simulator's
  ground truth. Today's drivers reading ground truth is a weakness a reviewer would raise.
- Sensor driving is usually faster per car than today's route-distance search over the corridor's lanes.

**Risk.** Generalising the rules may lose some of v05's performance on its own two corridors. Step 5(a) measures
that before anything else.

**A learned policy on these inputs.** A learned policy could later train on many roads with the same ego-centric
inputs. That is training and needs the user's yes.

## 7. The sensor work that already exists, and what lidar on every car would cost

The user asked: "didn't we have sensors wired up at some point? look for that work in github it used lidar and
semantic maps. wait how would that affect performance if we had all cars running lidar".

**Yes. It is in `main`, from September and October 2026.** It was merged through pull requests #73
(roof-lidar-rig), #75 (perception-preparation), #79 (semantic-lidar-fusion) and #81
(segmentation-refinement-preview), on top of earlier lidar commits.

| Work | What it did | Where |
|---|---|---|
| Live RTX lidar control | One car drives from its own lidar: stops for an obstacle, follows a lead car, passes a stationary obstacle and returns | `documentation/live-lidar-demo.md`, `lidar-avoidance.md`, `realtime-lidar.md` |
| Two-car lidar cooperation | Each car has its own RTX lidar and its own tracker (returns → boxes → tracks → speeds), plus car-to-car messages with delay and loss. 8 of 9 cases passed; the 2-minute case missed its timing gate | `documentation/cooperative-lidar-summary.md`, `scripts/cooperative_lidar_drive.py` |
| Sensor car | Car v14 with 7 cameras and 5 lidars (one on the roof, four near-field) | `documentation/roof-lidar-v01.md`, `perception-preparation-v01.md` |
| Semantic maps | Camera semantic masks projected onto lidar returns, about 99.95% label accuracy with the simulator's own (ground-truth) masks. A SegFormer B0 preview reached 86.06% mIoU, with generic-obstacle recall at zero. The six-class segmentation head is untrained | `documentation/semantic-lidar-fusion-v01.md`, `segmentation-refinement-preview-v02.md` |
| Input audit and roadmap | Each of the old 27-feature actor's inputs mapped to the sensor that would supply it; a staged roadmap to a sensor-driven car | `documentation/sensor-input-audit.md`, `sensor-driven-training-roadmap.md` |

**What it is not.**

- None of these files names the LA model. The fixtures were straight test roads and the older I-110 scene.
- It is not connected to expert v12 or `rule:hivemind-v05`. Those were written later and read simulator state.
- It covered one or two sensor cars, never a fleet.

**Measured cost, from the saved results on this workstation (RTX 5070).**

| Setup | Result |
|---|---|
| 1 car, 1 lidar (light profile: 32 beams, 10 rotations/s, 230,400 points/s), headless, 60 s | Held real time. Rendering took 21.8 s of the 60 s, so about a third of the time budget went to one lidar plus the scene |
| The same with Isaac's window | Rendering 31.2 s of 60 s |
| 2 cars, 1 lidar each | Held real time (0 late control ticks in 8 of 9 cases) |
| 1 car, 5 lidars + 7 cameras (64 beams each, saving captures at 2 Hz) | 162 ms per 0.1 s step on average, about 0.62 of real time |

**Lidar on every car: an estimate, not a measurement.** We never ran more than two lidar cars. Extrapolating from the
runs above, on the assumption that cost grows roughly with the number of sensors and rays:

- **About 5 lidar cars** with one light lidar each might still hold real time.
- **24 policy cars** with one light lidar each: several times slower than real time.
- **All 2,000 cars:** not feasible live on one GPU. That is hundreds of times the measured load, before video
  memory.
- **Every lidar car also needs perception.** Clustering and tracking run per car on the CPU, and a segmentation
  network per camera if semantic maps are wanted.

**What this means for the design: three tiers of sensing.**

1. **Object-list sensor from SUMO, for every car.** Cars within range and line of sight, with optional noise and
   dropouts. The cost is close to nothing, and it scales to 2,000 cars. This is layer 2 in section 6.
2. **A cheap 2D ray-cast against car outlines, optional.** A few hundred rays per car in NumPy or on the GPU. It
   gives real occlusion (a truck hiding the car behind it) at a small cost.
3. **RTX lidar and semantic cameras on a few hero cars** (1 to 5), using the existing v14 sensor car and the fusion
   code. Two uses:
   - portfolio films that show what a car senses;
   - calibrating tiers 1 and 2: measure at what range and behind what occlusion the real lidar pipeline detects a
     car, and set the cheap model's range, miss rate and noise from that. The paper can then say the fleet's
     sensor model was fitted to a simulated lidar.

The existing tracker's output (boxes, tracks, speeds) is the same kind of object list tier 1 produces, so a driver
written for tier 1 can run on a hero car's real lidar pipeline without change.
