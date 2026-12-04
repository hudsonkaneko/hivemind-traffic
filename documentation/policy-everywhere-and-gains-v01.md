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
