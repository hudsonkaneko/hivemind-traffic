# Vectorization plan v01: making thousands of policy cars practical in the LA sandbox

December 11, 2026. Branch `claude/project-thread-mj8nf8`. It starts from the integration branch
(`claude/project-thread-4p1z0m`, PR 119), with scale stress (PR 121) merged in. Cloud container, 4 cores, SUMO 1.27.1
(libsumo). Measured with `experiments/scale_bench.py`: share-sweep cell, `hive` arm, route layer and cooperation, seed 1.

## What was asked

The user: "for now just focus on the vecotirzonal plan and optimization". Then, on lean bookkeeping: "if it's
insignificant just focus everything on vectorizing". The coordinator asked for the hot paths, what each layer
needs per step, how to vectorize, the expected speedup and effort per step, and a way to verify identical driving.

## Where a step goes (1,000 cars, 100% share, 885 policy cars, py-spy, before this branch)

4.3 s a step. The environment's step is 85% of it, and the driver's decisions are 13%.

| Part of a step | Share |
| --- | ---: |
| Route searches between two cars (rear neighbour, merge context), with their `allowed` sets and Dijkstra misses | about 45% |
| Flow context (needed by the driver: `flow['entry']`, read by v15/v16 `decide`) | 30% (overlaps the row above) |
| Speed target and gap plan (`_v14_target`, read by the driver's `_target` through `env._v14_cache`) | 15% |
| Driver: rule expert, route layer, cooperation | 13% |
| Pure bookkeeping: rewards, stats, infos, observation vector, message byte counts, merge-quality grading | about 10 to 15% |

### What each layer actually reads

- **Driver** (`v16_rule_expert_v8/v12`, `hivemind_driver`, `ramp_driver`): it reads `env._context` (lane neighbours),
  `env._mask` and `env.maneuvers`. It also reads `flow_context` (the give-way entry), `env._v14_cache[agent]['target']`
  (its speed target, which the environment works out inside its *reward* hook), `env.graph.distances`, and one
  number of the observation, the ceiling at index 43.
- **Route layer and cooperation:** the driver's interface, plus `env.states`, `env.maneuvers` and the lane graph.
- **Metrics** (goal legs, window burden, FleetSafety): SUMO state and the trip records. They read no training term.

**So lean mode is not worth it.** The "reward" path holds the driver's speed target, and the observation path holds
the flow context. What can really be skipped is about 10 to 15% of a step (about 1.1 to 1.2x). That would take
careful work in a 15-level environment stack, for a small gain. **Dropped** (the user's decision).

## Done on this branch: steps 1 and 2 (exact, same driving)

`traffic/pair_prefilter.py`, installed by `la_sandbox._install` (`PAIR_PREFILTER = True`).

For each pair (policy car, car near it), the rear-neighbour search and the merge context's `_signed_progress` ran a
Dijkstra search over *both cars' routes joined*. Every pair is a new route, so the caches always missed. Now:

1. **No road, no search.** One search over the whole lane graph per start lane and direction is kept for the run.
   A route's graph is part of the whole graph, so its distances are never shorter. If the whole graph does not
   reach the other car's lane within the limit, the original answer is "not connected", and it is given at once.
2. **Shortest path on the route.** If every lane on the whole graph's shortest path is a lane of the joined route,
   the route's search gives the same float, to the bit. Dijkstra returns the smallest float sum over the allowed
   paths, summed in path order from the same zero, and float addition is monotone. Checking the path takes a few
   set lookups. Otherwise the original search runs.

At 1,000 cars, 10 s: 5.7 million rear pairs, of which 85% were skipped with no road and 15% shortcut. There were
7.4 million merge-context pairs, of which 75% had no road and 20% were shortcut. 354,000 pairs fell back to the
original search (5%).

| Run (side by side, same load) | Before | After | Change | Driving |
| --- | ---: | ---: | ---: | --- |
| 500 cars, 100% share (442 policy), 10 s | 1.35 s | 1.29 s | 5% less | identical (100 of 100 step hashes) |
| 1,000 cars, 100% share (885 policy), 10 s | 4.81 s | 3.46 s | **28% less, 1.39x faster** | identical (100 of 100 step hashes; every output file the same) |
| 2,000 cars, 100% share (1,814 policy), 5 s | 13.19 s | 9.88 s | **25% less, 1.33x faster**; peak memory 2.9 to 1.5 GB | identical (50 of 50 step hashes; every output file the same) |

The gain is small at 500 cars and about a quarter of a step at 1,000 and 2,000 cars. Memory falls because the
route caches no longer fill up with one joined route per pair. Timing noise is about
±15% on this shared 4-core container.

## How identical driving is checked

- **Per call:** `tests/test_pair_prefilter.py` compares each replaced function with the original, using `repr`
  equality over thousands of random pairs around give-way entries. It also checks that the whole-graph distance is
  never longer than a route search's. `tests/test_scale.py` and `tests/test_live_loop.py` still pass.
- **Whole run:** `scale_bench.py` hashes every car's whole state (position, speed, acceleration, lane and the rest)
  after every step. It writes one hash per step (`driving_digests.txt`) and one for the run (`driving_sha`).
  `--without prefilter` runs the old code. The same hash means the same driving; the first differing line shows
  the step where two runs part. The run's output files are compared too (samples after `zcat`, because gzip stores
  the time).
- Every further step below uses the same three checks. A step that changes driving is not exact and is not
  merged as a speed-up.

## The plan from here

After steps 1 and 2, the profile at 1,000 cars is flat. These are the shares of the new 3.46 s step:

| Part | Share now |
| --- | ---: |
| Flow context (merge context 10%, the cars-near list and second lanes 14%, route continuation 4%) | 25% |
| Speed target, gap plan, of which `crossing_deficit` is 12% on its own | 19% |
| Driver decisions | 17% |
| Environment step's own per-car loop, rewards, stats, message bytes | about 12% |
| Lane neighbours (`_context`, `observe`) | 6% |

| Step | What | Exact? | Effort | Expected, this step | Cumulative vs. 4.81 s |
| --- | --- | --- | --- | --- | ---: |
| 1-2 | Pair searches from one whole-graph search (done) | yes | done | 28% less | 1.39x |
| 3 | **Batch gap-plan candidates in numpy.** `crossing_deficit` is element-by-element arithmetic over about 150 candidate profiles × 33 time points per car. One numpy array over all candidates of all cars does the same IEEE operations in the same order. | yes, same operations; test against `fast_crossing` | 0.5 to 1 day | 10 to 13% less | about 1.6x |
| 4 | **Per-step lane index.** Once a step, build numpy arrays of each car's lane, position, length and speed, sorted by lane. Rebuild the near grid with numpy. Neighbour and merge-context queries walk the lanes within reach and take the first cars, instead of going through every car in view. Keep the route-membership checks per route for the step. | yes, with the same tie-break (gap, then id) | 1 to 1.5 days | 12 to 18% less | about 2.0x |
| 5 | **Parallel per-car work.** The sandbox already has helper processes (`WORKERS`) that work out flow contexts, gap plans and lane neighbours. They are off in the share sweep. Measure them at 1,000 and 2,000 cars, and send the merge context's work to them too. | yes (same functions, same states) | 0.5 day to measure, 1 day to extend | on 4 cores, 1.5 to 2.5x on the parallel part | about 3 to 4x |
| 6 | **Parallel cells** for sweeps (`--jobs`) | yes | none | throughput only | n/a |
| skip | Lean bookkeeping | yes, if done right | 0.5 to 1 day | 10 to 15% less | dropped |

**About "5 to 10x".** The earlier estimate of 5 to 10x+ for vectorizing does not hold for one process. The cost is
now spread over Python per-car logic: the driver's rules, the environment's per-car loop and the flow context's
dictionaries. numpy helps only where the work is arithmetic over many items (steps 3 and 4). In one process,
steps 1 to 4 reach about 2x. Getting to 3 to 4x on 4 cores needs step 5. Going past that needs the driver and the
environment step rewritten as array code over all cars, which is weeks of work. It would not be byte-identical to
the current code, so its driving would have to be checked again as a new controller.

## Update, later on December 11: steps 3 and 4, helpers, culling

All runs use 100% share and seed 1 unless a row says otherwise. "Before" and "after" were run side by side.

| Change | Exact? | Run | Before | After | Change | Kept? |
| --- | --- | --- | ---: | ---: | ---: | --- |
| Step 3: gap-plan crossing checks in one numpy batch (`traffic/fast_gap_plan.py`) | yes (bit-for-bit tests; same state hash at 100 of 100 steps) | 1,000 cars, 10 s | 3.49 s | 3.35 s | 4% less | yes (`FAST_GAP_PLAN`) |
| Step 4a: the near-cars list from numpy arrays | yes | 2,000 cars, 3 s | 10.33 s | 10.71 s | none (noise) | removed |
| Step 4b: second-lane entries built once a step | yes | 2,000 cars, 3 s | 8.91 s | 8.93 s | none | removed |
| Helper processes (existing `WORKERS`), 3 on 4 cores | yes (same state hash) | 2,000 cars, 3 s | 9.11 s | 7.25 s | 20% less, 1.26x | option only; Hudson dropped scaling them |
| Spatial culling: no slot search or gap plan for a merge more than 600 m ahead (`traffic/far_merge_cull.py`) | **no** | 2,000 cars, 5 s | 9.44 s | 7.89 s | 16% less | **off by default** |
| same | no | 600 cars, 60 s, seed 1 | 1.50 s | 1.28 s | 15% less | |
| same | no | 600 cars, 60 s, seed 2 | 1.79 s | 1.56 s | 13% less | |

Step 3 gained less than estimated (4%, not 10 to 13%): the batched arithmetic got faster, but building the
candidates in Python stayed.

**Why culling is off.** It changes driving. Policy cars more than 600 m before a merge no longer adjust their speed
to a slot there, so they drive faster: the mean speed of all cars rose 6% (seed 1) and 9% (seed 2). With 600 cars
over one minute:

| | Seed 1, off | Seed 1, on | Seed 2, off | Seed 2, on |
| --- | ---: | ---: | ---: | ---: |
| Contacts | 0 | 0 | 0 | 0 |
| Policy cars' hard braking (car-steps at −4.5 m/s²) | 177 | 146 | 200 | 209 |
| Policy cars' jerk over 10 m/s³ | 196 | 211 | 221 | 214 |
| **SUMO cars' hard braking** (67 cars) | **10** | **55** | **2** | **57** |
| SUMO cars that braked hard | 1 | 5 | 1 | 3 |

SUMO's own cars braked hard many times more often in both seeds. The likely cause is policy cars arriving at merges
faster and less lined up. That goes against the acceptance bar (minimal hard braking), so culling stays a switch
(`la_sandbox.FAR_MERGE_M = 600.`), off by default. The far-out gap planning was doing real work for the traffic
around it, not just costing time. Before using culling, try a larger cut-off (1,000 to 1,500 m) and find out where
the SUMO braking happens.

## Step time for the live view (route and cooperation on)

The live server (experiments/live_traffic_server.py) streams poses every 0.1 s, so a step under 100 ms is real
time. These timings come from `scale_bench.py` (the sweep's scene: route layer, cooperation, quiet mode) with
steps 1 to 3 on and culling off, 5 s runs, seed 1. Helpers are the sandbox's existing processes (3 on this
4-core container). Driving was identical with and without helpers. The "no helpers" rows at 300 to 1,000 cars
ran three at a time, so they are a little slower than they would be alone (about 10 to 20%).

| Cars | Share | Policy cars | No helpers | 3 helpers | Real-time factor with helpers |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | 100% | 91 | | 141 ms (median 116) | 0.7x |
| 600 | 10% | 60 | 236 ms | 183 ms | 0.55x |
| 300 | 100% | 263 | 783 ms | 491 ms | 1/5 |
| 600 | 100% | 533 | 1,664 ms | 1,164 ms | 1/12 |
| 1,000 | 100% | 885 | 3,420 ms | 2,423 ms | 1/24 |

**Near real time is about 60 to 90 policy cars**, depending on the scene: about 100 cars in total at 100% share
(0.7x), or 600 cars with 60 policy cars (0.55x). The cost follows the number of policy cars, not the total. For the
live view, the helpers are worth turning on: 22 to 37% less per step here, and more on a machine with more cores.
They are on by default in the live server's sandbox (`la_sandbox.WORKERS`, from 24 policy cars). The
other thread adding the route and cooperation layers should check the timing with its own settings.

## Not done, and limits

- One seed, runs of 10 s (1,000 cars) and 5 s (2,000 cars). Timings are from a shared 4-core container (±15%).
- The profile after steps 1 and 2 covers 4 s of driving, so caches are still filling. Steady-state shares may
  differ a little.
- Nothing is merged to `main`.
