# Scale stress v01: the LA sandbox with hundreds to thousands of policy cars

December 11, 2026. Branch `claude/project-thread-sj9d90`, built on intent cooperation (PR 116,
`claude/project-thread-uicn80`, which holds the route layer) with the share sweep (PR 118,
`claude/project-thread-f67q1t`) merged in for its cell runner. Cloud container, 4 cores, SUMO 1.27.1 (libsumo).

## What was asked

The user: "moreso asking in terms of the simulation, like hows performance when 2000 cars are policy etc.", "make
sure theres no collisions, minimal hard braking and jerking", "when reporting back about performance, make sure to
include statistics like its x% faster with this change". The project's coordinator: measure step time and memory
against the number of policy cars and the share, profile the largest count, fix big wins that keep driving
byte-identical, check contacts, teleports and gridlock, and project the sweep's run time at high share.

## How it was measured

`experiments/scale_bench.py` runs one share-sweep cell (`experiments/share_sweep.py run_cell`: the LA sandbox,
the `hive` arm, the route layer and intent cooperation, seed 1) and wraps the sandbox's step to record:

- wall time of each 0.1 s step after the first 10, split into the driver's decisions, the environment's step and
  the route upkeep;
- peak resident memory;
- every car's acceleration: hard braking (4.5 m/s² or harder, the sandbox's own line), jerk over 10 m/s³ (the car
  log's line), standing under 0.1 m/s, per car-second, policy cars and SUMO's cars apart;
- every contact SUMO reports (time, the two cars, kind, lane), and teleports.

It reads the states after the step and changes nothing. `--without allowed distances progress` puts back the code
from before each speed-up for a before/after timing; `--no-lane-claims` turns the safety fix off.

**Timing caveat.** The container has 4 cores and most runs shared them with 2 to 4 other runs, so single numbers
carry about ±15% of noise. Before/after pairs were run side by side under the same load.

## How the step time grows (before any change)

Seed 1, 15 s of driving, 100% share means every place that can take a policy car (91% of cars at 2,000).

| Cars | Share | Policy cars | Start-up | Per 0.1 s step | Per policy car | Real time | Peak memory |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 200 | 100% | 178 | 29 s | 0.31 s | 1.8 ms | 1/3 | 1.5 GB |
| 500 | 100% | 442 | 39 s | 1.34 s | 3.0 ms | 1/13 | 1.5 GB |
| 1,000 | 100% | 885 | 73 s | 5.1 s | 5.8 ms | 1/51 | 1.7 GB |
| 2,000 | 10% | 200 | 56 s | 1.5 s | 7.4 ms | 1/15 | 1.5 GB |
| 2,000 | 25% | 500 | 88 s | 5.2 s | 10.3 ms | 1/52 | 1.9 GB |
| 2,000 | 50% | 1,000 | 122 s | 10.3 s | 10.3 ms | 1/103 | 2.8 GB |
| 2,000 | 100% | 1,814 | 198 s | 17.0 s | 9.4 ms | 1/170 | 3.5 GB |

- **The cost is the policy cars.** SUMO itself is about 2% of a step; a scene of SUMO's cars alone runs faster
  than real time.
- **Each policy car costs more the denser the traffic.** At 100% share the cost per car rises from 1.8 ms at 200
  cars to 9.4 ms at 2,000; at 2,000 cars it is 7 to 10 ms whatever the share. So the step grows with the policy cars
  times the cars around each one: about the square of the count when both rise together.
- **Why:** each policy car's observation searches the lanes to every car in its view (600 m), and the merge
  context asks a route search for every pair of cars (below). More cars in view, more searches.

## Where the time went at 2,000 cars, 100% (py-spy)

Start-up: 92% in one function, the lane graph's `allowed(route)`
(`traffic/i110_policy_interface.LaneGraph.allowed`), which goes through all of the whole model's lanes and bindings
and tests each lane's way against the route list, at every call.

A step, after the first fix below:

| Share of a step | |
| --- | ---: |
| Observations, mostly each car's flow context | 45% |
| ...of which the merge context's search to every car in view (`_signed_progress`) | 31% |
| ...of which the cached route-distance lookup, mostly going through every lane of a route | 38% (overall) |
| The environment's merge bookkeeping | 17% |
| The speed target's gap plan | 11% |
| The driver's own decisions (rule driver, route layer, cooperation) | 11% |
| The environment's status-message broadcast (every policy car to every policy car) | 4% |

## The speed-ups (all byte-identical)

1. **`allowed(route)` by index** (`traffic/la_sandbox.SandboxGraph.allowed`): the lanes of each way and the
   junction lanes of each pair of ways are looked up instead of scanned. Same set
   (`tests/test_scale.py` checks every lane's route and 300 random ones).
2. **The cached `distances` keeps nearby lanes by halving** (`traffic/live_loop.cache_lane_graph`): the cache holds
   a whole route's lanes; a query keeps only those within its limit (130 m for a neighbour). The distances are kept
   sorted, so the cut is found by halving with the very same test, and the lanes are put back in the search's
   order. Same lanes, values and order (10,000+ calls compared).
3. **The merge context's search between two cars stops at its limit, and is cached**
   (`traffic/la_sandbox._install_signed_progress`). For every pair (a car with a give-way entry ahead, a car in its
   view) the old code searched every lane of both routes joined, without limit, kept a few and stored the rest. A
   lane within the limit has the same Dijkstra distance however far the search goes on, so stopping at the limit
   gives the same answer; a search kept with a larger limit answers a smaller one. 9,000 calls compared with
   `repr` equality.

**Whole-run identity:** seed 2, 600 cars, 50%, 30 s, with all three: samples, trips, legs, cars, the cooperation
layer's log and trace are byte-identical to the code before. Speed-up 1 alone was also byte-identical at 2,000 cars,
100%, 15 s. (`burden.json` differs only in the network's hash: netconvert writes the time into the file.)

**Gains**, side by side under the same load:

| Run | Before | After | Change |
| --- | ---: | ---: | ---: |
| Start-up, 2,000 cars, 100% (speed-up 1) | 198 s | 57 s | 71% less, 3.5x faster |
| Step, 2,000 cars, 100% (speed-up 1) | 17.0 s | 13.8 s | 19% less, 1.23x faster |
| Start-up, 1,000 cars, 100% (all three) | 103 s | 52 s | 50% less, 2.0x faster |
| Step, 1,000 cars, 100% (all three) | 6.65 s | 5.30 s | 20% less, 1.25x faster |
| Step, 1,000 cars, 100%, by speed-up | 6.65 s | 5.83 (1), 6.04 (1+2), 5.30 (1+2+3) | 12%, 9%, 20% less |
| Start-up, 600 cars, 50% (all three) | 55 s | 41 s | 27% less |
| Step, 600 cars, 50% (all three), the share sweep's scene | 1.27 s | 0.98 s | 22% less, 1.29x faster |

Speed-up 2 alone is inside the noise at 1,000 cars; it is kept because it removes the largest single line of the
profile and is exact. **No single change gives a big gain any more**: what is left is spread over the
environment's observation, merge bookkeeping and gap plan for every car, as the share-sweep thread found at 600
cars.

## Safety at high counts

**Contacts.** Before the fix, policy cars touched at 100% share with 1,000 cars (2 pairs) and 2,000 cars (3 pairs),
at 2,000 cars, 50% (1 pair), and at 600 cars, 50% (1 pair, the share sweep's own scene); none at 200 or 500 cars at
100%, none at 2,000 cars at 10% or 25%. All but one were the same: two policy
cars side by side, at the same position (SUMO's gap −7.3 m = car length plus minimum gap), at about 2 m/s, 2.4 to
2.5 s after the start, "side collision, stage laneChange". The start places put cars level with each other on
neighbouring lanes. Two cars two lanes apart both moved into the empty lane between them: each checks the cars in
the target lane, and the other car is not there yet. The environment's lane-change mode leaves SUMO's own checks off
(`lane_change_mode=0`), so nothing stopped it.

**The fix: lane claims** (`SandboxEnv._lane_rejection_causes`, `LANE_CLAIMS = True`): a policy car does not start a
lane change into a lane that another policy car is already moving into level with it (bumper gap under 5 m plus
1 s at the slower car's speed). The environment starts each car's manoeuvre in turn within a step, so the first car
to ask keeps the lane and the car level with it waits ('lane_claimed') and may ask again next step. This changes
driving only when such a pair exists; it is the hivemind idea applied to one more case (one car's committed move
is known to its neighbours).

| Run (100% share) | Contacts before | Contacts with lane claims | Lane changes held |
| --- | ---: | ---: | ---: |
| 1,000 cars, 5 s | 2 pairs | 0 | |
| 2,000 cars, 5 s | 3 pairs | 0 | 10 |

At 1,000 cars the first 5 s also had far less hard braking with the fix (170 car-steps at −4.5 m/s² to 20):
the near-misses around the two contacts braked hard too.

**Longer runs** (all three speed-ups, lane claims off unless said):

| Run | Contacts | Teleports | Cars stood over 30 s | Policy hard braking per 1,000 car-s (SUMO's) | Policy cars that braked hard | Policy jerk > 10 m/s³ per 1,000 car-s (SUMO's) | Strongest policy braking |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 200 cars, 178 policy, 3 min | 0 | 0 | 0 | 8.7 (2.5) | 39 of 178 | 7.1 (16.9) | −4.5 m/s² |
| 500 cars, 442 policy, 2 min | 0 | 0 | 0 | 6.3 (6.5) | 59 of 442 | 7.6 (29.9) | −5.4 m/s² |
| 1,000 cars, 885 policy, 1 min | 3 pairs (2.5 s, 9.9 s) | 0 | 0 | 10.2 (5.8) | 73 of 885 | 6.0 (30.7) | −4.5 m/s² |
| **1,000 cars, 885 policy, 1 min, lane claims** | **0** | 0 | 0 | **5.9 (6.7)** | **55 of 885** | 5.4 (31.6) | −4.5 m/s² |
| 2,000 cars, 1,814 policy, 30 s | 4 pairs (2.5 s, 9.3 s) | 0 | 0 | 7.8 (3.0) | 34 of 1,814 | 5.9 (69.2) | −4.5 m/s² |

- **No contact, no teleport, no gridlock** at 200 and 500 cars at 100% share in 2 and 3 minutes. No teleport and
  no car standing over 30 s at any count.
- **Lane claims at 1,000 cars, 1 minute:** contacts 3 pairs to 0 (also the later one, two standing cars at 9.9 s),
  hard braking 42% less (10.2 to 5.9 per 1,000 car-seconds, 73 to 55 cars), jerk 10% less, longest stand 14.2 s to
  0.8 s. 6 lane changes were held.
- **Hard braking:** a policy car brakes at the 4.5 m/s² line about once every 2 minutes of driving at 200 cars,
  3.5 times as often as SUMO's cars there; at 500 cars both are alike. Between a fifth and a seventh of policy cars
  braked hard at least once. The policy's own braking is capped at 4.5 m/s²; the −5.4 m/s² at 500 cars is a policy
  car that SUMO drives through a junction (the sandbox's crossing rule), where SUMO's own braking applies.
- **Jerk:** policy cars are smoother than SUMO's (7 against 17 to 30 per 1,000 car-seconds over 10 m/s³).

## What a high-share sweep would cost

A sweep cell is 10 minutes of driving (H = 10 min, 6,000 steps) plus start-up.

| Scene | Per step, before | Per step, now | One 10-min cell, now | 10 seeds × 3 arms, now |
| --- | ---: | ---: | ---: | ---: |
| 2,000 cars, 100% (1,814 policy) | 17.0 s | 12.0 s (30 s run) | about 20 h | about 600 CPU-h (6 days on 4 cores) |
| 2,000 cars, 50% (1,000 policy) | 10.3 s | about 8 s | about 13 h | about 400 CPU-h |
| 1,000 cars, 100% (885 policy) | 6.65 s | 5.3 s | about 9 h | about 270 CPU-h |
| 600 cars, 100% (533 policy) | 2.7 s (share-sweep note) | about 2.2 s | about 3.7 h | about 110 CPU-h |

**2,000 cars at 80 to 100% share is not practical for a sweep on this code**: about 20 hours per 10-minute cell
per core. The share sweep's 600-car design (pilot about 90 CPU-h before these changes) stays the practical
one; with these changes about 20% less.

What would make 2,000 policy cars practical, in order of gain:

1. **Do the per-car work once per step for every car together (vectorised neighbour search and gap plan)** instead
   of per car in Python. This is a rewrite of the environment's observation path; likely 5x to 20x, needs the
   same byte-identity check, days of work.
2. **A smaller view.** Each car is told about cars within 600 m (`FOCUS_M`); the merge context searches a route to
   every one of them. Most are far behind or on other roads. Cutting the view or the merge context's candidates by
   straight-line distance changes what a driver could see, so it changes driving slightly (a choice for the user).
3. **Parallel cells** (`--jobs`): throughput scales with cores, no change to any run.
4. **The status broadcast** (every policy car to every policy car, 4% at 1,814 cars and growing with the square) is
   in an environment file whose hash the benchmark pins; a grid would remove it.

## Not done, and limits

- One seed. Runs of 5 s to 3 minutes. Hard braking in the first seconds is inflated by the start (cars are placed
  at rest and accelerate together).
- The 2,000-car 30 s run was made without lane claims (the fix came while it ran); with them, 5 s only.
- One more contact kind at 1,000 and 2,000 cars (two standing policy cars, side, 9.3 to 9.9 s) also went with lane
  claims at 1,000 cars; not checked at 2,000 cars over 30 s.
- Hard braking of policy cars at 200 cars (3.5x SUMO's) is reported, not investigated: where it happens (close
  following at 0.6 s, merges, the junction rule) is the next step.
- The integration branch (`claude/project-thread-4p1z0m`) was not on GitHub when this started; this branch holds
  its own scratch merge of 116 and 118. Nothing is merged to `main`.
