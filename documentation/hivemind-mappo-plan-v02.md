# Hive-mind plan v02: give every ramp car a place before it reaches the line

Written by Claude (the "hivemind mappo solver" session) on November 30, 2026, on branch
`2026-11-29-hivemind-mappo`. It follows [plan v01](hivemind-mappo-plan-v01.md), whose four phases are done, and
the [analysis](hivemind-mappo-analysis-v01.md) written after them.

**Status: proposed. Nothing in this plan is built, and no simulation was run to write it.** Two scratch scripts
read saved decision records; their numbers are marked "measured for this plan" below. The scripts are not in the
repository, so Phase 0 derives those numbers again with committed scripts before anything rests on them.

**User requests (November 30, 2026):**

> i think we need more changes than just more gpu time. identify the main gaps in decision making so i can think
> of ways to solve them

> is it possible to make any more changes to things like the controller setup? or would that even have benefits.
> also research for any existing papers on autonomous vehicles communcating with each other and how that gets
> achieved

and "Yes, write it", in answer to "Should I write a build plan for changes 1 to 3, with this research in it? It
would be a document only: no code, no runs." Changes 1 to 3 were: agree a merge order early, time the approach
to it, and commit once.

In this plan, "our cars" are the cars the driver controls and "human drivers" are SUMO's own background cars. A
"ramp car" is a car of ours that has to enter the mainline. Its "helper" is the car of ours that would be
directly behind it once it is in. All results quoted from this project are SUMO only, with no physics.

## The short version

- **Today a ramp car asks for room only when it is first in line and already waiting.** In `rule:hivemind-v05`
  it asks the one car of ours it would otherwise wait for, and a ramp car with another car between it and its
  stop line may not ask at all. On the fresh rows it asked about 13 m from the line at 2 to 4 m/s, and all 391
  refusals at the yield ramps were "too late".
- **The change is when a car asks and which cars may ask. How a gap opens stays.** v05 already opens a gap the
  published way: the helper follows a "ghost" of the ramp car. The next driver, v06, would give every ramp car
  of ours a place in one order at the first decision. Each asks the car behind its place at once, drives a
  timed approach to it, and keeps it.
- **Two things found while writing this plan shape it:**
  1. All 16 cars are on the road when a row starts, and the ramp cars stand in a line 33 to 159 m from their
     stop line, about 38 m apart. The first has 3 to 4 s before it would reach the line, which is too little
     for gentle braking to open a gap. The second, third and fourth have roughly 7, 10 to 11 and 13 to 15 s.
     Those are the cars this plan can help, and today they are the ones that may not ask.
  2. On I-110 the merging car is slow because the simulator's own speed target is slow, and the merge gate
     grades the car against that target. The driver can't simply drive faster there. The speed has to come
     from the gap the simulator's planner sees.
- **What to expect.** Faster, smoother entries for the second and later ramp cars when 12 or 16 of the 16 cars
  are ours. Little for the first ramp car in a line, and little when 4 of 16 are ours. The size is unknown
  until Phase 0 counts the room.
- **The research agrees on the direction and on the limits.** Published designs fix the order early and start
  200 to 250 m before the merge. Their gains are in smooth, safe merging more than throughput, and they shrink
  or reverse at low shares of equipped cars.
- **Cost.** Phase 0 decides whether to build and needs up to 400 s of SUMO time to re-run 30 saved rows with
  positions recorded. Phases 2 to 4 would need up to 3,000 s more (plan v01 used 6,066.7 s) and two new row
  sets, because this track's held-out set has been run once.
- **Five decisions wait for your yes:** H-14 to H-18. Nothing starts without H-14.

## What v05 does today

Read in the code on November 30.

| Step | What happens in `rule:hivemind-v05` | Where |
|---|---|---|
| Who may ask at a yield line | A ramp car whose own gap test says wait, with no car between it and its stop line | `_stream_need` in `traffic/hivemind_driver.py` |
| Whom it asks | The first car of ours it is waiting for whose holding back would let it in sooner, and only that car | `_whom_to_ask` |
| What the helper does | It eases off at no more than 1.0 m/s² (0.5 with a human driver close behind) and never below 5 m/s, until the ramp car's own gap test would accept it as the car behind. It refuses when that braking can't open the gap in time ("too late") | `offer` and `yield_term` in `traffic/hivemind_ghost.py` |
| How the ramp car approaches | At the steady speed that arrives when the cars ahead of the helper allow. Expert v12's gap test alone decides when it goes | `_junction`, `_counting_on` |
| After it commits | The car behind keeps its speed and follows the ramp car while that car is inside the junction | `_rear_hold` |
| At a lane end | A car asks up to five of our cars, 6 s before it reaches the lane it must leave | `_ahead_need`, `traffic/hivemind_group.py` |
| Radio | Asks, offers, confirmations and acknowledgements travel on a modelled channel: 250 m reach, one decision (0.1 s) of delay, optional loss | `traffic/hivemind_channel.py` |

The helper's "ghost" is the published virtual-vehicle method: it treats the ramp car as if it were already ahead
in its own lane [1, 10]. So this plan doesn't add a new way to open a gap.

## What the records say

### Measured earlier on v05

The validation and held-out rows, 140 rows, read from saved records for the decision-gap analysis.

- **Yield ramps, 207 ramp cars.** 155 entered under 10 m/s and 96 dropped below 2 m/s. 95 switched from go to
  wait at least once. 119 were queued behind another ramp car at some point, and 13 of the 16 failing ramp cars
  were. All 16 failed for being too slow before the merge completed.
- **Asks at the yield ramps.** 219 asks, 10 completed. All 391 refusals were "too late". The ask came a median
  13 to 14 m from the line at 2 to 3.7 m/s, and 5 to 6.2 s after the car first waited for the car it asked.
- **More of our cars did not help.** With 4, 8, 12 and 16 of 16 cars ours, the asks completed were 2 of 6, 5 of
  38, 3 of 71 and 0 of 104. The wait per ramp car stayed between 9.2 and 8.5 s.
- **I-110, 60 merging cars.** They spent 16.0 s on the lane that ends before changing lane, and changed at
  12.9 m/s against 17.2 m/s for our other cars. 206 asks, 33 completed. Of 486 refusals, 346 were "busy" and
  114 "own merge".

### Measured for this plan

v05 on the 60 validation rows (step `p2-06`), from saved records, with no simulation.

- **Every car is on the road from the start.** In the four rows opened, all 16 cars were on record at the first
  decision and none entered later. All 90 ramp cars had a junction plan at their first record. A row lasts
  about 40 s.
- **Where the ramp cars start.** They were first on record 33 to 154 m from their stop line (10th to 90th
  percentile, median 75 m), at 9.6 to 12.5 m/s. At that speed the distance takes 3.4 to 14.6 s, median 7.2 s.
  In the four rows opened they stood in a line 36 to 39 m apart: in one row at 36, 75, 115 and 154 m. The two
  yield ramps gave identical figures, so the starting layout looks the same on both at the same seed (not
  compared row by row).
- **How long they took.** From there to the end of their junction plan took a median 17.5 s on the Pasadena
  ramp and 19.0 s on the Adams ramp.
- **What gentle braking can do in that time** (arithmetic, mine). A helper braking at 1.0 m/s² falls back half
  of T squared metres in T seconds: 6 m in 3.5 s, 25 m in 7 s, 60 m in 11 s and 112 m in 15 s. How far it must
  fall back depends on where it is and on both cars' speeds, so Phase 0 counts it car by car.
- **I-110, 12 rows.** In the 6 s before the lane that ends, and on it, the lowest of the merging car's
  acceleration limits was the free-road term, the one that steers toward its speed target, in 83% and 88% of
  decisions. The target came from the simulator in 96% of them. Its median was 12.3 m/s before the lane and
  14.3 m/s on it, and the car's median speed was 11.7 and 13.6 m/s. The curve limit was never close (27 m/s
  and up).

### What the merge gate grades

Read in `traffic/highway_flow_rl_v14_follow_gate.py`, `traffic/highway_flow_rl_v14_rewards.py` and
`experiments/v15_regrade.py`.

- From 8 s before a merge completes until it is stable, the car's speed must lie within 2 m/s of the span
  between a reference and the simulator's target, in 90% of samples.
- The reference starts at the car's own speed and moves toward the target at no more than 1.5 m/s² up and
  2.0 m/s² down. The target comes from the simulator's own gap planner, which looks at the nearest car ahead
  and the nearest car behind in the lane being entered.
- So a car fails when it waits or crawls while the simulator's planner says go. It also fails when it drives
  more than 2 m/s above both the reference and the target.
- **What follows for the design.** A faster entry has to come from a gap that opens early enough for the
  simulator's planner and v12's stricter gap test to both say go. The ramp car then follows the rising
  reference at about 1.5 m/s². A driver that only speeds up would fail the gate on I-110.

## The design

`rule:hivemind-v06` is v05 with four additions for the yield ramps and one for the lane end. Each sits behind
its own switch, and with all of them off the driver must make v05's decisions exactly (a test, and one row
compared decision for decision).

### 1. One order per merge point, from the first decision

- **Arrival notices.** Every car of ours heading for a merge point says so on the modelled channel twice a
  second: the lane it will enter, its distance to the start of that lane along its own road, its speed, its
  length, and when it plans to arrive. A ramp car's first plan is its run-up from where it is.
- **A place.** Each ramp car works out its own place from the notices it has received and from the human
  drivers it can see: the cars sorted by when they pass the point, first come first served. First come first
  served is the simplest published rule [9, 10]; a smarter order is left for later.
- **Behind the ramp car ahead.** A ramp car plans to arrive no sooner than the planned arrival of the ramp car
  ahead of it plus today's 1.0 s headway. This replaces v05's rule that a queued car may not ask.
- **Behind a human driver on the ramp** a car plans as v05 does, because nobody can know when that driver will
  go.
- **Nothing central is added.** Each car works the order out for itself by the same rule. Two cars can hold
  different pictures for a moment (delay, loss), so an order only binds through the call: ask, offer, confirm,
  acknowledge, as today.

### 2. Ask the car behind your place, at once

- As soon as a ramp car has a place whose car behind is ours, it asks that one car for a gap at its planned
  arrival. It does this whether or not it is first in line, and whether or not v12's gap test says wait yet.
- The helper's answer is unchanged. It offers when braking at no more than 1.0 m/s² (0.5 with a human driver
  close behind, never below 5 m/s) opens the gap by then, and refuses otherwise.
- If the car behind is a human driver, is busy, is inside its own merge, or refuses, the ramp car takes the
  next place back whose car behind can help, and plans its arrival for that place. If there is none it drives
  as v05 does.
- A helper holds one place at a time. Each ramp car asks one named car, so two ramp cars no longer ask the same
  five.

### 3. A timed approach to the place

- With a place acknowledged, the ramp car stops holding a slow steady speed to the line. It drives a timed
  approach: slow early, then run up at 1.5 m/s² to cross at its planned time.
- The slow part comes first, so the run-up is what falls inside the gate's last 8 s.
- The arithmetic is expert v13's (`approach` in `traffic/v16_rule_expert_v13.py`). That file belongs to the
  main session; v06 would import it and change nothing in it (decision H-18).
- v12's own gap test still decides when the car goes, on the real cars around it. The approach only decides
  how it waits. If the test has not passed, v12's stop-line term stops the car at the line as today.
- **This part may not work.** On its own, v13 started its approach on 6 of 68 ramp cars and never got past the
  braking part (the main session's step `study-03`). With a helper holding the gap the planned time doesn't
  move, which is the case v13 never had. Phase 1's first code check is whether the approach then reaches its
  run-up. If it doesn't, v06 keeps v05's approach and this part is dropped.

### 4. Keep the place

- A place is fixed when the helper acknowledges it. It is kept until the ramp car is in, the helper withdraws,
  or v12's abort test fails (the car behind would have to brake harder than 3.0 m/s²). It is not chosen again
  every 0.1 s.
- A run-up that has started holds its gap under the same abort test.
- Phase 0 first sorts v05's 95 go-to-wait switches by cause. If most come from something a kept place doesn't
  touch, such as a car ahead on the ramp or a human driver behind, this part's aim is cut to match.

### 5. The lane end (I-110), second

- The same order: each car that must leave the ending lane asks the car behind its own place, one named car,
  in place of up to five.
- The driver does not change its speed there. The simulator's target sets it and the gate grades against it.
  An earlier, held gap is what can raise that target.
- It is built after the yield ramps (decision H-17): 16 of the 25 failing merging cars were at the yield ramps.

### What does not change

- **v12's gap test is the only thing that lets a ramp car enter.** A helper's promise never does. Driver v02
  let a promise commit the car, and it collided in step `p2-01`.
- A helper brakes no harder than today, is never slowed below 5 m/s, and never speeds up or changes lane for a
  call.
- A car inside its own merge does not help.
- The environment, its guard, the gates, the grading and the 3D model.
- No learning, and no close following (off, as in v05).

### Switches, files and driver ids

| Switch | Off (v05) | On |
|---|---|---|
| `order` | A ramp car asks only when first in line and waiting | Arrival notices, a place for every ramp car, an ask at once |
| `approach` | `'plan'`: the steady speed | `'timed'`: slow early, then run up |
| `keep` | The place is chosen again every decision | The place is kept as in part 4 |
| `lane_end_order` | Up to five cars are asked | The one car behind the place is asked |

- **New files:** `traffic/hivemind_order.py` (the order and the places: pure functions with no SUMO and no
  environment import) and `tests/test_hivemind_order.py`. The driver changes stay in
  `traffic/hivemind_driver.py`.
- **Driver ids:** `rule:hivemind-v06` (order, timed approach and kept place at the yield ramps),
  `rule:hivemind-v06-order` (the order and the early ask only) and `rule:hivemind-v06-lane` (v06 plus the lane
  end). Results are keyed by driver id, so every change of rule gets a new id.

### Left out, and why

- **Helping by more than braking** (speeding up to clear, or moving over) and **learning the order** were
  changes 4 and 5 in the conversation. Both need the order to exist first.
- **Two ramp cars into one gap.** Two published designs send waiting ramp cars in as a group [11, 13]. Here
  each ramp car gets its own place. If Phase 0 shows that the next car back is often a human driver, a shared
  gap is the first thing to add.
- **A mainline car giving way to a committed, moving, first-in-line ramp car before the junction** (decision
  H-11's first item). A helper with a place already does this for its ramp car. For other cars it stays a
  separate, smaller change that can ride in Phase 2 as one variant.
- **Close following, physics, slower human drivers and SUMO's own drivers as a baseline.** They are still open
  from plan v01 and the analysis.

## What the research says

Read on November 30, 2026. Plan v01's research section still stands; this adds to it. Every result is a
simulation unless it says real cars.

### How cars talk to each other

- **The radio.** Cars broadcast straight to each other in the 5.9 GHz band, with no network in between. There
  are two technologies: a Wi-Fi-based one (DSRC in the US, ITS-G5 in Europe) and a cellular-based one (C-V2X).
  An FCC rule published December 13, 2024 adopts C-V2X rules for the band and lets DSRC licences run only to
  December 14, 2026 [18].
- **What is sent.**
  - Status about 10 times a second: position, speed, heading. It carries no intent (plan v01, source 34).
  - What a car's sensors see (SAE J3224, 2022; ETSI collective perception, 2023) [19].
  - Maneuver requests (SAE J3186, issued March 2023): the asking car sends the maneuver each participant would
    make and each one answers. A single "no" ends it, a unanimous "yes" starts it, and any participant may
    cancel [8, 17]. Europe's version had only a pre-standard report in 2024 (plan v01, source 37).
  - Each message is signed with a short-lived certificate. That proves who sent it and not that it is true
    [20]. One study lists 16 ways a car could misuse maneuver messages, 8 of them high risk [8].
- **Four ways to agree** [6]:
  1. Broadcast your planned path and the one you would like. Others adapt, and no answer is sent.
  2. Request, promise, confirm. It is unambiguous but uses the most messages.
  3. Paths that carry a cost, showing how much each car needs or can give.
  4. Reserve a stretch of lane for a time window: request, then commit. It is the only one tested on real cars.
- Our call is the explicit kind (2 and 4). The survey lists mixed traffic and more than two cars as unsolved
  [6].
- One simulator study of an explicit protocol resends each message every 0.1 s until it is acknowledged and
  gives up after 2 s [7].

### What real cars have shown

- **Grand Cooperative Driving Challenge 2016** (8 to 12 cars from different teams merging two platoons).
  Messages went out at 25 Hz. About 1 in 10 from the farther cars was missed. Following by radio alone worked
  only with four or fewer cars transmitting, and the authors found the radio's reliability not enough for that
  use without radar [2]. The teams named interoperability as a main difficulty [14].
- **Heß and others, 2019** (two automated cars with different software). A lane change reserved by radio was
  agreed in all 10 runs, with a mean reply time of 0.47 s, at 6 to 8 m/s [3].
- **University of Michigan with Toyota, 2024** (two human-driven cars with commercial radios, at a test-track
  junction). A reply came 32 ms after a request. Sharing intent gave a car a 7.5 s window to go first and
  negotiating gave 8.1 s. A 0.6 s reply delay erased the difference [4].
- **The same group, 2025** (simulation on that data). Both cars cleared in 13.3 s with no communication, 7.4 s
  with intent shared and 6.6 s with negotiation. The last case starts from a different state, so it is not
  quite like for like [5].
- **FHWA on the I-95 express lanes** (five cars, speed automated only, DSRC). A ramp car was released
  automatically to merge with a four-car platoon [1].

### How papers build the merge controller

- **Virtual platoon.** Project the ramp cars onto the mainline, sort everyone by distance to the merge point,
  and have each car follow the one ahead in that order. FHWA's version holds the gap for at least 200 m before
  the merge point [1]. Chen and others start at least 250 m out and, in their example, set the order once a
  second [10].
- A 2022 review calls the method smooth and safe but limited in efficiency gains. It names one real-car test,
  from 2010. It also says published work overstates how willing human drivers are to cooperate [9].
- **Two layers.** One fixes the order (first come first served, or an optimiser) and one drives [10, 12, 15].
  In Zhu and others, one mainline car slows early and the waiting ramp cars enter as a platoon into that
  single gap [11]. Chen, Srivastava and Ahn release ramp cars in batches into gaps pooled upstream [13].
- **Learning** sits on top of a model-based controller with a safety layer, and does not replace it [16; plan
  v01, sources 1 and 2].
- **The share of equipped cars decides the gain.**
  - FHWA's simulation: delay falls 77% with all cars equipped, 67% at 70% and 63% at 30%. At 0% it is worse
    than no cooperation. With human drivers the gap is often gone when the ramp car arrives [1].
  - Zhu and others: delay falls 89% overall against no control, but ramp delay rises 54% in one low-share
    case. At low shares they find no workable setting under the heaviest traffic and say the method should not
    be applied there [11].
  - Le and others: with every car automated, average travel time falls 11% at the highest flow tested [12].

### What it means for this plan

1. **v05's gap opening is the published method, started late.** Published versions begin 200 to 250 m out with
   an order. v05 asks about 13 m from the line. Parts 1 and 2 are that difference.
2. **Share intent all the time and ask rarely.** In the Michigan tests most of the benefit came from shared
   intent. Negotiation added little and was the part delay broke. The arrival notices are the shared intent,
   and the call stays for the one car that has to give something up.
3. **Queued ramp cars are a known case.** The published answer is to send them in as a group. This plan does
   the simpler thing first.
4. **Claim smooth, safe merges at high shares, not throughput.**
5. **`rule:hivemind-v06-order` is close to the published baseline** (first come first served, virtual
   vehicle). The paper needs a published baseline, and this one costs nothing extra to run.

### Not settled

- Only the abstracts of the two papers that define the 2016 challenge's merge protocol were readable [14].
- FHWA's newer CARMA merge report was blocked [21], so its details are left out.
- The Michigan tests were two cars at a junction, not a highway merge.
- The US rule's dates were read from the Federal Register page, not the FCC order itself [18].

## How it will be measured

- **Today's gates, unchanged**, graded as plan v01's rows were.
- **Movement numbers beside the gates**, for every comparison:
  - speed at the stop line, the share of ramp cars entering under 10 m/s, and time below 2 m/s;
  - time to merge, and go-to-wait switches;
  - asks made and completed, and how many seconds before arrival each ask came;
  - each helper's lost time and hardest braking, and arrival notices sent;
  - stops, emergency braking, cut-ins and collisions.
- **By position in the ramp line** (first, second, third, fourth) and by the share of our cars. The plan's
  claim is about the second and later cars at 12 and 16 of 16.
- **Independent traffic patterns, not rows.** A row set replays the same traffic at several shares, so a
  pattern is a road at a seed. Comparisons use an exact sign test over patterns.
- **Fresh rows for any claim.** The final number comes from a new held-out set, run once.
- **Movement is checked.** Speed traces for the key cases before a result is reported, and any video is
  labelled as a kinematic replay.

## Phases

| Phase | Work | Simulation | Cap | Needs |
|---|---|---|---|---|
| 0a. Count the room, from records | With committed scripts: repeat this plan's numbers; sort the late asks and the 95 go-to-wait switches by cause; find how long the simulator's planner said go while v12's test said wait | None | 0 s | H-14 |
| 0b. Count the room, with positions | Re-run 30 of the validation rows under v05 with every car's position recorded (the same traces): both yield ramps at 12 and 16 of 16 cars ours, and I-110 at 16 of 16. For each second and later ramp car: who is behind its first-come place, and could gentle braking from the first decision have opened its gap? | SUMO, repeating saved rows | 400 s | H-14 |
| 1. Build | The order, the notices, the early ask, the timed approach and the kept place, each behind its switch, with tests | Uncharged two-row code checks: at most 12, and 600 s in all | 0 s charged | H-15 |
| 2. Development | v06 and its variants against v05 on development rows, in at most 3 rounds | SUMO | 1,300 s | H-16 |
| 3. Fresh validation | v06 against v05 on a new validation set, used at most twice | SUMO | 600 s | H-16 |
| 4. Fresh held-out, once | v06, v05 and expert v12 on a new held-out set, with message-loss rows for v06 | SUMO | 1,100 s | H-16 |

- **Where the estimates come from.** Step `p4-01` ran 260 episodes in 361.8 s, 1.39 s each.
  - Phase 0b: 30 rows at about 12 s each when run one at a time with recording (plan v01's two video re-runs
    took 23.7 s), so about 360 s.
  - Phase 2: v05 once on 120 rows (about 170 s), then up to 3 rounds of two v06 variants (about 340 s each).
  - Phase 3: v06 and v05 on 100 rows, about 280 s per use.
  - Phase 4: three drivers on 200 rows (about 840 s) and v06 on 40 message-loss rows (about 60 s).
- **Row sets.** All seeds are inside this track's reserved 7,400,001 to 7,499,999.
  - Development: `hivemind-train`'s ten fault-free scenarios at 12 of its seeds (120 rows), and `hivemind-val`
    (60 rows). `hivemind-val` has been used twice and was read to write this plan, so it is a development set
    from now on.
  - `hivemind-val2`: the ten fault-free scenarios at seeds 7,403,001 to 7,403,010. 100 rows, 30 patterns.
  - `hivemind-held-out2`: the ten fault-free scenarios at seeds 7,404,001 to 7,404,020, and the four
    message-loss scenarios at the first 10 of those seeds. 240 rows, 60 patterns.
  - `hivemind-held-out` is never run again. Its records were read for the decision-gap analysis, so it can't
    judge v06.
- **Ledger.** Four new phases with their own allowances (`hivemind-5` to `hivemind-8`), so this plan can't
  spend plan v16's remainder.
- **Exit rules**, set before any of it is run:
  - **Phase 0 to 1.** Build only if, on the yield-ramp rows with 12 or 16 of 16 cars ours, at least 4 in 10 of
    the second and later ramp cars had a car of ours behind their first-come place that could have opened the
    gap with gentle braking from the first decision. Otherwise stop and report that early agreement has too
    little room on these rows. The threshold is my choice.
  - **Phase 1 to 2.** With every switch off v06 makes v05's decisions exactly. No collision and no emergency
    braking in any code check. The timed approach reaches its run-up with a helper, or that part is dropped.
  - **Phase 2 to 3.** v06 is better than v05 on the movement numbers for second and later ramp cars, with no
    collision, no more emergency braking or cut-ins than v05, and no fewer patterns passing the gates.
  - **Phase 3 to 4.** The same on fresh rows. A flaw found there is fixed and checked once more on those rows,
    which is their second and last use.
  - **Phase 4.** The main comparison is v06 against v05 by pattern, with an exact two-sided sign test. A
    collision under v06 means v06 is not the result.

## Decisions for you

- **H-14, start Phase 0** (new). Committed analysis scripts, saved records, and a re-run of 30 validation rows
  with positions recorded, capped at 400 s on a new ledger phase. Recommended: yes. It decides whether anything
  is built.
- **H-15, build if Phase 0 passes its rule** (new). Code in this track's own files, tests, and at most 12
  uncharged two-row code checks (600 s in all). Recommended: let Phase 0's rule decide. I report the count
  either way before building.
- **H-16, the budget for Phases 2 to 4** (new). 1,300 s, 600 s and 1,100 s: 3,000 s in all, each on its own
  ledger phase. It can wait until Phase 1 is built.
- **H-17, the order of work** (new). The yield ramps first and the lane end second (recommended), or both
  together.
- **H-18, the timed approach** (new). Import expert v13's arithmetic unchanged (recommended), or write this
  track's own. v13 is the main session's file, and I'd tell that session in the coordination file.
- **Still open from plan v01:** H-9 to H-13. This plan takes H-9 as recommended there (v05 with calls is the
  parent) and needs none of the others.

## Risks and open questions

- **The rows give little warning.** The first ramp car in a line is 3 to 4 s from its stop line when a row
  starts. Nothing in this plan helps it. A road where cars approach from farther away would give more room,
  and these rows can't show that.
- **The gate grades against the simulator's own planner.** A profile the planner didn't choose can fail the
  speed match even when it is safe and quick. On I-110 this rules out a faster approach by the driver alone.
- **The timed approach has not worked yet.** v13's ran on 6 of 68 cars and never reached its run-up.
- **More helpers engaged earlier means more helper cost.** Plan v01 measured 56.0 s lost by helpers on its
  held-out rows. Every comparison reports it.
- **A promise must never commit a ramp car.** v02's collision is the precedent. v06 keeps v12's gap test as
  the only way in.
- **Notices add radio traffic.** Up to 16 cars sending twice a second. They are counted, and the message-loss
  rows test what happens when some are lost.
- **Two validation sets and one held-out set are now spent for design.** v06 is judged only on rows nobody has
  read.
- **Low shares.** With 4 of 16 cars ours there is often no car of ours behind the place. The research finds
  the same [1, 11].
- **Carried over from plan v01:** SUMO's human drivers react in 0.1 s and never err; the rule drivers read the
  simulator's state directly; none of this is physics.

## Sources

New for this plan. Plan v01's list still applies, and "plan v01, source N" above points into it.

Read in full, or in the chapters used. The numbers quoted were checked again in the text on November 30, 2026:

1. FHWA-HRT-21-008, bundled speed harmonization, cooperative adaptive cruise control and cooperative merge on
   managed lanes (merge algorithm, simulation results and field experiment chapters).
   <https://www.fhwa.dot.gov/publications/research/operations/21008/21008.pdf>
2. Parra and others, ITS-G5A communication performance in the 2016 challenge's cooperative driving experiments,
   2017. <https://invett.aut.uah.es/sotelo/IV2017-Communications.pdf>
3. Heß, Lattarulo and Pérez, negotiation of cooperative maneuvers for automated vehicles: experimental results,
   2019. <https://elib.dlr.de/127225/>
4. Wang, Avedisov, Altintas and Orosz, negotiation in cooperative maneuvering using conflict analysis, 2024.
   <https://public.websites.umich.edu/~orosz/articles/2024_IVS_Wang_Avedisov_Altintas_Orosz.pdf>
5. Deng, Avedisov, Wang, Altintas and Orosz, negotiation protocol design using conflict charts, 2025.
   <https://public.websites.umich.edu/~orosz/articles/2025_IVS_Deng_Avedisov_Wang_Altintas_Orosz.pdf>
6. Maksimovski, Festag and Facchi, survey of decentralized cooperative maneuver coordination, 2021.
   <https://www.scitepress.org/Papers/2021/104425/104425.pdf>
7. Mizutani, Tsukada and Esaki, AutoMCM, a maneuver coordination service, 2021.
   <https://arxiv.org/pdf/2107.06627>
8. Monteuuis and others, misbehavior in the maneuver sharing and coordination service, 2022 (plan v01's source
   35, now read in full). <https://www.arxiv.org/pdf/2211.02579>
9. Zhu, Easa and Gao, merging control strategies at freeway on-ramps: a comprehensive review, 2022.
   <https://arxiv.org/pdf/2202.09457>
10. Chen, Wang, Gong, Zhou and Ran, distributed control for on-ramp merging: a virtual rotation approach, 2021.
    <https://arxiv.org/abs/2103.15047v1>
11. Zhu, Gao, Li, He and Olaverri Monreal, bi-level ramp merging coordination for dense mixed traffic, 2024.
    <https://research.chalmers.se/publication/540730/file/540730_Fulltext.pdf>
12. Le, Wang, Orosz and Malikopoulos, coordination at merging roadways in mixed traffic, 2023.
    <https://arxiv.org/pdf/2304.05314>
13. Chen, Srivastava and Ahn, controlling lane changes at freeway merge bottlenecks in mixed traffic, 2021.
    <https://par.nsf.gov/servlets/purl/10301062>

Abstract or official page only:

14. Ploeg and others, and Dolk and others, on the 2016 Grand Cooperative Driving Challenge, 2018.
    <https://repository.tudelft.nl/record/uuid:30b702e0-d28d-46bc-b786-6c352b074f32>,
    <https://research.tue.nl/nl/publications/cooperative-automated-driving-for-various-traffic-scenarios-exper/>
15. Li, Zhou, Ye, Jiang and Wang, sequencing-enabled hierarchical on-ramp merging control, 2023.
    <https://arxiv.org/abs/2311.14924>
16. Li and others, human-aligned safe reinforcement learning for on-ramp merging, 2025.
    <https://arxiv.org/pdf/2503.02624>
17. SAE J3186, maneuver sharing and coordinating service (the standard's own page).
    <https://saemobilus.sae.org/standards/j3186_202303-application-protocol-requirements-maneuver-sharing-coordinating-service>
18. FCC, use of the 5.850 to 5.925 GHz band, Federal Register, December 13, 2024 (the first part of the page).
    <https://www.govinfo.gov/content/pkg/FR-2024-12-13/html/2024-28980.htm>

Search result only:

19. SAE J3224 and ETSI TS 103 324, sensor sharing.
    <https://saemobilus.sae.org/standards/j3224_202208-v2x-sensor-sharing-cooperative-automated-driving>,
    <https://www.etsi.org/deliver/etsi_ts/103300_103399/103324/02.01.01_60/ts_103324v020101p.pdf>
20. A security credential management system for V2X communications.
    <https://ar5iv.labs.arxiv.org/html/1802.05323>
21. FHWA-HRT-25-088, the newer CARMA cooperative merge report (blocked to the reader).
    <https://highways.fhwa.dot.gov/sites/fhwa.dot.gov/files/FHWA-HRT-25-088.pdf>
