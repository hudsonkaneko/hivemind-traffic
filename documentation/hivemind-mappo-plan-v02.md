# Hive-mind plan v02: give every ramp car a place before it reaches the line

Written by Claude (the "hivemind mappo solver" session) on November 30, 2026, on branch
`2026-11-29-hivemind-mappo`. It follows [plan v01](hivemind-mappo-plan-v01.md), whose four phases are done, and
the [analysis](hivemind-mappo-analysis-v01.md) written after them.

**Status: Phases 0 to 3 are done, and the lead Phase 3 left has been tested and not confirmed (December 1, 2026).
On fresh rows one v06 variant meets the rule, by a small margin and not through the cooperation this plan built:
at the two yield ramps no v06 driver beats v05. Its gain at I-110 came from a longer time limit on a call. On 40
new I-110 rows that limit by itself is not confirmed: better in 2 of 20 traffic patterns and worse in 1. v05
stays this track's driver. Phase 4, the last unseen rows, has not been run and I don't recommend it.**

- **Phase 0:** the count passed this plan's rule. 19 of the 36 later ramp cars have room for an early ask (53%,
  where the rule needs 40%), all of them in the rows where every car is ours.
- **Phase 1, first part:** `rule:hivemind-v06-order` gives every ramp car a place and an early ask. In six
  two-row code checks it completed requests where v05 completes none and halved the crawling, but the cars
  still cross their stop line at about 7 m/s and it loses a gate row on that pair. See "Phase 1 results so far".
- **Phase 1, second part:** `rule:hivemind-v06` adds the binding commitment you approved (decision H-19: "Yes,
  with commitment"). On the same two rows it passes both where v05 passes one, with no safety event, and its ramp
  cars merge 3.9 s sooner each. The other cars pay for most of that: all 16 together gain 4.5 s over the two
  rows. See "Phase 1 results: the binding commitment".
- **Phase 2:** five charged steps, 720 episodes, 1,174.0 s of the 1,300 s, on 120 development rows. No collision
  and no emergency braking. See "Phase 2 results".
  - `rule:hivemind-v06` moves the ramp cars most (merges 3.4 s sooner each for the later cars, 222 s less road
    time) and passes 96 rows to v05's 98.
  - `rule:hivemind-v06-near` passes the most rows (106) and gives up most of the movement.
  - `rule:hivemind-v06-first` (only the first car in a line cooperates, and only when it can cross fast) is the
    one that meets every line of the rule, on the 80 rows it ran: 69 rows to v05's 66, and 135 s less road time.
  - When every car is ours, the merge gate counts a car that merges early through a helper's gap as too slow.
- **Phase 3:** one charged step, 305 episodes, 523.5 s of the 600 s, on 100 fresh rows. No collision and no
  emergency braking. See "Phase 3 results".
  - `rule:hivemind-v06-first` meets the rule: 70 rows pass to v05's 68, and all vehicles spend 55 s less on the
    road. `rule:hivemind-v06-near` passes 76 rows and does not meet it (326 s more road time).
  - The gain is at the I-110 lane end (15 of 20 rows to v05's 9), where no car ran up on a commitment. The likely
    cause is that the v06 drivers' calls may last 30 s where v05's end after 15 s.
  - At the two yield ramps `-first` passes 55 of 80 rows to v05's 59.
- **The call's time limit by itself (decision H-22):** one charged step, 125 episodes, 281.6 s (over the 250 s
  cap I set; the machine was in use), on the 120 development rows. No collision and no emergency braking. See
  "The call's time limit by itself".
  - `rule:hivemind-v05-30s` is v05 with an agreed call allowed 30 s in place of 15 s. At the ramps it drives all
    96 rows exactly as v05 does. At I-110 it passes 19 of 24 rows to v05's 18 and v06's 20.
  - Read from the traces afterwards: at I-110, `-first` drives exactly as this driver does on all 16 rows both
    ran. So `-first`'s fresh-row gain at I-110 is very likely the time limit alone.
  - Worked out from the saved fresh rows, and not run: this driver would pass 74 of the 100 fresh rows, to v05's
    68 and `-first`'s 70. The confirmation below does not bear that out.
- **The confirmation on new I-110 rows (decision H-23):** one charged step, 82 episodes, 252.5 s of the 300 s, on
  40 rows no driver had seen. No collision and no emergency braking. See "The confirmation on new I-110 rows".
  - By the rule fixed beforehand it is **not confirmed**: better in 2 of the 20 patterns and worse in 1 (the bar
    needed at least 6 better with none worse). 30 rows pass to v05's 29.
  - The fresh rows were unusual: with every car ours v05 failed 7 of 10 I-110 rows there, against 3 of 20 here and
    2 of 12 on development rows.
- **Closed** on December 1 with [analysis v02](hivemind-mappo-analysis-v02.md), which scores the work against the
  end goal: the goal performance was not reached.
- **The gate question sized** on December 1 (decision H-25: "Yes, size it"), from saved episodes with no run:
  [hivemind-gate-question-v01.md](hivemind-gate-question-v01.md). The grading of a car's approach decides 15 to
  21 fresh rows in 100 for every driver that ran them, v05 included, and 9 of expert v12's 80 first held-out
  rows.
- **The review is asked** (decision H-21, December 1: "Yes, ask it"). The main session, which owns the gate, has
  the request and the numbers. Nothing has changed in the gate.
- **The main session's view** (December 1, the same day): keep grading the approach and regrade nothing. If the
  gate changes, it should be a new measure of what the approach costs, read from the environment only and tried
  on fresh rows for both tracks. That decision is yours, in the main session. See "The main session's review" in
  the gate document.
- **Decided** (December 1, in the main session): "Keep it as is". The approach stays graded and nothing is
  regraded. H-21 is closed.
- **What came next:** the showcase plan, [hivemind-showcase-plan-v01.md](hivemind-showcase-plan-v01.md). Its
  first four scenes, which you started on December 1 ("Yes, start"), are filmed:
  [hivemind-showcase-films-v01.md](hivemind-showcase-films-v01.md). Every film is a kinematic replay.
The end goal this work is judged against is [hivemind-end-goal-v01.md](hivemind-end-goal-v01.md).

The plan itself was written before Phase 0 and is kept as written. Two scratch scripts read saved decision
records for it; their numbers are marked "measured for this plan" below, and Phase 0 derived them again with a
committed script.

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

- **Phase 0 result (added November 30).** The room is there when every car is ours: 19 of 20 later ramp cars
  have a car of ours behind their place that could open the gap with gentle braking from the first decision. At
  12 of 16 it is 0 of 16, because a human driver stands in each of those ramp lines. The rule passed at 53%.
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
| 0a. Count the room, from records | With committed scripts: repeat this plan's numbers; sort the late asks and the 95 go-to-wait switches by cause; find how long the simulator's planner said go while v12's test said wait | None | 0 s | Done on November 30 |
| 0b. Count the room, with positions | Re-run 30 of the validation rows under v05 with every car's position recorded (the same traces): both yield ramps at 12 and 16 of 16 cars ours, and I-110 at 16 of 16. For each second and later ramp car: who is behind its first-come place, and could gentle braking from the first decision have opened its gap? | SUMO, repeating saved rows | 400 s | Done on November 30: 73.7 s charged |
| 1. Build | The order, the notices, the early ask, the timed approach and the kept place, each behind its switch, with tests | Uncharged two-row code checks: at most 12, and 600 s in all | 0 s charged | H-15 |
| 2. Development | v06 and its variants against v05 on development rows, in at most 3 rounds | SUMO | 1,300 s | Done on December 1: 1,174.0 s charged |
| 3. Fresh validation | v06 against v05 on a new validation set, used at most twice | SUMO | 600 s | Done on December 1: 523.5 s charged, one use |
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
    collision, no more emergency braking or cut-ins than v05, and no fewer patterns passing the gates. Added
    after Phase 1, before any of Phase 2 is run: and all 16 cars together make their last decisions no later
    under v06 than under v05, summed over the rows. (On Phase 1's two rows the ramp cars gained 33.6 s and the
    other cars lost 29.1 s.)
  - **Phase 3 to 4.** The same on fresh rows. A flaw found there is fixed and checked once more on those rows,
    which is their second and last use.
  - **Phase 4.** The main comparison is v06 against v05 by pattern, with an exact two-sided sign test. A
    collision under v06 means v06 is not the result.

### Phase 0 results

Run on November 30, 2026, after your "Start Phase 0" (decision H-14). SUMO only, no physics.

**What ran**

- **The code and the rule came first.** `experiments/hivemind_room.py` was committed with the exit rule and every
  class written out before any row ran (`8aa67ca`).
- **0a read saved records** (no simulation): v05 on the 140 fresh rows, 207 ramp cars, 16 of them failing.
- **0b ran step `p0-01` once.** 30 validation rows under `rule:hivemind-v05-probe`, which is v05 with a log and
  nothing else. All 30 traces equal the ones v05 saved, so the log changed nothing. `traffic/hivemind_driver.py`
  is untouched.
- **Cost:** 73.7 s charged on the new ledger phase `hivemind-5`, of the 400 s cap.
- **Evidence:** `documentation/evidence/hivemind-room/` (`records.json`, `room.json`) and
  `documentation/evidence/hivemind-benchmark/p0-01/`.

**The rule passed, in the rows where every car is ours**

A ramp car "has room" when the car behind its first-come place is ours and would agree, at the first decision, to
open the gap with gentle braking.

| Rows | Later ramp cars of ours | With room | The others |
|---|---|---|---|
| 16 of 16 cars ours (12 rows) | 20 | 19 | 1: the car behind could not open the gap in time |
| 12 of 16 cars ours (12 rows) | 16 | 0 | All 16 stand behind a human driver in their ramp line |
| Both (the rule) | 36 | 19, or 53% | The rule needs 40% |

- **None of the room is at 12 of 16.** In every one of those lines with later cars of ours, one of the first
  two cars is a human driver. This plan gives a car behind a human driver no place, because nobody can know when
  that driver will go.
- **The braking asked of a helper is small.** Of the 19, 5 would need none, the median is 0.14 m/s², and the
  most is 0.93 m/s².
- **Two ramp cars usually arrive in one gap of the stream.** At 16 of 16, 17 of the 20 share the car behind
  their place with the ramp car ahead. Ramp cars would arrive about 2 s apart, and in the row opened the
  stream's cars pass 2.5 to 3.7 s apart.
- **There is still room with one helper to a ramp car.** Giving each helper to one ramp car only, down the
  whole line, leaves all 20 with room. That count was added after the first one and is not part of the rule.
- **A firmer helper changes little.** At 1.5 m/s² the count is 20 of 20.
- **How long they have.** Running up from where they stand, the cars in places 1 to 4 would reach the merge
  point a median 4.8, 7.0, 9.5 and 11.2 s after the first decision.
- **First cars in a line** (not in the rule): 10 of 20 have room, 6 are too late, and 4 have a human driver
  behind their place.

**What "room" does not show.** It is necessary, not enough. It says a helper could open the gap for a ramp car
that runs up without waiting. Whether the ramp car can keep that run-up depends on v12's gap test passing before
the car must brake for the line. Phase 1's first code check tests exactly that.

**What the saved records add (0a)**

- **The plan's numbers hold on all 140 rows.** Ramp cars are first on record 36 to 146 m from their stop line
  (median 81 m), 3.5 to 13.4 s away at their speed (median 7.5 s). All 207 have a junction plan from their first
  record.
- **v05 asks as soon as its rule lets it.** 66 of the 207 ramp cars asked at least once, and more than half of
  those asked at the very first decision. No car that never asked spent a decision waiting for a car of ours
  without asking it.
- **The line is what holds asks back.** Ramp cars spent 962 s not first in line: 105 s by cars before their
  first ask, and 857 s by the 141 cars that never asked.
- **v05's own asks fail for lack of time.** On the 16-of-16 yield-ramp validation rows it made 55 asks and got
  110 answers, 106 of them "too late".
- **Almost every switch from go to wait is a car ahead on the ramp:** 124 of the 134 switches, in 95 cars. 7 had
  no car behind and 3 began while the car was braking.
- **Where the gate's misses fall.** The 16 failing cars missed the speed match in 552 of their 2,555 graded
  samples: 341 while first in line with v12's test saying wait, 206 after committing, and 5 later. None fell
  while a car was not first in line, because the gate's reference is capped by the car ahead.
- **I-110.** Over all 140 rows the free-road term is the lowest limit in 82% of decisions before the lane that
  ends and 84% on it, and the target comes from the simulator in 97% and 95%.

**The lane end (I-110): nothing learned.** The probe's lane-end field came back empty. That was my error: the
environment's lane-change context has no entry for the car behind. Rebuilt from the logged positions, 13 of the
16 cars had no car behind them on the same stretch of the lane they wanted, at their first logged decision on the
lane that ends. Of the other three, two had a car alongside and one had room. Cars further back were not logged in
a form this count can use.

**What this changes in the plan**

1. **Part 4 (keep the place) has almost nothing to fix.** The switches it aimed at are a car ahead on the ramp,
   and part 1 removes those: a car plans behind the car ahead and does not commit ahead of its turn. I'd fold
   part 4 into part 1 and drop its switch.
2. **Expect the gain at 16 of 16 only.** A line with a human driver in it gets nothing from this design. Giving
   it something is a separate design that this plan doesn't contain.
3. **Two ramp cars to a gap is the normal case, so v06 needs a rule for it from the start.** The strict count
   says the later car can take the next car back. Sending both into one gap stays left out.
4. **The lane end stays second.** Its count has to be done again, with a proper log, in Phase 1's code checks.

### Phase 1 results so far: the order and the early ask

Run on November 30, 2026, after your "ok lets continuie while continually looking at the tests and metrics",
which I read as decision H-15. SUMO only. These are two-row code checks, uncharged: **a look, not a benchmark
result.**

**What is built**

- **`rule:hivemind-v06-order`:** driver v05, with these behind a switch (`order`) that is off in every other
  driver id:
  - a ramp car behind another car of ours in its line gets a place and asks for it at the first decision;
  - it never commits ahead of its turn;
  - the car asked is the first that can be ready in time, which is often one car further back, and the car
    behind the gap it would take anyway can be asked to keep that gap;
  - the first car in a line asks the same way;
  - a car keeps its agreed crossing time, and its call, when it becomes first in its line;
  - a car with a place holds a little under its steady speed, so its last 3 s are a run-up.
- **A scoreboard:** `experiments/hivemind_marks.py` prints the end goal's marks for any finished run.
- **Tests:** all 207 of this track's tests pass, 33 of them new.
- **Not built:** the lane end, and the timed approach as this plan described it.

**The checks**

Rows 1 and 7 of `hivemind-val`: the Pasadena and Adams ramps with all 16 cars ours and four ramp cars in a line.
Six checks (18 to 23), 24 episodes, 365 s of clock, of the 12 checks and 600 s this phase allows. In every check
v05's trace equalled its saved one. No check recorded a collision, emergency braking, a cut-in or a stop.

| Check | What changed | Requests completed | Later cars through a helper's gap | Mean speed at the stop line | Under 2 m/s | Merge time per ramp car, against v05 | Rows passing the gates |
|---|---|---|---|---|---|---|---|
| v05, every check | | 0 of 9 | 0 of 6 | 7.4 m/s | 13.6 s | | 1 of 2 |
| 18 | First build | 0 of 11 | 0 of 6 | 7.1 m/s | 10.1 s | 0.2 s later | 1 of 2 |
| 19 | The agreed time is kept at the hand-over | 0 of 12 | 0 of 6 | 7.2 m/s | 10.1 s | Level | 1 of 2 |
| 20 | The call is kept while the car ahead crosses | 0 of 11 | 0 of 6 | 6.7 m/s | 17.3 s | 0.7 s later | 2 of 2 |
| 21 | The car asked is one that can be ready | 1 of 11 | 1 of 6 | 7.5 m/s | 10.1 s | 0.7 s sooner | 1 of 2 |
| 22 | One helper to a car, counted right; the first car asks the same way | 2 of 6 | 1 of 6 | 6.5 m/s | 10.6 s | 0.3 s sooner | 0 of 2 |
| 23 | Slow early, then run up | 2 of 6 | 1 of 6 | 7.0 m/s | 7.2 s | 0.5 s sooner | 0 of 2 |

Seven of the eight ramp cars crossed their stop line under 10 m/s in every row of the table.

**What the checks showed**

1. **Asking early works as plumbing.** The second car in a line asked at 0.1 s and had its helper at 0.3 s. In
   v05 that car may not ask.
2. **The hand-over needed three fixes.** When a car became first in its line it lost its call: the old rules
   asked its helper for an earlier arrival, and for the half second the car ahead straddles the line they said
   it was "not its turn". A promised car's fallback plan also "took" the next car's helper.
3. **The first-come place is usually too tight.** In check 20 a helper at 23.5 m/s braked at 1.0 m/s² for 7 s
   behind a ramp car that would cross at 9 m/s. Expert v12's gap test never passed, because it judges the car
   behind at the speed it has now and wanted about 70 m. The ramp car began braking for its line 38 m out,
   slowed to 5 m/s, and then needed a larger gap still.
4. **Phase 0's count was too kind here.** It assumed the ramp car crosses at its run-up speed, 15 to 18 m/s. In
   these rows the ramp cars cross at 7 to 10 m/s.
5. **A place one car further back works.** In check 21 the second car asked the car behind its natural gap to
   keep it, which cost that car 0.08 m/s² of braking. It crossed at 10.4 s, where it had crawled until 15.1 s.
6. **The "too late" answers are gone.** In checks 22 and 23 no ask was refused (v05: 9 of 9).
7. **The cars still cross slowly, and the gate count is worse.** At about 7 m/s the merge gate's speed match
   fails on both rows, where v05 passes one. Less crawling and sooner merges did not move the gate.

**Against the end goal's marks.** Two rows are a look, not the exam.

| Mark | v05 | v06-order (check 23) | Pass mark |
|---|---|---|---|
| C1, later ramp cars through a helper's gap | 0 of 6 | 1 of 6 | At least half |
| C2, time to merge against v12 | Not compared | 0.5 s sooner than v05 | 2.0 s sooner than v12 |
| C3, entries under 10 m/s | 7 of 8 | 7 of 8 | A third fewer |
| M1 to M3, safety events | None | None | None, or no more than v12 |
| M5, rows passing with all 16 ours | 1 of 2 | 0 of 2 | 80% |

**What this says about the design**

- **The speed difference is under everything.** The stream runs at 21 to 24 m/s and ramp cars cross at 7 to
  10 m/s. A gap v12's test accepts at that difference is 70 to 90 m.
- **The lever left is the crossing speed.** A ramp car that crossed at 13 m/s or more would need a far smaller
  gap and would match the gate's reference. To do that it has to run up before v12's test has passed, and no
  rule in v05 or v06-order allows that. Driver v02 did it on a helper's promise and collided when the helper
  withdrew.
- **So part 3 turns on one safety question** (decision H-19 below): on what evidence may a car run up to its
  line before v12's gap test has passed?
- **`rule:hivemind-v06-order` is not a candidate as it stands.** It completes requests and halves the crawling,
  and it loses a gate row on this pair.

**Left in this phase after these six checks:** 6 checks and 235 s.

### Phase 1 results: the binding commitment

Run on November 30, 2026, after your "Yes, with commitment" (decision H-19). My question was: "May a ramp car
run up before its gap test passes, on a helper's binding commitment?" I had said I would test it with
hard-braking and lost-message checks before any charged run. SUMO only. These are code checks on two rows,
uncharged: **a look, not a benchmark result.**

**What is built**

`rule:hivemind-v06` is `rule:hivemind-v06-order` with these, behind a switch that is off in every other driver
id (`traffic/hivemind_driver.py`, `traffic/hivemind_order.py`, `traffic/hivemind_ghost.py`):

- **The helper is bound.** Once it has agreed it does not withdraw; only its ramp car ends the call. It holds
  the environment's own following gap behind the ramp car's crossing: 2.5 m, plus 1.5 s of its speed, plus twice
  the speed difference, plus a small margin. It is judged at the speed it will have when the ramp car crosses.
  Expert v12's gap test judges the car behind at the speed it has now, as if it would not slow.
  - It brakes at the steady rate that gets it there, and a fifth more so it is early.
  - It brakes at no more than 1.5 m/s² until its ramp car is on its way in, and at no more than 3.0 m/s² after.
- **The ramp car may run up before v12's test passes** when all of these hold:
  - it is first in its line;
  - every car ahead of its helper will have cleared;
  - its helper can be at that gap with at most 1.5 m/s² of steady braking;
  - no human driver is close behind the helper.
- **Once running up it stays committed** while its helper can still be there with at most 3.0 m/s². If not, or
  if a car ahead is no longer clear, expert v12's own rules decide: stop if it can, else v12's dilemma rule.
- **The run-up is timed behind the car ahead of the place:** no nearer than 1.7 s and 2 m. Expert v7's own rule
  is 1.0 s after that car's front has passed.
- **A car behind a bound helper does not brake for the ramp car.** The helper stands between them.
- **A helper's answer is judged by what the bond asks of it,** and a car keeps the helper it has already asked
  while that helper can still do it.
- **Inside the gate's window a car keeps near the environment's target.** In the 6.3 s before the crossing it
  expects, a car with a place drives no more than 1.5 m/s under that target. Before that it may still slow
  early for its place. `rule:hivemind-v06-early` is the same driver without this rule.
- **Five fault variants,** which are checks and not ways to drive: `-brake`, `-loss30`, `-loss`, `-silent` and
  `-silent-late`.
- **Tests:** all 217 of this track's tests pass, 43 of them on the order and the bond.

**The checks**

Rows 1 and 7 of `hivemind-val`, as before. Five checks (24 to 28), 14 episodes, 206.2 s of clock. With checks 18
to 23 that is 11 checks and 571.2 s of the 12 checks and 600 s this phase allows.

| Check | Drivers | Rows | What changed | Clock |
|---|---|---|---|---|
| 24 | v06 | 1, 7 | First build of the bond | 30.3 s |
| 25 | v06 | 1, 7 | A steady hold for the helper; cars behind a bound helper; the timed run-up; near the environment's target all the way | 30.6 s |
| 26 | v06, v06-early | 1, 7 | A car keeps the helper it asked; near the environment's target only inside the gate's window (v06), or never (v06-early) | 58.2 s |
| 27 | v05, `-brake`, `-loss30`, `-silent` | 1 | Fault checks | 58.9 s |
| 28 | `-silent-late`, `-loss` | 1 | Fault checks that land during a run-up | 28.2 s |

**The marks on rows 1 and 7.** Two rows are a look, not the exam. "v06" is check 26's driver, which is the code
as committed.

| | v05 | v06-order (check 23) | First bond (check 24) | Check 25 | v06 | v06-early |
|---|---|---|---|---|---|---|
| Rows passing the gates, as recorded | 1 of 2 | 0 of 2 | 1 of 2 | 1 of 2 | 2 of 2 | 1 of 2 |
| Rows passing, as the fresh rows are graded | 1 of 2 | 0 of 2 | 1 of 2 | 2 of 2 | 2 of 2 | 1 of 2 |
| Collisions, emergency braking, cut-ins, stops | None | None | None | None | None | None |
| Requests completed | 0 of 9 | 2 of 6 | 4 of 8 | 2 of 8 | 3 of 8 | 3 of 8 |
| Later cars through a helper's gap (mark C1) | 0 of 6 | 1 of 6 | 3 of 6 | 1 of 6 | 2 of 6 | 2 of 6 |
| Ramp cars that ran up on a commitment | | | 4 | 2 | 4 | 4 |
| Mean speed at the stop line | 7.4 m/s | 7.0 m/s | 9.5 m/s | 7.2 m/s | 8.6 m/s | 9.0 m/s |
| Entries under 10 m/s (mark C3) | 7 of 8 | 7 of 8 | 4 of 8 | 6 of 8 | 5 of 8 | 4 of 8 |
| Under 2 m/s, all ramp cars | 13.6 s | 7.2 s | 0.0 s | 11.5 s | 6.6 s | 6.6 s |
| Merge finished, per ramp car, against v05 (mark C2) | | 0.5 s sooner | 4.8 s sooner | 3.0 s sooner | 3.9 s sooner | 4.0 s sooner |
| Hardest braking of a helper or the car behind one | None measured | 1.0 m/s² | 4.4 m/s² | 1.6 m/s² | 1.9 m/s² | 1.7 m/s² |
| All 16 cars' last decisions together, against v05 | | 22.5 s later | 7.2 s sooner | Not counted | 4.5 s sooner | 7.5 s sooner |

**Who pays.** The last row adds up when each of the 16 cars made its last decision, over both rows.

| Against v05, both rows | v06 | v06-early |
|---|---|---|
| The 8 ramp cars | 33.6 s sooner | 34.9 s sooner |
| The 24 other cars | 29.1 s later (the worst car 7.0 s) | 27.4 s later (the worst car 6.3 s) |
| All 32 | 4.5 s sooner | 7.5 s sooner |
| Row 1 alone | 4.7 s later | 1.6 s later |
| Row 7 alone | 9.2 s sooner | 9.1 s sooner |

A ramp car that enters at 9 m/s in front of a stream at 21 m/s slows the cars behind it until it is up to
speed. Under v05 it waits for the stream to pass instead, and the stream loses nothing. The end goal's mark C4
asks that the gain be three times the helpers' loss; on these two rows, counted this way, it is about 1.2 times.
The driver's own "who pays" figure counts only the time a call is live (5.7 s for the helpers and 1.0 s for the
cars behind them in check 26) and misses the rest.

**The fault checks, on row 1 only**

| Fault | What happened | Result |
|---|---|---|
| The car that ran up brakes as hard as it can for 2 s after its line (`-brake`) | Two cars did: one reached 3.6 m/s² and slowed from 9.4 to 7.5 m/s, the other 4.45 m/s² and from 8.4 to 5.0 m/s | No collision and no emergency braking. Least time to collision 6.2 s, least headway 2.0 s. The helpers braked at up to 3.25 m/s², by the environment's own following limit. Two later run-ups were given up and those cars waited as v12 would. The row failed its merge gate, as a row with this test in it must. |
| 30% of messages lost, the rest 0.4 s late (`-loss30`) | No call was ever agreed | The cars drove as v05 does, within 1 s. No event. It did not try the bond. |
| 30% of messages lost at the usual 0.1 s (`-loss`) | Three calls agreed and two cars ran up. One helper's side of a call timed out once (at 6.3 s); its ramp car's side lasted to the crossing | Merge times within 0.1 s of the run without loss. The row passed. No event. |
| The helper's radio fails 1 s after it agrees (`-silent`) | That was before any run-up. The call ended | The cars drove on as v12 would, about 1 s later than v05. No event. It did not try the bond. |
| The helper's radio fails 6.5 s after it agrees (`-silent-late`) | That was 1.5 s into its ramp car's run-up. The call ended on both sides, and the helper held the gap for 8 more decisions until the ramp car had crossed | The same merge times as without the fault. The row passed. No event. |

In `-silent-late` the helper knows its ramp car is still running up because it reads that car's commit record
directly, as every driver in this family reads the simulator's state. Only a call's own messages go over the
modelled radio. So that check shows the hold does not depend on the call staying alive. It does not show that a
real helper would know.

**What the checks showed**

1. **The bond does what it was built for.** In check 24 four ramp cars ran up on a commitment, none crawled, and
   three of the six later cars went through a helper's gap.
2. **It needed four repairs after check 24.**
   - A car two back in the stream braked at 4.4 m/s² for a ramp car that had just run up. Expert v3 projects
     every committed ramp car as a leader for every mainline car in range, 25 m ahead in that case.
   - A helper braked at 3.0 m/s² for a second where 1.4 was needed, because its rule jumped to the firm limit
     the moment its ramp car ran up.
   - One car crossed 1.48 s behind the car ahead of its place, under the gate's 1.5 s. That car was a helper
     that had slowed for the ramp car before.
   - The second car in a line slowed early for its place and was more than 2 m/s under the gate's reference for
     2.4 s of its window (a speed match of 0.876, where 0.9 passes).
3. **Keeping near the environment's target all the way loses the run-ups** (check 25). The third and fourth cars
   closed up on the car ahead, reached the line with no room, and their helpers could no longer be bound within
   1.5 m/s². They crawled again.
4. **Keeping near it only inside the gate's window keeps both** (check 26). The time a car agreed with its helper
   told it when the window starts: the second car's agreed time was 7.5 to 8.3 s and it crossed at 8.3 s.
5. **The environment's planner decides how fast a committed car goes.** At a yield entry it looks only at the
   nearest car ahead and behind, at constant speed. Expert v12 aims a committed car at the gate's reference,
   which follows the planner's target at no more than 1.5 m/s² up. In check 24 the fourth car was committed for
   5 s and still crossed at 7 m/s: the planner's target had dropped to 1.3 m/s behind a car 3 to 10 m ahead of
   it in the shared projection, came back to 11 m/s and more, and the reference was still under the car's own
   speed at the line.
   - **Not tried, and the first thing I would try next:** the gate accepts any speed between its reference and
     the planner's target. A car running up on a bond could aim at the planner's target and still match.
6. **The later cars still wait on these rows.** On row 7 one run-up was given up, and three ramp cars spent 6 to
   11 s under 5 m/s (11 to 15 s under v05). On row 1 the fourth car's helper was given up at the hand-over, when
   it needed just over 1.5 m/s², and that car crossed at 5.8 m/s.

**Against this plan's rule for going on to Phase 2**

| The rule | Where it stands |
|---|---|
| With every switch off v06 makes v05's decisions exactly | v05 gave its saved trace on row 1 after the last code change (check 27). Row 7 was not run again after check 23, which was before the bond's code. Settled in Phase 2: v05 gave its saved traces on 11 rows of `hivemind-val`, one of every scenario and row 7, and on three of them again after round 2's code. (I first wrote here that Phase 2's 120 rows have saved v05 traces. They don't: no earlier step ran v05 on `hivemind-train`.) |
| No collision and no emergency braking in any code check | Met in all 11 checks |
| The timed approach reaches its run-up with a helper | Met: four ramp cars on the two rows |

**Not verified**

- **Two rows.** Both are yield ramps with all 16 cars ours. Nothing here has run with human drivers on the road,
  so the rule against running up on a helper with a human driver close behind it has not been exercised.
- **The fault checks ran on one row.**
- **The lane end (I-110)** has not been run under v06.
- **SUMO only,** with no physics.

**Left in this phase:** 1 check and 28.8 s. A two-row check takes about 30 s, so I stopped there.

### Phase 2 results: driver v06 and its variants against v05 on development rows

Run on December 1, 2026, after your "Yes, start Phase 2" (my question: "Start the charged Phase 2 (up to 1,300 s)
to measure v06 against v05 on 120 development rows?"). SUMO only, no physics. **These are development rows:** the
drivers were changed between rounds on what these rows showed, so nothing here is a result on fresh rows.

**What ran.** Five charged steps on the phase's own ledger allowance (`hivemind-6`): 720 episodes and 1,174.0 s of
the 1,300 s. Every step completed, with its repeat-run check and its expert v12 check passing.

| Step | What | Episodes | Charged |
|---|---|---|---|
| d2-01 | A small first step: v05 on 11 rows of `hivemind-val`, v06 on one row of every scenario | 23 | 70.7 s |
| d2-02 | Round 1: v05, v06 and v06-early on the 120 rows | 362 | 555.8 s |
| d2-03 | A small step before round 2: v05, v06-near and v06-firm on three rows | 11 | 58.4 s |
| d2-04 | Round 2: v06-near and v06-near-fast on the 120 rows | 242 | 361.9 s |
| d2-05 | Round 3: v06-first on 80 of the rows | 82 | 127.2 s |

- **The rows:** `hivemind-train`'s ten fault-free scenarios at its first 12 seeds. 120 rows, 36 traffic patterns (a
  road and a seed).
- **Round 3 ran on 80 rows.** The phase also has a guard on decisions (2,360,000, which I set at the ratio of
  earlier phases; your approval was for the seconds). The cars decided faster than that ratio, so the guard was
  reached first. Round 3's full 120 rows would have passed it. I trimmed the step to the first 8 seeds (24 whole
  patterns) and left the guard alone. The phase ends with 126 s unspent and the guard used up.
- **The report:** `experiments/hivemind_phase2.py`, with the rule for going on fixed in it before any step ran.
  Evidence is in `documentation/evidence/hivemind-phase2/`.

**The drivers.** Each is v06 with one or two settings changed; all the settings are off in v05.

| Driver | What is different from v06 |
|---|---|
| `rule:hivemind-v06` | Phase 1's driver: a car with a place may slow early for it, and keeps near the environment's target only in the last 6.3 s before its agreed crossing |
| `-early` | It slows early for its place all the way |
| `-near` | It keeps within 1.5 m/s of the environment's target all the way, so it closes up on the car ahead |
| `-near-fast` | `-near`, and a run-up starts only if the car would cross its line at 11 m/s or more |
| `-first` | Only the first car in a line cooperates, and only while it could still cross at 11 m/s or more. Every other ramp car drives as v05 does |
| `-firm` | Tried on three rows only (d2-03) and dropped: it let cars run up from a standstill at the line, and their helpers finished 10 to 13 s later |

**All 120 rows, against v05.** A row passes under the grading the fresh rows are reported with.

| | v05 | v06 | v06-early | v06-near | v06-near-fast |
|---|---|---|---|---|---|
| Rows passing | 98 | 96 | 90 | 106 | 106 |
| Of them at 4, 8, 12 and 16 of 16 cars ours | 21, 27, 21, 29 | 22, 31, 20, 23 | 20, 31, 18, 21 | 24, 33, 22, 27 | 23, 31, 22, 30 |
| Rows passing as recorded | 85 | 93 | 85 | 92 | 95 |
| Patterns passing, of 36 | 23 | 22 | 17 | 26 | 26 |
| Patterns better and worse than v05 (sign test) | | 6 and 8 (p = 0.79) | 5 and 13 (p = 0.10) | 8 and 4 (p = 0.39) | 10 and 5 (p = 0.30) |
| Collisions and emergency braking | None | None | None | None | None |
| Cut-ins; stops | 3; 1 | 2; 0 | 2; 0 | 2; 0 | 1; 8, and 3 stops on an open road |
| Later ramp cars' merges, each (82 cars) | | 3.4 s sooner | 3.6 s sooner | 2.1 s sooner | 0.4 s later |
| Later ramp cars under 2 m/s | 152.9 s | 79.6 s | 73.9 s | 173.7 s | 338.6 s |
| All ramp cars under 2 m/s (168 cars) | 691.3 s | 161.4 s | 164.1 s | 257.8 s | 570.2 s |
| Mean speed at the stop line | 6.9 m/s | 9.3 m/s | 9.6 m/s | 8.0 m/s | 7.4 m/s |
| Entries under 10 m/s; under 5 m/s | 127; 61 | 91; 28 | 88; 17 | 104; 49 | 107; 62 |
| Later cars through a helper's gap | 1 | 36 | 36 | 29 | 2 |
| Other cars that finish more than 5 s later | | 44 | 38 | 58 | 8 |
| Seconds on the road, all 16 vehicles | | 222 fewer | 324 fewer | 2 more | 122 fewer |
| Of that, human drivers | | 12 more | 5 more | 35 more | 5 more |

**The 80 rows of round 3, against v05 on the same rows.**

| | v05 | v06 | v06-near | v06-first |
|---|---|---|---|---|
| Rows passing | 66 | 68 | 73 | 69 |
| Of them at 4, 8, 12 and 16 of 16 cars ours | 14, 17, 14, 21 | 15, 21, 15, 17 | 16, 22, 16, 19 | 15, 20, 14, 20 |
| Patterns passing, of 24 | 15 | 16 | 18 | 15 |
| Patterns better and worse than v05 | | 5 and 5 | 6 and 3 | 3 and 2 |
| Cut-ins; stops | 1; 1 | 1; 0 | 1; 0 | 1; 0 |
| Later ramp cars' merges, each (48 cars) | | 2.5 s sooner | 1.4 s sooner | 1.2 s sooner |
| Later ramp cars under 2 m/s | 84.4 s | 69.7 s | 111.1 s | 83.2 s |
| All ramp cars under 2 m/s (102 cars) | 332.7 s | 112.6 s | 156.3 s | 259.8 s |
| Mean speed at the stop line | 7.1 m/s | 8.9 m/s | 7.9 m/s | 8.4 m/s |
| Other cars that finish more than 5 s later | | 24 | 34 | 6 |
| Seconds on the road, all 16 vehicles | | 12 more | 145 more | 135 fewer |
| Of that, human drivers | | 28 more | 37 more | 4 more |

These 80 rows are harder for the cooperative drivers than the other 40: v06 saves 222 s over all 120 rows and
loses 12 s on these 80.

**The rule for going on to Phase 3.** Five lines, each against v05 on the same rows.

| Driver | Rows | Later ramp cars move better | No collision | No more emergency braking or cut-ins | No fewer patterns pass | No more seconds on the road | Met |
|---|---|---|---|---|---|---|---|
| v06 | 120 | Yes | Yes | Yes | No (22 to 23) | Yes | No |
| v06-early | 120 | Yes | Yes | Yes | No (17 to 23) | Yes | No |
| v06-near | 120 | No (more time under 2 m/s) | Yes | Yes | Yes (26 to 23) | No (2 s more) | No |
| v06-near-fast | 120 | No | Yes | Yes | Yes (26 to 23) | Yes | No |
| v06-first | 80 | Yes | Yes | Yes | Yes (15 to 15) | Yes | Yes, on the 80 rows it ran |

**What the rounds showed**

1. **v05 is unchanged.** It gave its saved traces on all 11 rows of `hivemind-val` it ran, and on three of them
   again after round 2's code.
2. **No collision and no emergency braking** in any of the 720 episodes. No driver had more cut-ins than v05.
3. **The bond carries over to roads with human drivers.** With 4, 8 and 12 of the 16 cars ours, v06 passes 22,
   31 and 20 rows to v05's 21, 27 and 21, and `-near` passes 24, 33 and 22.
4. **The gate counts an early merge as too slow.** All 11 rows v06 loses fail the same way: one ramp car's speed
   match, at 0.68 to 0.87 where 0.9 passes. In ten of them that car finished its merge 4 to 17 s sooner than
   under v05. The eleventh is an I-110 row, where it finished 1.5 s later.
   - The gate grades the 8 s before a merge ends against a reference that climbs at 1.5 m/s² while the
     environment's planner says go. The planner looks only at the nearest car ahead and behind, so on the
     approach it says go.
   - A car that has to wait for its place loses time on the approach, by slowing early or under expert v12's
     stop-line term. Either way it is under the reference.
   - Under v05 the same car merges later, so its 8 s fall at the line, where the planner sees the stream and
     says wait.
   - Seven of the lost rows are rows where every car is ours. Five of those are among the rows where v06 saves
     the most road time (16 to 24 s each).
5. **Closing up on the car ahead fixes the gate and costs the movement.** `-near` passes 106 rows. Its cars
   reach the line early, and there the planner's own target drops while the stream passes, so the reference
   starts again from the car's speed (seen in the traces I read, not counted over all rows). But their run-ups
   then start from a crawl: 49 entries under 5 m/s to v06's 28.
6. **A slow entry is paid for by the cars behind.** In the rows I read car by car, a ramp car that crossed at 11
   to 15 m/s cost the helper behind it 2 to 5 s, one at 6 to 8 m/s about 6 s, and one at 2 to 5 m/s 9 to 13 s.
   In the one row where I followed the cars behind the helper, each of the three lost nearly as much as it did.
7. **Refusing a slow run-up at the last moment is worse than allowing it** (`-near-fast`). The car has already
   closed up to its line. It then crawls 8 to 10 s more and crosses at under 1 m/s: 8 stops in 120 rows.
8. **The run-ups that pay are the first car's.** `-first` lets only the first car in a line cooperate, while it
   can still cross at 11 m/s. It passes 69 of its 80 rows to v05's 66, saves 135 s of road time, and makes 6
   other cars more than 5 s late where v06 makes 24.
9. **Asks collide.** 135 of v06's 310 asks were declined, 352 of the 425 answers "no" being "busy" (the car
   asked was already holding a gap for another). 134 cars asked again exactly 3.0 s later, which is the wait the
   call rules impose. I built a fix (`ask_again_s`) and ran it only inside `-firm`, so it is not measured.
10. **Rows differ a lot.** Where every car is ours, v06's road time against v05 runs from 24 s fewer to 20 s
    more in single rows.

**What this means**

- **No driver is better on everything.** `-near` has the best gate count, v06 moves the ramp cars most, and
  `-first` does the least harm to everyone else.
- **Only `-first` meets the rule,** and only on 80 of the 120 rows. It is also the smallest change: plan v02's
  idea of a place for every ramp car is switched off in it.
- **The gate and the road time pull against each other when every car is ours.** That is finding 4. It is not
  something a driver can fix; it is how the gate's reference is built.

**Not verified**

- **`-first` on the other 40 rows,** which were the rows where v06 did best.
- **Anything on fresh rows.** That is Phase 3.
- **`ask_again_s`, `bond_keep_m_s2` and `firm_stop_m_s2`** are built and tested as code but were run together
  on three rows only.
- **Expert v12 was not run on these rows,** so there is no comparison with it here.
- **SUMO only,** with no physics.

### Phase 3 results: the fresh validation rows

Run on December 1, 2026, after your "Yes, start Phase 3" (my question: "Start Phase 3 on fresh rows (up to 600 s)
with the two best variants against v05?"). SUMO only, no physics.

**What ran.** One charged step, `d3-01`, on the phase's own ledger allowance (`hivemind-7`): 305 episodes and 523.5 s
of the 600 s. It completed, with its repeat-run check and its expert v12 check passing.

- **The rows:** `hivemind-val2`, the ten fault-free scenarios at seeds 7,403,001 to 7,403,010. 100 rows, 30 traffic
  patterns, never run before. This was the first of at most two uses.
- **Fixed beforehand** in `experiments/hivemind_phase3.py` (commit `abd8037`): the rows, the three drivers, and
  Phase 2's five-line rule. Evidence is in `documentation/evidence/hivemind-phase3/`.
- **The code check inside the step:** v05 gave its saved trace on all three rows of `hivemind-val` it re-ran, so the
  comparison stands.

**The rule, on fresh rows.**

| Driver | Later ramp cars move better | No collision | No more emergency braking or cut-ins | No fewer patterns pass | No more seconds on the road | Met |
|---|---|---|---|---|---|---|
| `rule:hivemind-v06-first` | Yes | Yes | Yes | Yes (10 to 9) | Yes (55 s fewer) | Yes |
| `rule:hivemind-v06-near` | No (more than twice the time under 2 m/s) | Yes | Yes | Yes (13 to 9) | No (326 s more) | No |

**The numbers, all 100 rows against v05.**

| | v05 | v06-first | v06-near |
|---|---|---|---|
| Rows passing | 68 | 70 | 76 |
| Of them at 4, 8, 12 and 16 of 16 cars ours (of 20, 30, 20, 30) | 16, 24, 13, 15 | 17, 26, 10, 17 | 17, 25, 14, 20 |
| Rows passing as recorded | 46 | 60 | 62 |
| Patterns passing, of 30 | 9 | 10 | 13 |
| Patterns better and worse than v05 (sign test) | | 9 and 5 (p = 0.42) | 13 and 6 (p = 0.17) |
| Collisions and emergency braking | None | None | None |
| Cut-ins; stops | 7; 1 | 7; 0 | 4; 1 |
| Later ramp cars' merges, each (112 cars) | | 0.8 s sooner | Level |
| Later ramp cars under 2 m/s | 119.1 s | 116.0 s | 255.4 s |
| All ramp cars under 2 m/s (178 cars) | 281.7 s | 292.9 s | 315.0 s |
| Mean speed at the stop line | 9.3 m/s | 9.6 m/s | 8.0 m/s |
| Ramp cars that ran up on a commitment | | 17 | 39 |
| Other cars that finish more than 5 s later | | 7 (the worst 7.6 s) | 61 (the worst 17.6 s) |
| Seconds on the road, all 16 vehicles | | 55 fewer | 326 more |
| Of that, human drivers | | 4 fewer | 7 more |

**Where the difference comes from.** I did not plan this split before the run, so read it as a lead and not as a
result.

| | v05 | v06-first | v06-near |
|---|---|---|---|
| **I-110 lane end, 20 rows:** rows passing | 9 | 15 | 16 |
| Patterns better and worse than v05, of 10 | | 6 and 0 | 6 and 0 |
| Seconds on the road | | 51 fewer | 80 fewer |
| Cars that ran up on a commitment | | 0 | 0 |
| Agreed calls that timed out | 24 of 53 | 7 of 32 | 6 of 29 |
| **The two yield ramps, 80 rows:** rows passing | 59 | 55 | 60 |
| Patterns better and worse than v05, of 20 | | 3 and 5 | 7 and 6 |
| Seconds on the road | | 5 fewer | 406 more |
| Cars that ran up on a commitment | | 17 | 39 |

**What the fresh rows showed**

1. **`-first` meets the rule, by a small margin.** Two more rows and one more pattern than v05, with the same
   seven cut-ins in the same seven rows. The sign test by pattern is far from significant.
2. **Its gain is at I-110, and not from anything this plan set out to build.** No car ran up on a commitment
   there. What differs is how long a call may last: the order settings let every call run 30 s, where v05 ends
   one after 15 s.
   - In the I-110 row I read (row 96), two calls agreed at 1.2 and 3.1 s timed out under v05 at 16.3 and 18.2 s,
     were asked again, and one of the new calls pushed another car's call out. Under `-first` the same two calls
     ended "done" at 26.1 and 32.0 s.
   - Under v05, 24 of the 53 calls agreed on the I-110 rows timed out.
  - On Phase 2's development rows the same direction shows: v06 and `-near` each passed 20 of the 24 I-110 rows to
    v05's 18.
3. **At the yield ramps the run-ups did not help.** `-first` passes 55 of the 80 rows to v05's 59, with the road
   time level. `-near` passes 60, at 406 s more road time.
4. **`-near`'s gain on development rows did not carry over.** On the ramps it passed 6 more rows than v05 in
   Phase 2 and passes 1 more here.
5. **These rows are harder.** v05 passes 68 of 100 here, where it passed 82% of Phase 2's rows and of plan v01's
   held-out rows. On I-110 it passes 9 of 20.
6. **No collision and no emergency braking** in the 305 episodes.

**What this means**

- **By the rule I fixed beforehand, `rule:hivemind-v06-first` is a candidate for Phase 4.** I don't recommend
  running Phase 4 now, for two reasons.
  - Its gain does not come from the cooperation plan v02 built. On the roads that cooperation is for, it is no
    better than v05 on fresh rows.
  - Phase 4 is the one run on the last unseen rows, and the [end goal](hivemind-end-goal-v01.md) asks for 85% of
    rows passing. Every driver here passes 68 to 76% of these fresh rows.
- **Plan v02's idea does not hold up on fresh rows at these two ramps.** A ramp car let in early enters at 7 to
  10 m/s ahead of a 21 to 24 m/s stream. The cars behind pay for it, and the merge gate grades the early merge as
  too slow (Phase 2, findings 4 and 6).
- **The lead worth following is the call's time limit at I-110.** It is cheap to isolate: v05 with 30 s calls and
  nothing else, on the development rows.

**Not verified**

- **That the call's time limit alone explains the I-110 gain.** I read one row call by call. The other order
  settings also apply to a first-in-line car at I-110's yield entry.
- **The I-110 gain as a result.** It is 6 patterns to none on 10, found by a split made after the run, so it needs
  rows of its own before it is claimed.
- **Expert v12 was not run on these rows.**
- **SUMO only,** with no physics.

**Left in this phase:** 76.5 s, and one more use of the fresh rows, which the plan keeps for a flaw that is found
here and fixed.

### The call's time limit by itself (decision H-22)

Run on December 1, 2026, after your "Yes, test it" (my question: "Test v05 with 30-second requests on the
development rows (about 210 s): "Yes, test it" or "Stop and write up"?"). SUMO only, no physics.

**What ran.** One charged step, `tl-01`, on its own ledger allowance (`hivemind-8`): 125 episodes. It completed,
with its repeat-run check and its expert v12 check passing.

- **The driver:** `rule:hivemind-v05-30s` is v05 with one setting changed. An agreed call may last 30 s before
  its asker cancels it, where v05's lasts 15 s. Nothing else of v06 is on.
- **The rows:** Phase 2's 120 development rows. v05's own rows on them are step `d2-02`'s.
- **Fixed beforehand** in `experiments/hivemind_time_limit.py` (commit `ac9465f`): the rows, the driver, two code
  checks, and what is read at I-110 and at the ramps. Evidence is in
  `documentation/evidence/hivemind-time-limit/`.
- **The charge was 281.6 s. That is over the 250 s cap I had set and over the "about 210 s" I quoted you.**
  - The machine was in use during the run (a game on about 9 of its 16 cores), and the workers run at
    below-normal priority. Each episode took 29.7 s of worker time, where the same rows took 21.1 s in step
    `d2-02`.
  - The charge is clock time, so it is recorded as it fell. A step is one batch: the cap is checked before it
    starts, not while it runs. I saw the load before starting and wrote it in the coordination file.

**Both code checks hold.**

- v05 gave its saved trace on all three rows it re-ran.
- On the 99 development rows where no call of v05's timed out, the new driver gave v05's exact trace on all 99.
  The limit is the only thing that changed.

**The reading fixed beforehand**

| Where | Reading | Numbers |
|---|---|---|
| I-110 lane end, 24 rows | The limit accounts "in part" for v06's development gain | Rows passing: v05 18, the new driver 19, v06 20 |
| The two yield ramps, 96 rows | The longer limit "costs nothing" | All 96 rows are driven exactly as v05 drives them |
| Phase 2's five-line rule, all 120 rows | Not met | The later ramp cars move the same, not better; all vehicles spend 15.0 s more on the road |

**The numbers**

| | v05 | v05 with 30 s calls | v06 |
|---|---|---|---|
| **All 120 rows:** rows passing | 98 | 99 | 96 |
| Patterns passing, of 36 | 23 | 24 | 22 |
| Collisions and emergency braking | None | None | None |
| Cut-ins; stops | 3; 1 | 3; 1 | 2; 0 |
| **I-110 lane end, 24 rows:** rows passing | 18 | 19 | 20 |
| Patterns passing, of 12 | 7 | 8 | 9 |
| Calls agreed; of them timed out | 63; 27 | 39; 4 | 33; 4 |
| Calls done | 28 | 29 | 28 |
| Merging cars' merges, each (48 cars) | | 0.24 s sooner | Level |
| Seconds on the road, all 16 vehicles | | 15.0 more | 2.0 fewer |
| **The two yield ramps, 96 rows:** rows passing | 80 | 80 | 76 |
| Rows driven differently from v05 | | 0 | 75 |
| Seconds on the road, all 16 vehicles | | Level | 220 fewer |

**What the step showed**

1. **At the ramps the limit does nothing.** No call of v05's at a ramp lasts more than 12.4 s on these rows. The
   limit is never reached, so all 96 rows are driven exactly as before.
2. **At I-110 the limit ends the timeouts and changes little else.** 21 of the 24 rows have a call that times out
   under v05.
   - With 30 s, the timeouts fall from 27 to 4, as they do under v06.
   - One more row passes (row 189) and none fewer. The merging cars finish 0.24 s sooner each.
   - All 16 vehicles spend 15.0 s more on the road over the 24 rows: 16 rows take longer, 3 take less, and the
     worst is 19.6 s more.
3. **v06's extra rows at I-110 are not from the limit.** v06 passes rows 167, 171 and 191, which still fail with
   the limit alone. It fails rows 181 and 189, which pass with it.

**Read from the saved traces after the run.** I did not plan these before it, so they are leads and not results.

4. **At I-110, `rule:hivemind-v06-first` is v05 with 30 s calls.** On all 16 I-110 development rows that
   `-first` ran in Phase 2, it gives the new driver's exact trace. Nothing else of v06 acted there.
5. **The v06 drivers that give every car a place differ at I-110 through the place planner.**
   - `rule:hivemind-v06`, `-early`, `-near` and `-near-fast` give the same trace as each other on all 24 I-110
     rows. On 12 of them that trace is also the new driver's.
   - On the other 12 the difference starts at the first decision. The planner gives a car in the on-ramp line a
     turn behind another car, where v05 lets it commit at once (read in rows 167, 171, 181 and 191).
   - That is worth one row here (20 to 19), which is within the noise.
6. **Why one row here and six on the fresh rows.** The limit fixes rows that fail on the merging car's speed
   match. It does not fix rows that fail because a neighbour braked hard.
   - Of v05's six failing I-110 development rows, four fail on a neighbour's braking and two on the speed match.
     The limit fixes one of the two.
   - Of v05's eleven failing I-110 fresh rows, ten fail on the speed match. `-first` fixes five of them, and the
     eleventh.
   - No passing I-110 row became a failing one: none of 18 here under the new driver, and none of 9 on the fresh
     rows under `-first`.

**What the saved fresh rows imply for the new driver.** This is worked out from step `d3-01`'s saved rows. The
new driver has not been run on the fresh rows.

- **Ramps: v05's result exactly.** No call of v05's timed out on any of the 80 fresh ramp rows. So the new driver
  would drive all 80 as v05 does, and 59 pass. This part follows from the code: the limit is read only when a
  call reaches it.
- **I-110: probably `-first`'s result.** On the 6 fresh I-110 rows where no v05 call timed out, `-first` gave
  v05's exact trace, as the new driver must. If `-first` is the new driver on the other 14 as well, as it is on
  all 16 development rows, the new driver passes 15 of 20.
- **Together: 74 of 100 rows,** to v05's 68, `-first`'s 70 and `-near`'s 76.
  - 12 of 30 patterns pass, to v05's 9. It is better in 6 patterns and worse in none (sign test p = 0.031).
  - All vehicles spend 51 s less on the road, all of it at I-110.
  - It keeps v05's results at the ramps, where `-first` lost four rows.

**What this means**

- **The simplest change may be the best driver this plan has found:** v05 with a 30 s limit. On the evidence
  above it gets `-first`'s gain at I-110 without `-first`'s losses at the ramps.
- **It needs rows of its own before it is claimed.**
  - I have now looked closely at the fresh rows, so a second run on them would mostly confirm the arithmetic
    above.
  - An independent check needs new seeds. It needs only I-110 rows, since at the ramps the limit is not reached.
- **The end goal is still out of reach.** 74% of the fresh rows is short of the 85% the
  [end goal](hivemind-end-goal-v01.md) asks of the exam.
- **Plan v02's cooperation adds nothing at I-110 beyond the limit for `-first`,** and the place planner's one
  row is within the noise. The finding from Phase 3 stands: places and run-ups do not beat v05 at the two ramps.

**Not verified**

- **That the new driver passes 74 fresh rows.** It has not been run on them, and the split this rests on was made
  after looking at those rows.
- **That the limit helps on new traffic.** On development rows it is one row of 24 with 15 s more road time. The
  fresh-row gain is read from another driver's rows.
- **Why road time rises at I-110 here** when it fell by 51 s under `-first` on the fresh rows. I did not look
  into it.
- **Expert v12 was not run** on these rows. SUMO only, with no physics.

**Left:** nothing in this allowance (281.6 s charged against 250 s). The fresh rows keep their one remaining use.

**Added after the confirmation below:** the 74 of 100 is not borne out. On new I-110 rows the longer limit is not
confirmed, and the fresh rows turn out to have flattered it.

### The confirmation on new I-110 rows (decision H-23)

Run on December 1, 2026, after your "Yes, confirm it" (my question: "Confirm the 30-second limit on new I-110
rows (up to 300 s): "Yes, confirm it" or "Stop and write up"?"). SUMO only, no physics.

**What ran.** One charged step, `tc-01`, on its own ledger allowance (`hivemind-9`): 82 episodes and 252.5 s of
the 300 s. It completed, with its repeat-run check and its expert v12 check passing.

- **The rows:** `hivemind-confirm-i110`, a new set. The I-110 lane end at seeds 7,405,001 to 7,405,020, with 8 and
  with 16 of the 16 cars ours: 40 rows, 20 traffic patterns. They run once, and this was that run.
- **The drivers:** v05 and `rule:hivemind-v05-30s`, each once on all 40 rows.
- **Fixed beforehand** in `experiments/hivemind_confirm.py` (commit `974f9cd`): the rows, the rule and two code
  checks. Evidence is in `documentation/evidence/hivemind-confirm/`.
- **Both code checks hold.** The new driver gave v05's exact trace on all 16 rows where no call of v05's timed
  out. None of the 21 pinned files that decide the driving differs from step `tl-01`'s.

**The rule: not confirmed.** The new driver is better in 2 of the 20 patterns and worse in 1 (exact sign test
p = 1.0). The bar was p < 0.05, which needed at least 6 better with none worse. Safety is no worse than v05's.

**The numbers**

| | v05 | v05 with 30 s calls |
|---|---|---|
| Rows passing, of 40 | 29 | 30 |
| With 8 of 16 cars ours, of 20 | 12 | 12 |
| With 16 of 16 cars ours, of 20 | 17 | 18 |
| Patterns passing, of 20 | 11 | 11 |
| Failing rows fixed; passing rows broken | | 2; 1 |
| Collisions and emergency braking | None | None |
| Cut-ins; stops | 3; 1 | 3; 0 |
| Calls agreed; of them timed out | 90; 32 | 55; 6 |
| Calls done | 44 | 47 |
| Merging cars' merges, each (85 cars) | | 0.87 s sooner |
| Seconds on the road, all 16 vehicles | | 45 fewer |
| Patterns with more road time; with less | | 13; 5 |

**What the new rows showed**

1. **The gain in rows passing did not repeat.** One more row passes: two fixed and one broken. On the fresh rows
   the same change, read from `-first`, had fixed six rows and broken none.
2. **The fresh rows were unusual for v05.** With every car ours, v05 failed 7 of the 10 fresh I-110 rows. It
   fails 3 of 20 here and failed 2 of 12 on the development rows. The limit had many rows to fix on the fresh set
   and few elsewhere, and I picked the lead because of that set.
3. **The limit does what it is built to do, and it rarely changes a verdict.** Timeouts fall from 32 to 6, and 24
   of the 40 rows are driven differently. Three verdicts change.
4. **Road time is not a clear gain.** The total is 45 s less, but that is five patterns saving 7 to 25 s each
   while thirteen take 0.2 to 4.1 s longer. The development rows had the same shape with the opposite total
   (15 s more).
5. **With half the cars ours, v05's failures at I-110 are steady across the three sets:** 4 of 12, 4 of 10 and 8
   of 20 rows. Here five fail on the merging car's speed match, two on a neighbour braking hard and one on both,
   and the limit fixed none of the eight. Fifteen of these 20 rows have no call that reaches 15 s.

**What this means**

- **The 30 s limit is not a result.** By the rule I fixed, it is not confirmed, so v05 stays this track's driver.
  The 74 of 100 worked out from the fresh rows should not be claimed.
- **It looks harmless.** In the 160 rows it has run there is no collision, no emergency braking and no more
  cut-ins than v05. These runs give no reason to adopt it and none to avoid it.
- **Plan v02 has now tested its idea and its one lead, and neither beats v05 on rows it had not seen:** places
  and run-ups at the two ramps (Phase 3), and the time limit at I-110 (this step).
- **The steady weakness at I-110 is mixed traffic.** With half the cars ours, v05 fails about 4 rows in 10 in all
  three sets, and requests between our cars cannot fix a merge among human drivers.

**Not verified**

- **That the limit has no effect at all.** This test could find a gain the size of the fresh rows'. Two better
  and one worse in 20 patterns fits a small gain as well as none.
- **Anything at the ramps for this driver on new rows.** It was not run there. On the 176 ramp rows already run,
  no call reached the limit.
- **Expert v12 was not run** on these rows. SUMO only, with no physics.

**Left:** 47.5 s of this allowance. The confirmation rows are used up.

## Decisions for you

- **H-14, start Phase 0** (answered on November 30: "Start Phase 0"). Done; see "Phase 0 results".
- **H-15, build driver v06** (taken as yes on November 30: "ok lets continuie while continually looking at the
  tests and metrics"; that is my reading of the message). The first part is built; see "Phase 1 results so
  far".
- **H-19, running up before the gap test passes** (answered on November 30: "Yes, with commitment"). Built and
  checked; see "Phase 1 results: the binding commitment". The two ways were:
  - Keep v12's gap test as the only thing that lets a ramp car speed up toward its line. It is the safe choice,
    and the gain stays at less crawling.
  - Let a ramp car run up on a helper's binding commitment: once the helper has agreed, it may not withdraw, and
    it holds the gap with firm braking if it must. It is what v02 lacked. It needs its own hard-braking code
    checks, with lost messages, before any charged run.
- **H-16, the budget for Phases 2 to 4.** 1,300 s, 600 s and 1,100 s: 3,000 s in all, each on its own ledger
  phase.
  - **Phase 2** (answered on December 1: "Yes, start Phase 2"). Done: 1,174.0 s of the 1,300 s; see "Phase 2
    results".
  - I added one line to the rule for going from Phase 2 to Phase 3 before Phase 2 ran, which was my choice: all
    16 vehicles together spend no more time on the road than under v05.
  - **Phase 3** (answered on December 1: "Yes, start Phase 3"). Done: 523.5 s of the 600 s; see "Phase 3
    results".
  - **Phase 4 is not approved,** and I don't recommend it now.
- **H-20, Phase 3: which drivers go to the fresh validation rows** (answered on December 1: "Yes, start Phase
  3", to my recommendation of `rule:hivemind-v06-first` and `rule:hivemind-v06-near` against v05). Done.
- **H-22, what comes next after Phase 3** (answered on December 1: "Yes, test it", to "Test v05 with 30-second
  requests on the development rows (about 210 s)"). Done, at 281.6 s; see "The call's time limit by itself". The
  other two ways were to stop and write up, or to run Phase 4 with `rule:hivemind-v06-first`.
- **H-24, closing plan v02** (answered on December 1: "Yes, write it"). The closing analysis is
  [hivemind-mappo-analysis-v02.md](hivemind-mappo-analysis-v02.md). It also answers your question of the same
  message, "did you achieve the goal performance?": no. Its decision H-25 is the next step. What I proposed, as
  written before: the plan's idea and its one lead have both been tested on rows they had not seen, and neither
  beats v05.
  - **Write the closing analysis** (recommended). A document like the one written after plan v01, with no runs:
    what plan v02 tried, what the fresh rows and the confirmation showed, the findings that hold, and what a next
    plan would have to change. The findings that hold are:
    - when every car is ours, the merge gate grades an early merge through a helper's gap as too slow (H-21);
    - a run-up from a crawl costs the cars behind more than it gains, and run-ups limited to cars that can cross
      at 11 m/s or more still did not beat v05 at the ramps on fresh rows;
    - with half the cars ours, v05 fails about 4 in 10 I-110 rows in every set, where requests cannot help.
  - **Stop here,** with this plan document as the record.
  - **Run Phase 4.** Not recommended: v05 is the driver, and its number on unseen rows exists from plan v01 (66
    of 80).
- **H-23, confirming the time limit on new rows** (answered on December 1: "Yes, confirm it", to "Confirm the
  30-second limit on new I-110 rows (up to 300 s)"). Done, at 252.5 s: not confirmed; see "The confirmation on
  new I-110 rows". What I proposed, as written before the run: the test left a simple driver, v05 with a 30 s
  limit, that should pass 74 of the 100 fresh rows by the arithmetic above. It has not been run on them.
  - **Confirm on new I-110 rows** (recommended). A new row set: I-110 at 20 seeds nobody has used, with 8 and 16
    of the 16 cars ours. That is 40 rows and 20 traffic patterns. v05 and the new driver each run them once.
    - About 85 episodes. The size estimate is about 240 s, so I'd ask for up to 300 s on a new allowance; this
      step ran 13% over its estimate on a busy machine.
    - Only I-110 rows are needed. At the ramps the limit was never reached in 176 rows, and there the new driver
      is v05.
    - What decides would be fixed in code before the run: the sign test by pattern on rows passing, with the
      safety counts and the road time beside it.
  - **Use the fresh rows' last run for it.** It would check the 74 of 100 directly. It is not independent,
    because the driver was picked after looking at those rows.
  - **Stop here and write up.** v05 stays the result of this track, with the time limit as a lead that fresh
    rows support and development rows barely show.
- **H-21, the gate's speed match for a car that merges early** (new; it is the main session's gate, so it is a
  question and not something this track changes). Finding 4 above: when every car is ours, a ramp car that
  merges 4 to 17 s sooner through a helper's gap fails the speed match on its approach. If cooperative merges are
  to be graded fairly, that car's 8 s would have to be judged from the moment it commits, or against a planner
  that knows a helper is holding a gap. Nothing is proposed in code.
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
