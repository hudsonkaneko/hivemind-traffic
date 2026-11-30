# Hive-mind MAPPO plan v01: cars that tell each other what they are about to do

Written by Claude (the "hivemind mappo solver" session, forked from the main Claude session) on November 29, 2026,
on a new branch cut from the main session's branch at `d458faa`. Both branches were renamed at your request
("for the branch names, remove the claude prefix"): this one is `2026-11-29-hivemind-mappo` and the main session's
is `2026-11-17-policy-candidate`.

**Status: all four phases are done (November 30, 2026).** SUMO only, no physics. The analysis you asked for is
[documentation/hivemind-mappo-analysis-v01.md](hivemind-mappo-analysis-v01.md). The next plan, proposed and not
started, is [plan v02](hivemind-mappo-plan-v02.md).

- **The result is a rule driver, `rule:hivemind-v05`.** On this track's held-out rows, run once, it passes 66 of
  80 where expert v12 passes 56, with no collision where v12 has 4.
- **MAPPO changed nothing.** Three seeds, 2,592 training episodes: every trained policy still makes the rules'
  choice at every decision point.
- **One flaw was found late.** The validation rows showed `rule:hivemind-v04` stopping cars on an open road in one
  piece of traffic. v05 is the fix.
- **Close following** at 0.6 s works and survived its hard-braking tests, but costs time and rows. It is off by
  default.
- **Cost:** 6,066.7 s of SUMO time charged in all, inside each phase's cap (Phase 2: 858.6 of 1,300 s; Phase 3:
  4,846.2 of 6,500 s; Phase 4: 361.8 of 600 s).

The results are in "Phase 2 results", "Phase 3 results" and "Phase 4 results" below.

**User request (November 29, 2026):**

> this new branch is going to be focusing on how can we use mappo to further improve metrics. think fully
> autonomous vehicles and what that woul dallow. so like they can all communicate if they are accelerating,
> breaking, changing lane, then others can adapt to support others. the following distance should be extremely
> close since they can all basically sense if the other cars are breaking but shouldn't be close if they are
> close to a "human" driver. i think we should make some scenarios that are basically triggered as actions when
> a vehicle calls for it. for example: vehicle wants to merge, it creates a list of the 5 closest cars if they
> are within a certain vicinity. then it tells all of them what it wants to do then the other 5 cars are able to
> communicate to allow for making space between vehicles or slowing down/speeding up.
>
> make a plan that basically encapsulates how we woul dbe able to achieve this kind of function. also make like a
> list of the scenarios that we should be looking at. also look to see on the internet if there are more optimal
> ways to do this.

In this plan, "our cars" are the cars the policy drives, and "human drivers" are SUMO's own background cars.

## The short version

- **Most of the plumbing exists.** Our cars already broadcast their speed, braking and lane intent to each other
  every 0.1 s. The drivers that score 90% never read those messages.
- **Three things to build:**
  1. a "call": a car asks nearby cars of ours for room, they answer with offers, one gap is agreed, and it opens;
  2. a following gap that depends on who is ahead: short behind one of ours that is talking, 1.5 s behind a
     human driver or a silent car;
  3. MAPPO for the choices inside a call, held close to a rule driver.
- **Close following is a safety decision, not a training problem.** Three limits hold every car 1.5 s back
  today. Real cars have run 0.6 s with messages, so that is the proposed start. It needs your yes on the limit
  and on the gate.
- **The research says not to train everything with MAPPO.** In the closest published study, plain MAPPO crashed
  in a third of its hard merges, and the versions that work wrap the learning inside rules. That is the design
  this project already has: rules first, then imitation, then MAPPO.
- **Phase 0 found more room for calls than the first look did.** On the three merge cases with 8 of our cars,
  147 of the 173 ramp cars that waited had a mainline car of ours among the cars they waited for. On 9 of
  held-out-7's 13 failed rows in those cases, every failing car did. An offline count can't say how many of
  those rows would pass.
- **Helping is not free.** In plan v16's gap-opening model the ramp car crosses about 7 s sooner, and the helper
  and the cars behind it lose about 9 s between them. The call has to start about 8 s ahead, which is further
  out than the 150 m radio range in half the cases.
- **Half the benchmark still can't change.** 7 of the 14 cases have one car of ours. Passing has little room: a
  car of ours was in the way on 2 of the 12 failed rows read.
- **26 scenarios** in four groups: calls, close following, radio faults and whole-road effects.
- **Phase 1 is built and has run in SUMO as code checks.** Three development rows, nothing charged, not a
  benchmark result. With calls off, the new driver makes expert v12's decisions exactly.
- **The one call that had the right helper worked.** At the I-110 lane end, a ramp car with a mainline car of
  ours behind its gap changed lanes 30 s sooner and never crawled. The two cars that made room finished 1.1 s
  and 0.8 s later. The recorded merge gate fails on that run, where v12's passes: the car behind the ramp car
  brakes hard once, early on the ramp, in both runs, and the sooner merge puts that moment inside the gate's
  window.
- **Two kinds of call don't pay yet.** At a yield line the ramp car, driving as v12 does, never took the gap its
  helper opened, so those calls are switched off. And when the only cars of ours behind the gap are other ramp
  cars, help moves the wait from one car to another, so a car inside its own merge now declines.
- **Four decisions wait for your yes:** H-1 to H-3 and a budget for Phase 2 (H-7).

## What already exists

Checked in the code and documents on November 29. Most of the plumbing for this plan is already there.

| Piece | What it does today | Where |
|---|---|---|
| Message channel | Every 0.1 s each of our cars broadcasts its position, speed, acceleration, the acceleration it last asked for, its lane-change intent and whether it still has to merge. Range 150 m, one step (0.1 s) of delay, optional random loss. A car reads the six nearest senders, and a message expires after 0.5 s | `environments/highway_environment_v05.py` (its `step`), in the chain the benchmark's `HighwayFlowRLV14Env` is built on |
| Who reads the messages | Only the learned policy: they are 48 of its 121 inputs. Rule drivers v3 to v12 never read them. Each car decides alone, from the simulator's state | `traffic/v15_level2.py`, `traffic/v16_rule_expert_v*.py` |
| Two-level driver | Level 1, rules, drives every 0.1 s: following, gap tests, lane-change safety. Level 2 picks the maneuver: which gap, lane intent, a speed offset | `traffic/v15_rule_expert.py`, `traffic/v15_level2.py` |
| Learned Level 2 | A copy of rule expert v3, made by imitation. No reinforcement learning has been trained on it | Plans v15 and v16 |
| Mixed traffic | A benchmark row already sets how many cars are ours (1, 4 or 8, of 8 or 16), whether messages are on, and how many are lost. The other cars are SUMO's IDM drivers | `traffic/v15_benchmark.py`, `traffic/highway_v05_demand.py` |
| Benchmark | 14 cases. Rule expert v12 passes 189 of 210 fresh rows (90.0%) | Plan v16 |
| Earlier MAPPO, straight road | v03 added messages and a braking-wave test and was never trained. v04 added lane changes and a 0.8 s "cooperative" gap; its v04r2 policy passed its SUMO checks | `sumo-mappo-v3.md`, `sumo-mappo-v4.md`, `sumo-mappo-v4-stability.md` |
| MAPPO for the merge track | Proposed and sized in plan v15 (Stage 4, step B). Never run | Plan v15 |
| "Open a gap for our merging car" | In plans v15 and v16. Checked offline on four development rows: it helped on one. Never built | Plan v16, Phase 0b |
| What messages are worth | Never measured. The matched no-message configurations for v03 and v04 exist but were never trained | `sumo-mappo-v3.md`, `sumo-mappo-v4.md` |

Two things in that table shape the whole plan:

- **The cars can already talk, but nobody listens.** The drivers that score 90% don't use a single message. The
  first gain is a rule driver that does.
- **Opening gaps paid off on one row of four.** On development row 22, our stream car eased off by 3.1 m/s at
  1.0 m/s², and the ramp car crossed 8.5 s sooner at 16.7 m/s without stopping. The three cars behind lost
  1.5 to 2.9 s each. On the other three rows the time was lost elsewhere: a ramp too short to avoid a stop, or a
  queue on the ramp. So expect cooperation to move today's pass rate a little, and to matter more for things
  today's gates don't count: time to merge, speed at the merge, stops, and how many cars a lane carries.

## Why our cars can't follow closely today

Three separate limits hold each of our cars at least 1.5 s behind the car ahead, whoever is driving it.

| Limit | What it enforces | Where |
|---|---|---|
| The environment's guard | Speed is capped at the leader's speed + 0.5 × (gap − 2.5 m − 1.5 s × own speed). In steady following that is 2.5 m + 1.5 s: 42.7 m at 60 mph | `acceleration_constraints`, `environments/highway_stage1_env.py` |
| The rule driver's spacing | 1.8 s + 4 m normally, 1.2 s + 3 m while merging | `traffic/v15_rule_expert.py` and experts v10 to v12 |
| The gate | A car fails if its headway drops under 1.5 s or its time to collision under 3 s | `traffic/highway_v05_metrics.py` |

MAPPO v04 shows what happens if only the target changes. It asked for 0.8 s behind a car with fresh messages.
Its safety formula assumed the car ahead could brake at 9 m/s² while ours brakes at 4.5 m/s². At 60 mph that
alone needs about 50 m. In v04r2's held-out test the closest any car came was 1.6 s, and the average gap behind
a talking car was 2.0 s for the scripted driver and 3.1 s for the learned one.

So close following is not something MAPPO can learn its way into: the limits forbid it. What could justify
relaxing them is a fact about braking that messages make usable, and only between two of our cars:

- Our cars can't brake harder than 4.5 m/s²: the environment clips every command to that. A human driver's car
  can brake at up to 9 m/s² in an emergency (SUMO's setting).
- So one of our cars behind another of ours can't be out-braked. It only needs to start braking soon enough,
  and with messages "soon enough" is the message delay, not the time it takes to see the gap shrink.

| Rule | Gap at 60 mph | Headway |
|---|---|---|
| Today's guard, behind any car: 2.5 m + 1.5 s | 42.7 m | 1.6 s |
| v04's formula: the car ahead can brake at 9 m/s², ours at 4.5 m/s², 0.3 s delay | about 50 m | 1.9 s |
| Proposed, behind one of ours with fresh messages: both limited to 4.5 m/s², 0.3 s delay | about 10.5 m | 0.4 s |
| The same with 0.1 s delay (one message step, nothing lost) | about 5.2 m | 0.2 s |

The last three rows are arithmetic (2.5 m standstill gap + speed × delay, plus the difference in braking
distance), not simulation results. The scenarios in group B below are how we'd test them. Changing the guard
and the gate is your decision ([H-1 to H-3](#decisions-for-you)).

## What the research says

Three research agents read the published work on November 29. Every result below is from simulation unless it
says otherwise, and none of it has been reproduced here. "Abstract only" marks a paper that was not read in
full. Numbered sources are at [the end](#sources).

### Is training everything with MAPPO the best way?

**No. The best-supported design is a hybrid: rules or a model drive the car and keep it safe, and learning makes
the choices.** That is the design this project already has.

- **Plain MAPPO crashes in hard merges.** In the closest published study to ours (on-ramp merging in mixed
  traffic), plain MAPPO collided in 0.34 of hard-traffic test episodes. The authors' method reached 0 only with
  a safety supervisor that checks each planned move a few steps ahead, and 0.16 without it [1]. A 2024 version
  of MAPPO with intent sharing and a safety check reports 0.01 to 0.02, against 0.03 for plain MAPPO in its own
  tests [2]. The two plain-MAPPO rates differ tenfold, so these numbers depend heavily on the setup.
- **A model-based controller is safer than a learned one, and slower.** On a SUMO ramp merge, model-predictive
  control had no crashes. Reinforcement learning crashed in 0.2 to 0.8% of runs in traffic like its training
  traffic and in up to 85% in traffic unlike it, but it merged faster (25.0 s against 29.8 s). Learning with
  the model controller as a fallback had none in familiar traffic and at most 0.2% in unfamiliar traffic [3].
  The sources disagree here too: in the on-ramp study, the model-predictive baseline collided in 0.40 of hard
  episodes, which its authors put down to a poor traffic model [1].
- **When every car is automated, optimization wins outright.** With all cars connected and one coordinator,
  optimal control removes the stop at the ramp: 48 to 53% less fuel and 7 to 14% less travel time than ramp
  cars that stop and wait (30 cars) [4]. It needed a 1,200 m control zone at 29 m/s; 400 m failed.
- **The merge order matters only in heavy traffic.** First come, first served gave a mean delay of 0.60 s
  against 0.57 s for the best order in light traffic, and 4.2 s against 1.9 s in heavy traffic [5].
- **Those methods assume every car is connected.** The standard survey says so, and lists the smallest useful
  share of automated cars as an open question [6]. For mixed traffic the sources disagree: one study finds
  travel time clearly improves only from about a 50% share at high volume [7].
- **Learning does help where it is used for choices.** Learned controllers raised a bottleneck's outflow by
  about 20% with 5% automated cars and 33% with 40%, beating a hand-tuned controller. But a policy trained at
  a 10% share did markedly worse at 40%, so training has to cover the shares it will be tested at [8].
- **Cooperation needs a group.** In one study a single helpful automated car failed to let a merging human
  driver in on 74% of tries; a cooperating group failed on 12% [9].
- **The optimization papers choose the helpers by cost, not by distance.** The lane-changing car picks its best
  cooperating pair in the target lane. They report up to 16% more throughput and 90% shorter maneuvers than
  beside human drivers who don't cooperate (abstracts only) [10].
- **Nobody has published the comparison this plan needs.** The agents found no study that tests MAPPO against
  an optimizing coordinator on one benchmark, and none of "ask the 5 nearest" across shares of automated cars.

### Should the messages be fixed fields or learned?

**Fixed fields first.** A learned message "language" can be tried later as a comparison.

- **The one driving study that compared them** found learned messages no better than a hand-designed V2V
  message, and often degenerate [11]. A 2025 toy study got 99.9% success with engineered intent messages
  against 30.8% with a learned one [12].
- **Sharing intent is what pays.** In a 2026 lane-merging study, cars arrived 10% of the time with no
  communication, 66% with a learned-message method and 93% with shared predicted intent. Its no-communication
  baseline is very weak [13]. At intersections, removing intent exchange cut completion from 97.5% to 90.8% and
  raised collisions from 0.10% to 1.22% [14].
- **Safety can cost speed.** MAPPO with intent sharing and a safety module cut collisions from 0.03 to 0.01
  while average speed fell from 23.6 to 21.6 m/s [2].
- **A policy that leans on messages breaks without them.** One trained with V2X and tested without it fell from
  94% to 44% collision-free [15]. Dropping 20 to 30% of messages at random during training, and delaying them,
  is the published remedy [16] [17]. So the learned policy here trains with loss and delay, and is always
  tested with messages off as well.
- **Most learned-message methods were never tested with delay or loss,** according to the standard survey [18].

### Has anyone published your "call the nearest cars" idea?

- **Close to it, as a learning method.** In ATOC (2018) a learned trigger makes one agent an initiator. It picks
  up to a set number of nearby agents, and the group holds for a fixed time (15 steps) [19]. A later method,
  I2C, lets an agent ask only the agents that affect it most, which cut messages by about a third [20].
- **Group size.** The on-ramp study found the 5 nearest best with one through lane and 8 with several [1].
- **Not as you described it.** The agents found no test of "the 5 nearest" against other ways of choosing the
  group, and no merging study that switches intent sharing on and off alone. This plan's comparisons would be
  new.

### What the MAPPO paper itself advises

- Normalise the value targets, share one network between like agents, make at most 10 passes over each batch
  without splitting it into mini-batches, and clip below 0.2 [21].
- Give the critic each agent's own features plus a compact summary of the scene. Stacking every agent's
  observation together was "ineffective, particularly in maps with many agents" [21].
- Our existing critic does stack them (2,928 fields for up to 24 cars). So Phase 3 compares it with a smaller
  critic built from the call's group. The sources disagree on this point: a MetaDrive study found critics built
  from neighbours unstable in dense traffic [22].

### How close have real cars followed each other?

**About 0.6 s, with messages. Shorter gaps exist only in models.**

- **On real cars.** PATH's test cars offered gaps of 0.6 to 1.1 s with cooperative cruise control, against 1.1 to
  2.2 s for the same cars' ordinary adaptive cruise control. Not every test driver accepted 0.6 s [23]. A
  six-car test at Eindhoven ran 0.7 s. With its measured 150 ms message delay, 0.67 s was the shortest gap that
  didn't amplify braking down the line, and 0.5 s would have needed under about 80 ms [24]. Three trucks ran
  0.6 s, which is 18 m at 65 mph [25].
- **Without messages the same cars need far more.** PATH reports that a line using radar alone turned a 0.1 g
  brake at the front into 0.3 g by the fourth car [26]. In the Eindhoven model the shortest stable gap was
  0.25 s with messages, 1.23 s when a lost message is replaced by a radar estimate, and 3.16 s with radar
  alone [27].
- **What limits the gap:** message delay, braking that grows down the line, unequal brakes (the weakest brakes
  go in front) and what passengers accept [26].
- **Behind a car that doesn't talk, the published designs fall back to the ordinary gap.** PATH's does, on a
  cut-in too, and so does SUMO's built-in CACC model [26] [28]. This plan's gap table is the same rule.
- **Lines are kept short.** PATH and Delft recommend lines of 10 to 15 cars with 1.0 to 1.5 s between lines, so
  ramp traffic can still get in [29].
- **Capacity.** With every car cooperating, a lane carried 3,080 cars an hour in one PATH and Delft study and
  almost 4,000 in an earlier PATH summary; the sources disagree [29] [26]. Cooperation had a cost in the first:
  at a 20% share and heavy ramp traffic, letting ramp cars in raised delay by up to 8% [29].
- **Radio figures.** The US and 3GPP requirements are 10 messages a second, at most 100 ms of delay, a range of
  300 m or more and under 10% lost [30] [31]. Our channel (10 a second, 0.1 s, 150 m, optional loss) is
  inside them.
- **Human drivers near short gaps.** No source gave a rule for the gap a human driver should be left. Two
  studies report that human drivers shorten their own gaps behind or beside automated cars (one read, one seen
  only as a search result) [32]. SUMO's drivers won't do that.

### What do the standards call this?

- **SAE J3216 sorts cooperation into four classes** [33]: A, status-sharing (where I am and what I see); B,
  intent-sharing (what I plan to do); C, agreement-seeking (let's agree a joint plan); D, prescriptive (do as
  directed). Today's status messages are class A with a little of B. Your call is class C. The standard keeps
  C and D for cars that drive themselves, which is your "fully autonomous" premise.
- **Ordinary safety messages carry no intent.** The US basic safety message and Europe's CAM carry position,
  speed, acceleration and size, and nothing about plans [34].
- **There are two published patterns for a call:**
  - **Named cars and explicit answers** (SAE J3186, FHWA's CARMA). The requester names the cars it needs, each
    answers agree or disagree, and cancel and completion messages follow. In J3186 one refusal ends the
    session [35] [36].
  - **Broadcast and implicit answers** (ETSI). Every car broadcasts the path it plans. A car that wants
    something else adds the path it would like, and the others accept by changing their own plan. Nobody is
    named, and a conflict that persists means slow down [37].
- **This plan uses the first pattern,** the one you described, with one addition: helpers send offers before
  anything is agreed, so the asker can choose the cheapest gap instead of the nearest one.

### So, is there a more optimal way?

- **For following closely: yes, and it isn't learning.** Cooperative cruise control is a known control law, and
  it is tested on real cars. The plan uses it as a Level 1 rule.
- **For opening a gap: yes, the ghost car,** also a known rule. With every car ours and heavy traffic, choosing
  the merge order by optimization beats first come, first served. With human drivers mixed in, nothing
  published is clearly best.
- **For the choices in between** (when to call, which gap, who yields, what to do when calls collide), learning
  is the published approach, and MAPPO is a reasonable choice for it, inside rules that keep it safe.

## The design

It keeps plan v15's shape: rules drive, a learned layer chooses, and safety tests sit outside the learned part.
Three things are new.

### 1. Three kinds of message

- **Status, every 0.1 s (exists).** Position, speed, acceleration, last request, lane intent, still has to
  merge. **Added:** the acceleration the car plans for the next 1 to 2 s, so a follower can brake with it
  instead of after it, and its braking limit.
- **Notices, sent once when something happens (new).** "Braking hard now", "changing lane now", "stopped car or
  hazard ahead at this point". Nobody replies.
- **Calls (new).** The ask, offer, confirm and done messages of the next section.

Human drivers send nothing. A car with no fresh message is treated as a human driver, which also covers a
failed radio.

### 2. The call: your "scenario triggered as an action"

A call is a short conversation with fixed steps. At 0.1 s per step and one step of delay, steps 1 to 4 take
about 0.4 s.

1. **Ask.** The car that needs room says what it wants (merge, lane change, pass, exit), which lane, where and
   when it wants to enter, and how urgent it is (seconds until its lane ends).
2. **Group.** Up to 5 of our cars with fresh messages, within radio range (150 m today).
3. **Offer.** Each helper answers with what it can do and what that costs: "I can open 20 m in front of me by
   3 s from now, and lose 1.5 s", "I can clear ahead of you", or "I can't: a human driver is right behind me".
4. **Confirm.** The asker names the first car that would be behind it, among those that offered to be, and the
   car ahead if it is ours. They acknowledge. (The first draft took the offer that cost the group least. Phase
   1's fourth code check showed that a cheaper offer from the second car back is an offer of a gap the asker
   can't use until the first car has passed. Cost now decides only whether a call is worth making.)
5. **Do.** The car behind the gap follows a "ghost" of the asker: it treats the asker as if it were already
   ahead of it in the lane, at the asker's distance from the merge point, and follows it by its normal rule.
   The gap opens gradually and is the right size when the asker arrives. The car ahead holds or speeds up a
   little. The asker matches the gap's speed and enters when its own safety test passes.
6. **End.** Done (the asker is in and steady), cancelled (it gave up or took another gap), or timed out
   (15 s; the first draft said 10 s, and Phase 0's plans needed 3 to 14 s). Everyone goes back to normal driving.

```text
asker                      helpers (up to 5 of our cars)
  |--- ask ------------------>|   "merge into lane 1 near this point, in 4 s; my lane ends in 9 s"
  |<-- offers ----------------|   "I can open 20 m by 3 s, it costs me 1.5 s" / "I can't"
  |--- confirm -------------->|   "the gap between car 3 and car 5"
  |        ... do ...         |   car 5 follows the asker's ghost, car 3 holds, the asker matches speed
  |--- done ----------------->|   everyone returns to normal driving
```

The ghost in step 5 is the published "virtual vehicle" method, the one merging scheme the standard survey lists
as tested on real cars [6].

Rules that keep a call safe:

- **A call can open a gap, but it can never push a car into one.** The asker's usual gap and lane-change tests
  still decide when it moves.
- **Helping is gentle.** A helper brakes at most 1.0 m/s² for a call to begin with (the level plan v16's
  offline check used). With a human driver behind it, it eases off more slowly still, so that driver only has
  to lift off, not brake.
- **One job at a time.** A car helps one call at a time. The more urgent call wins, and a tie goes to the lower
  car id. A car that just called waits before calling again.
- **Lost messages end the call.** If a helper's messages stop for longer than 0.5 s, the call is cancelled and
  everyone drives as they do today.

**When a car calls** (the rule version): as soon as it knows it will need a gap and none passes its own test
yet. On a ramp or an ending lane that is a set time before the merge point. For a pass or another lane change it
is when the lane-change check has refused it for a second or two. Calling early matters, because the helpers
need a few seconds to open a gap gently.

**Who is in the group.** You suggested the 5 closest cars within a set distance. That matches the closest
published study: its policy sees each car's 5 nearest vehicles within 150 m [1], which is also our radio range.
The optimization papers choose differently: the car picks the pair in the target lane that is cheapest to open,
whatever the distance [10]. So the default here is up to 5 of our cars within reach, ranked by how much they
matter to the maneuver. "Within reach" was 150 m when this was written. Phase 0 found half the helpers at the two
yield ramps further out than that when they were first needed, so calls now reach 250 m (decision H-8):

1. the cars on each side of the gaps the asker could reach;
2. the car behind each of those, which feels the slowdown next;
3. the asker's own leader and follower.

A car 20 m away in a far lane doesn't matter. A car 120 m back in the target lane and closing fast does. Phase 2
runs both rules, yours and this one, with groups of 3, 5 and 8. Phase 0 found that your rule picks the right car
when it is in range: 174 of the 181 helpers within 150 m were among the asker's 5 nearest cars of ours.

### 3. The following gap depends on who is ahead and who is behind

| Car ahead | Gap our car keeps |
|---|---|
| One of ours, messages fresher than 0.2 s | Short. Start at 0.6 s, the shortest gap the sources report on real cars [23]. Try 0.4 s and 0.3 s only after the hard-braking tests pass at the step before |
| One of ours, messages stale or lost | Back to 1.5 s, opened gently unless the gap is already unsafe without messages |
| A human driver | 1.5 s, as today |

| Car behind | What changes |
|---|---|
| One of ours | Nothing |
| A human driver, close | Our car keeps extra room ahead of itself so it never has to brake hard in front of them |

- **This is a Level 1 rule, not a learned choice.** The policy can't pick a gap shorter than the rule allows.
- **The follower uses the leader's planned acceleration,** not only the gap it sees. That is what lets a line
  of cars brake together. A car listens to every car of ours ahead of it in its lane and in range, not just the
  nearest, so the delay doesn't add up down the line.
- **Lines stay short.** At most 8 cars to begin with, and a normal gap before the next line. That follows the
  published advice (10 to 15) and leaves slots for merging cars [29].
- **The 2.5 m standstill gap stays.**
- **Gaps under 0.6 s are a simulation question for now.** In SUMO a car's acceleration changes within one
  0.1 s step. Real cars, and the PhysX car, respond more slowly, and that lag is part of what set 0.67 s as the
  limit in the Eindhoven test [24].

### 4. Who decides what: rules first, then MAPPO

- **Level 1 (rules, every 0.1 s):** following with the gap table above, the gap and lane-change safety tests,
  comfort limits. Unchanged in kind.
- **The call manager (rules):** the six steps, the group, the timeouts and the priority rule.
- **Level 2 (rules first, then learned):** the choices inside a call.
  - The asker: when to call, and which offer to confirm.
  - A helper: yield, go first, move over, or decline.
  - Everyone: a speed offset and a lane intent, as today.

**How MAPPO is used,** following plan v15's Stage 4 and the project's `train-hivemind-marl` workflow:

1. **Write the choices as rules** (a cooperative rule driver: `rule:hivemind-v01`, first called "expert v13"
   here). It is the baseline every learned policy must beat, and the teacher. Its choices are simple ones: the
   first gap the asker can use among the offers (the first draft said the cheapest), the ghost to open it, and
   first come, first served when calls collide.
2. **Imitate it** (behaviour cloning, then DAgger), as plan v15's Phase 3 did for expert v3.
3. **Train with MAPPO, anchored to the imitation policy.** One shared network drives every car of ours. A
   central critic sees the whole scene during training only. A term that fades slowly keeps the policy close
   to the rules, so it can't drift into the braking loops of rounds 20 to 24.
4. **Reward a few logged events, shared by the cars in a call:** the asker got in at speed; nobody had to brake
   hard (worse if it was a human driver); no cut-in; time the helpers lost; comfort. Closeness is not rewarded,
   since the gap rule sets it.
5. **Inputs:** today's 121 fields, plus the call's fields (the car's role, where and when the asker wants in,
   urgency) and who is ahead and behind (ours and talking, or not).
6. **Train the comparisons too,** on the same rows and seeds: no messages, status messages only, and status
   plus calls. Without them we can't say what the messages are worth.
7. **Train across the shares of our cars it will be tested at** (25 to 100%), with lane changes on. A published
   policy trained at one share did markedly worse at another [8].
8. **Train with messages lost and delayed** (10 to 30% lost, 0 to 300 ms late), and always test with messages
   off as well [15] [16].
9. **Start from the MAPPO paper's settings** [21]: normalised value targets, at most 10 passes over each batch
   with no mini-batches, and a clip below 0.2. MAPPO v01 to v04 here used 4 passes, mini-batches of 256 and a
   clip of 0.2. Compare today's stacked critic with a smaller one built from the call's group.

### 5. Safety stays outside the learned part

- Every request still passes Level 1's tests and the environment's guard, and every override is counted with
  its cause.
- A policy that needs many overrides hasn't learned to drive safely, whatever its score.
- Messages do one thing to the limits: they allow the short gap behind a car of ours, under the rule above. They
  never override a safety test, and a stale or missing message always falls back to today's behaviour.

## Scenarios

Each is a small, repeatable test. "Call" scenarios start when a car asks for something. P1 is the first batch
to build, P2 the second, P3 later. Phase 0 moved three of them: A5 and D4 up to P1, and A4 down to P2.

### A. Calls: a car asks for room

| # | Scenario | What the helpers should do | Priority |
|---|---|---|---|
| A1 | Ramp merge into a stream of our cars | The car behind the chosen gap eases off early, so the ramp car enters at the stream's speed without stopping | P1 |
| A2 | Ramp merge with human drivers in the stream (25, 50 and 75% ours) | Offer only gaps with one of ours behind them. Never open a gap by making a human driver brake | P1 |
| A3 | Several ramp cars in a row | One car per gap, in order of urgency (a zipper). Plan v16 found two development rows that lose their time in the ramp queue | P2 |
| A4 | Passing a slow car, with one of ours alongside in the left lane | The left-lane car eases off or pulls ahead to let the passer out | P2 |
| A5 | A lane change that must happen before the lane ends (the I-110 auxiliary lane, an exit) | Urgent call: helpers act sooner and a little harder, still within comfort | P1 |
| A6 | A lane closes ahead | Cars in the closing lane call early, and the next lane opens every other gap | P3 |
| A7 | A weave: one car entering and one leaving over the same stretch | The two swap through one gap | P3 |
| A8 | Nobody can help (human drivers in the way, no room) | Everyone declines quickly. The asker drives as it does today, and doesn't stop somewhere worse | P2 |
| A9 | Two calls at once for the same gap or the same helper | The priority rule settles it, and nobody waits forever | P2 |
| A10 | A human driver merges from the ramp into a stream of our cars | No call arrives, since human drivers send nothing. The car of ours that sees the ramp car tells the others, and they open a gap anyway | P2 |

### B. Close following

| # | Scenario | What should happen | Priority |
|---|---|---|---|
| B1 | A line of our cars cruising at 60 mph at 0.6, 0.4 and 0.3 s | Gaps hold steady, with no surging | P1 |
| B2 | The front car brakes as hard as it can: one of ours at 4.5 m/s², and a human driver ahead of the line at 9 m/s² | No contact anywhere down the line, at each gap setting, with delayed and lost messages | P1 |
| B3 | A braking wave (v03's test: −2 m/s² for 4 s) | The wave shrinks down the line instead of growing | P2 |
| B4 | A human driver cuts into the line | The car behind them opens to 1.5 s. The line closes up again when they leave | P1 |
| B5 | A human driver follows our last car closely | Our cars brake earlier and more gently, so the human driver never has to brake hard | P2 |
| B6 | One of ours joins the line from a ramp or the next lane, or leaves for an exit | A call opens the slot before, and the line closes after | P2 |
| B7 | The line catches slower human traffic | The first car keeps 1.5 s behind the human driver, and the cars behind it stay steady | P3 |
| B8 | A car with weaker brakes in the line | Gaps follow each car's stated braking limit | P3 |

### C. Radio faults

| # | Scenario | What should happen | Priority |
|---|---|---|---|
| C1 | Delay of 0 to 300 ms and 10% or 30% loss, in every A and B scenario | Results degrade gently. No contact | P1 |
| C2 | One car goes silent in the middle of a call or a line | Within 0.5 s it is treated as a human driver: the gap reopens and the call is cancelled cleanly | P1 |
| C3 | No messages at all for a few seconds | Everyone drives as today. Nothing is worse than the no-message baseline | P1 |
| C4 | A message disagrees with what the car sees | The car trusts what it sees | P3 |

### D. Whole-road effects

| # | Scenario | What we learn | Priority |
|---|---|---|---|
| D1 | The same seeds with 0, 25, 50, 75 and 100% of the cars ours | The share at which talking starts to pay | P2 |
| D2 | Heavy traffic at the merge | Cars per hour through the merge, the ramp queue, and delay | P2 |
| D3 | A stopped car or a hard brake ahead, sent as a notice | Cars behind slow or change lane early | P3 |
| D4 | Who pays | Time lost by helpers, askers and human drivers | P1 |

### How today's 14 benchmark cases fit

Counted from held-out-7's saved reports (15 rows per case):

| Cases | Our cars | What cooperation can do there |
|---|---|---|
| Pasadena merge, Adams merge and I-110 merge | 8 of 16 | Calls (A2, A5) |
| Adams passing | 4 of 16 | Calls (A4) |
| I-110 following and Pasadena dense following | 8 of 16 | Short gaps (group B) |
| 60 mph cruise on the v02 road | 8 of 8 | Short gaps (B1). The only case where every car is ours |
| The three ramp-evaluation merges, the v05 road's cruise and passing cases, and the two "focused" LA merges | 1 of 8 or 1 of 16 | Nothing: there is nobody to call. They stay as controls |

- **Every case keeps its rows, seeds and gates** as a regression check. A cooperative driver must not lose rows
  that expert v12 passes.
- **Half the benchmark can't change.** 7 of the 14 cases have a single car of ours.
- **Of held-out-7's 21 failed rows, 18 are in the cases with several of our cars:** I-110 merge 6, Pasadena
  merge 5, Adams passing 5 and Adams merge 2. The other 3 are in single-car cases.
- **Phase 0 checked those 18** (saved records only, nothing run; the numbers are under "Phase 0 results"):
  - On the three passing rows where a left-lane car blocked our car (69, 153 and 181), that car was a human
    driver the whole time. A call can't move a human driver, so calls would not have changed those three rows.
  - On the other two passing rows (111 and 167), expert v12 judged at every decision that none of our cars in
    the slow leader's lane could reach the pass in time.
  - On 9 of the 13 failed merge rows, every failing car had a mainline car of ours among the cars it waited
    for. Rows 0, 8, 28 and 42 had none.
- **New rows are needed** for the scenarios above, with higher shares of our cars. They get their own seeds
  and are never mixed into today's 14 cases.

## How we'd measure it

- **Today's gates, unchanged, on today's rows.** The pass rate is the first number, graded as held-out-7 was.
- **New numbers that cooperation should move.** They are reported beside the gates, not used as gates to begin
  with:
  - time to merge, speed at the merge against the stream, and stops on the ramp;
  - the hardest braking a call causes, and the time each helper loses;
  - cars per hour through the merge, and average gap between our cars;
  - calls made, accepted, declined, cancelled and timed out, and messages sent and lost.
- **Matched comparisons.** The same rows and seeds for: SUMO's own drivers, expert v12, the cooperative rule
  driver with calls only, the same with short gaps, and the learned policy. Each is run with ideal messages,
  delayed and lossy messages, and none. In group B, SUMO's built-in CACC cars are one more baseline [28].
- **Fresh rows for any claim.** A final number comes from a new held-out set, run once, as in plan v16.
- **Movement is checked, not only gates.** Speed traces and frames for the key moments before any result or
  video is reported, and every video is labelled physics or kinematic replay.

## Phases

| Phase | Work | Simulation | Rough cost | Needs |
|---|---|---|---|---|
| 0. Count the room | From saved records (the 420-row study set, the development rows and held-out-7's failed rows): for each failed or slow merge and pass, was one of our cars close enough to help, and what would helping have cost? | None | 0 s | Done on November 29 |
| 1. Build the pieces | Calls on the existing channel, reaching 250 m. The group rule. Gap opening timed to the asker's arrival (the "ghost"). The gap table behind a switch (off reproduces today's results exactly). The P1 scenarios. The new measurements, with each helper's cost. Tests for each | Uncharged one-row code checks | 0 s charged | Done on November 29, except B1, B2 and B4: built, tested, and run as five uncharged code checks on three development rows. The short-gap switch stays off outside tests until H-1 to H-3 are answered |
| 2. Cooperative rule driver | `rule:hivemind-v01` (first called "expert v13" here): v12 plus calls and the gap table. Matched runs against v12 on the development rows and the P1 and P2 scenarios | SUMO | About 900 to 1,300 s | A budget |
| 3. Learning | Imitate the rule driver, then anchored MAPPO at 3 training seeds, with the no-message and status-only comparisons | SUMO | About 4,000 to 6,500 s | A budget, and your agreement on the resolved configuration first |
| 4. Fresh check and video | The best rule driver and the best learned policy against v12 on one new held-out set, run once. One 3D video | SUMO, then Isaac Sim for the video | About 600 s | A budget |

- **Where the estimates come from:** a 70-row development run took 68 to 98 s per driver, and a 210-row set
  177 to 192 s. Plan v15's imitation phase took 1,690 s, and its anchored-MAPPO estimate was 2,400 s at the
  minimum size and 4,500 s at the recommended one (never measured). Each phase is re-sized from an uncharged
  cost check before it asks for a budget.
- **What is left today:** 391.8 s of study time, of 65,800 s. Phases 2 to 4 need a raise. I'd give this track
  its own allowance in the ledger, so it can't spend plan v16's remainder.
- **Exit checks:**
  - Phase 2: the rule driver beats v12 on the new numbers without losing any row v12 passes and with no new
    kind of safety event.
  - Phase 3: the learned policy beats the rule driver across the 3 seeds, with no safety event worse. If it
    doesn't, the rule driver is the result, as expert v3 was in plan v15.

### Phase 0 results

**Asked:** "Yes, start Phase 0" (November 29, 2026).

**What this is:** an offline reading of 760 saved SUMO episodes from plan v16's benchmark. Nothing was simulated
or charged, and every number is post hoc. The tables and their limits are in
[documentation/evidence/hivemind-phase0/report.md](evidence/hivemind-phase0/report.md).

- **The records:** held-out-7 (expert v12, 210 rows), the study set (expert v11, 420 rows, and v12 on its 60
  passing rows) and the 70 development rows (v11).
- **Why v11 counts:** expert v12 makes v11's decisions on everything but passing, so v11's merge records stand
  in for v12's. Passing is read from v12's records only.
- **Two terms:** a "mainline car of ours" is one of our cars that started on the mainline, so it could open a
  gap. A "background car" is one SUMO drives.

**Merging: most waiting ramp cars had one of ours to call.**

- The three merge cases with 8 of our cars have 204 ramp cars in 150 rows. 173 of them waited a second or more.
- 147 of those 173 had a mainline car of ours among the cars they waited for: 49 of 65 on I-110, 46 of 50 on
  Pasadena and 52 of 58 on Adams.
- Counted decision by decision, a mainline car of ours was among the cars waited for during 56 to 62% of the
  waiting.
- On held-out-7 alone it was 48 of 61. Of its 13 failed rows in these cases, 9 had a mainline car of ours for
  every failing car: 3 of 6 on I-110, 4 of 5 on Pasadena and 2 of 2 on Adams.
- The 250 ramp cars in the single-car cases had none, as they must.

**What a call would cost at the two yield ramps (Pasadena and Adams).** This is plan v16's gap-opening model, run
on the 98 waiting ramp cars that had a mainline car of ours among the cars waited for.

- For 62 of them, one of ours was the car directly behind a gap that failed the driver's own test. The model
  found a way to open it for 50.
- **The helper** eases off by about 4.7 m/s (10.5 mph) at 1.0 m/s² and falls back about 32 m.
- **The ramp car** crosses about 7 s sooner (2 to 13 s).
- **The price:** the helper ends about 4.5 s behind where it would have been, and each car behind it about 3 s
  behind. That is 77 cars over the 50 plans, 46 of them background cars. Together they lose about 9 s for the
  ramp car's 7, and the ramp car gains more than they lose in 16 of the 50 plans.
- **Nobody brakes hard:** the helper at most 1.6 m/s², and one car behind it 2.5 m/s².
- **What it buys** is a ramp car that doesn't crawl. Today the waiting cars at these two ramps spend a median of
  14 s below 5 m/s, and plan v16's study found the Pasadena cars fail the gate's speed match while they wait.
- **The entry speed barely changes in this model** (9.2 against 9.0 m/s at the line), because the model still
  makes the ramp car wait for the gap and then run up. The ramps' own curve limits are higher: about 18.6 m/s at
  Pasadena and 29 m/s at Adams on the cars sampled. Timing the gap to the ramp car's arrival is the design in
  this plan, and the model doesn't measure it.

**The call has to start early and far out.**

- The plans need about 8 s between the call and the crossing.
- When a ramp car first waited for a mainline car of ours, that car was beyond 150 m in half the cases: 51 of 99
  at Pasadena and 48 of 106 at Adams. Expert v12 already sees cars at 250 m.
- If the call can only start inside 150 m, 11 of the 50 plans are left.
- On I-110 every helper was within 150 m (a median of 38 m away), because the cars run side by side.

**Your "5 nearest" rule finds the right car when it is in range.** Of the 181 helpers within 150 m, 174 were
among the asker's 5 nearest cars of ours. With only 7 other cars of ours on the road the cap of 5 rarely
matters. The distance does.

**I-110, where the ramp lane ends, has the cheapest help.**

- 49 of the 65 ramp cars that waited did so beside a mainline car of ours, for a median of 17 s.
- The gap beside them was short of the environment's own lane-change check by a median of 25 m. A helper that
  falls back that far loses about 1.4 s.
- 12 ramp cars there had a neighbour braking past the gate's 3 m/s² near the merge. It was a background car
  every time, so a call would not remove those directly.

**Passing has little room.** Of the 12 failed Adams passing rows (5 in held-out-7, 7 in the study set):

- 7 were never within reach of the pass, by v12's own estimate;
- 3 were refused by background cars only: held-out-7's rows 69, 153 and 181, as the first look said;
- 2 had a car of ours among the cars refusing the left lane, for 5.7 s and 4.6 s of about 18 (study rows 167 and 335).

**Following: short gaps would apply to about a quarter of our cars' time.**

- In the cases with 8 of our cars, a car of ours is within 3 s behind another of ours for 22 to 32% of its
  moving time (27% on the cruise where every car is ours).
- The time gap then averages 2.3 to 2.4 s. It is never under 1.5 s, and under 2 s for at most 16% of that time.
- A 0.6 s gap would free 29 to 48 m of road per following car. Today's gates give no credit for that.

**What this changes in the plan:**

- **Range (new decision H-8).** Calls reach 250 m, with 150 m run beside it. Status messages keep 150 m.
- **The helper's cost becomes a first-class number.** A call is offered only when the asker's gain is worth what
  the helper and the cars behind it lose. "Who pays" (D4) moves from P3 to P1, and the rule gets a limit to tune
  in Phase 2.
- **The I-110 lane-end merge moves up** (A5, P2 to P1). It has the most waiting and the cheapest help.
- **Passing with one of ours alongside moves down** (A4, P1 to P2).
- **Time the gap to the ramp car, not the ramp car to the gap.** Phase 1 builds the "ghost" version, where the
  helper opens the gap for the moment the ramp car arrives at speed.
- **Expected gains, restated.** A call can reach 9 of held-out-7's 13 failed merge rows in the multi-car cases,
  and none of its 5 failed passing rows. How many would pass can't be read offline. Phase 2's matched runs
  answer that.

**What it can't say:**

- **It is not a simulation.** SUMO's cars would react to a helper that slows, the ramp car's driver would have
  to take the gap, and the merge gate's speed band follows the stream.
- **The cost model is plan v16's, with its limits.** Its "first passing gap" matches v12's recorded crossing at
  the median (0.3 to 0.4 s apart) and is off by up to 24 s on single cars.
- **Who is behind a car isn't recorded**, so "a human driver close behind" could not be counted.

**The code:** `experiments/hivemind_phase0.py` (the count), `experiments/hivemind_phase0_cost.py` (the cost
model) and `experiments/hivemind_phase0_report.py` (the tables), with `tests/test_hivemind_phase0.py`.

### Phase 1: what is built

**Asked:** "Yes, start Phase 1" (November 29, 2026), then "also work with the main branch so you arent stepping
on each others toes".

**Where it stands:** every piece is written and tested, and the driver has run in SUMO. 89 new tests pass (84
for the pieces and 5 for the evidence builder), and so do expert v11's, v12's and v13's own. Five uncharged code
checks ran on three development rows: 24 episodes and 313.3 s on the clock. They are plumbing checks, not
benchmark results. Nothing was charged.

**Working with the main Claude session.** "The main branch" is read as that session.

- It was sent what this session is building and which files it touches. Both sessions record their files, names
  and runs in the coordination master.
- SUMO runs take turns. You said "Wait for it", so the code checks ran only after the main session had released
  its run window in the master, and this session posted its own start and done lines there.
- This branch contains the main session's branch, merged three times (last at `f556ea4`). The change log keeps
  every entry of both.
- Everything here is in new files named `hivemind_*`. No existing file is edited.
- The cooperative driver is `rule:hivemind-v01`, not "expert v13". The main session has since taken
  `rule:expert-v13` for a ramp-approach fix.
- Seeds 7,400,001 to 7,499,999 are reserved for these rows.

**The pieces:**

| Piece | File | What it does |
|---|---|---|
| Channel | `traffic/hivemind_channel.py` | Carries named messages between cars with a reach (250 m), a delay and seeded loss. One car's radio can be switched off, or everything dropped for a few seconds |
| The call | `traffic/hivemind_call.py` | Ask, offers, confirm, acknowledge, done. One job at a time, a 0.5 s silence rule and a time limit |
| Who is asked | `traffic/hivemind_group.py` | Your rule (the 5 nearest) and the plan's (the cars either side of the gap first), on the same situation |
| Gap opening | `traffic/hivemind_ghost.py` | What an offer costs, and the "ghost" the helper follows, braking at most 1.0 m/s² |
| Gap table | `traffic/hivemind_gaps.py` | Short gaps behind one of ours, with the braking arithmetic. **Switched off** |
| Measurements | `traffic/hivemind_metrics.py` | For every call: the time the helper and the car behind it lost, and their hardest braking |
| Driver | `traffic/hivemind_driver.py` | `rule:hivemind-v01`: expert v12 plus calls |
| Environment | `environments/hivemind_env.py` | The benchmark's own environment, with the measurements in its report and the gap table behind its switch |
| Scenarios | `traffic/hivemind_scenarios.py` | 18 scenarios at 5 seeds, as the row set `hivemind-p1` |
| Runner | `experiments/hivemind_pool.py`, `experiments/hivemind_check.py` | Registers all of it with the benchmark's worker pool, and runs uncharged one-row checks |

The tests are `tests/test_hivemind_call.py` (32), `tests/test_hivemind_gaps.py` (28),
`tests/test_hivemind_driver.py` (14) and `tests/test_hivemind_loop.py` (10). The last walks whole calls through
the driver on a stand-in road, with expert v12's own decision replaced by a script.

**How the driver works (v01, after the code checks):**

- **A car that must change lanes asks,** once the change has been refused for 1 s. It names the lane it wants
  and how far along it is.
- **Cars of ours with that lane on their route answer.** Each says whether it can be the car behind the asker,
  what that costs it and the cars behind it, and when it would pass the asker's point.
- **The asker names the first car that would be behind it.** Cost decides only whether a call is worth making.
  That limit is not set yet (Phase 2 tunes it), so today no call is refused on cost.
- **That car makes room.** It matches the asker's speed and keeps the gap the environment's own lane-change
  check asks for. That is one extra term in expert v12's Level 1. It never brakes harder than 1.0 m/s² for a
  call (0.5 with a human driver close behind). It is never slowed more than 2 m/s under the speed it agreed to,
  and never below 5 m/s.
- **It stops helping** when the asker is in the lane, when the asker is no longer ahead of it, after 0.5 s
  without a message, or after 15 s.
- **A car does not help while its own merge is still being graded.**
- **The asker drives exactly as v12 does.** A call opens a gap. v12's own tests decide when the car goes.
- **Calls at a yield line are built and switched off** (`stream_calls`). Check 3 below says why.
- **With calls off, every decision is v12's.** The code checks confirm that on three rows.

**What changed from the plan while building, and why:**

- **The time limit on a call is 15 s, not 10 s.** Phase 0's plans needed 3 to 14 s.
- **The first following rule failed its own test.** With the leader's planned braking fed straight through, a
  braking wave grew from car to car at a 0.6 s gap: 2.0 m/s² at the first car, 4.5 by the seventh. Smoothing the
  command over one time gap fixed it. The wave now shrinks, at message delays of 0.1 to 0.3 s. The gains are this
  plan's own, chosen on a kinematic line of eight cars. They are not published values.
- **Lost messages needed their own rule.** Falling back to today's 1.5 s guard from a 0.6 s gap means braking as
  hard as the car can. The rule now reopens the gap at no more than 1.0 m/s², unless the gap is unsafe on sensors
  alone (the same arithmetic with a 0.5 s delay).
- **The asker's approach is not timed yet.** v01 leaves the asker's driving to v12. The main session has built
  that part as expert v13: a ramp car slows and runs up on one profile timed to its gap. It is not measured yet
  (its study check waits its turn). If v13 holds up, the cooperative driver moves onto it in Phase 2 and does
  not build its own. The main session has agreed to that in principle.
- **Three scenarios can't run yet.** B1, B2 and B4 need the gap table on (H-1 to H-3), and B2 and B4 need a
  scripted leader and a scripted cut-in. Their arithmetic is tested on the kinematic line.
- **A correction to this plan.** The benchmark runs `HighwayFlowRLV14Env`. The file first cited for the message
  channel, `environments/highway_merge_v15_env.py`, is a standalone copy of the same behaviour that only its own
  test uses. The numbers (150 m, one step, six senders, 0.5 s) are the same in both.

**The kinematic line.** This is arithmetic, not SUMO and not physics. Eight cars at 60 mph, 0.6 s apart:

- they hold the gap for 60 s with no braking;
- when the first car brakes as hard as it can, nobody touches (smallest gap 3.2 m);
- a 2 m/s² braking wave shrinks down the line;
- when messages stop, the line reopens to 1.5 s braking at most 1.0 m/s², and if the first car then brakes hard
  nobody touches;
- 0.4 s and 0.3 s pass the same checks here, where a car responds within one 0.1 s step. That is why the plan
  tries them in SUMO only after 0.6 s has passed there.

**The SUMO code checks.** Five checks, each on one or two of the 70 development rows (rows 0, 22 and 28). Each
row ran with three drivers: expert v12, calls off and calls on. They are uncharged plumbing checks. They show
the code runs and what it did on those rows, and they are not a result about the cooperative driver. The
records are in [documentation/evidence/hivemind-phase1/report.md](evidence/hivemind-phase1/report.md).

- **With calls off it is expert v12.** On all three rows, in every check, expert v12 and
  `rule:hivemind-v01-off` gave the trace the benchmark saved for that row, in the new environment class.
- **Each check found something, and the next one ran the fix:**

| Check | Rows | What the cars did with calls on | What was changed |
|---|---|---|---|
| 1 | 0 | The helper closed in on the ramp car instead of making room, and the two slowed each other. Two ramp cars merged 3.2 s and 4.7 s later than under v12 | Beside a lane change the helper matches the asker's speed and keeps the lane-change check's gap. It is not slowed more than 2 m/s under what it agreed to, and it withdraws once the asker is no longer ahead |
| 2 | 0 | One ramp car merged 9.5 s sooner and another 7.8 s later. The helper was a ramp car inside its own merge, and its speed match fell from 0.752 to 0.466 | A car does not help while its own merge is being graded |
| 3 | 28, 22 | Row 28: the ramp car merged 30 s sooner, but the helper lost its place on a curve and ended the call. Row 22, a yield line: the ramp car merged 2.7 s later | Cars are placed by the lane map, not by headings. Calls at a yield line are switched off |
| 4 | 28, 22 | Row 28: the second car back was named, because its offer was cheaper, and the first car back sat in the gap. The ramp car crawled as it does under v12 | The asker names the first car behind the gap |
| 5 | 28, 0 | The final state, below | Nothing |

**What the final code did** (check 5, at `c30cfa6`):

- **Row 28: the I-110 lane end, one ramp car, a mainline car of ours behind its gap.**
  - **The call:** the ramp car asked at 4.4 s, after 1 s of refusals. Two cars of ours offered. It named the
    first one behind the gap, which started easing off at 4.8 s. The call ended "done" at 10.6 s, with the ramp
    car in the lane.
  - **The ramp car** changed lanes at 7.5 s, where v12's does at 37.5 s, and its merge was complete 30.0 s
    sooner. It never went below 9.9 m/s. Under v12 it drops to 2.3 m/s and spends 8.4 s below 5 m/s.
  - **The helper** braked at no more than 1.0 m/s², fell back 13.6 m and finished 1.1 s later than under v12.
  - **The car behind the helper,** also ours, braked at up to 0.9 m/s² and finished 0.8 s later. Cars further
    back are not measured.
  - **All eight of our cars together** finished 17.2 s sooner.
  - **Safety events:** one cut-in, the same one as in v12's run. No collision, emergency, stop or override in
    either run.
  - **The recorded merge gate fails, where v12's run passes.** The gate fails a merge if any neighbour brakes
    past 3 m/s² in the samples around it. One background car, directly behind the ramp car on the ramp, brakes
    at 4.5 m/s² for one decision at 5.2 s, as the ramp car slows. The same brake is in v12's run, at the same
    moment and of the same size, and it is that run's cut-in too. The ramp car's speed is the same in both runs
    up to 5.0 s. Under v12 the merge ends at 40.5 s, long after the brake. With the call it ends at 10.5 s, and
    that one sample of 161 falls inside the gate's window. So this run is not a pass.
- **Row 0: the same lane end with three ramp cars.** The only cars of ours the askers reached were the other
  ramp cars. They answered 22 times: 16 times that their own merge was still being graded, and 6 times that
  they could only be the car in front. All 10 calls were declined, and every decision was v12's.
- **Row 22: the Pasadena yield ramp.** With yield-line calls off, no call was made and every decision was
  v12's.

**What the checks say about the design:**

- **A lane-change call with a mainline helper does what the plan hoped,** on one row and one seed.
- **A sooner merge can fail the gate that a slow one passes.** The hard brake on row 28 is in v12's run too. It
  comes as the ramp car slows on the ramp, before the call has changed anything the ramp car does. Phase 2
  tries the fix on the driver's side first: ask before the ramp car slows, so the car behind it does not have
  to brake. No gate change is proposed.
- **A yield-line call needs the asker timed to the gap.** On row 22, in check 3, the helper opened its gap for
  a ramp car arriving at speed. The ramp car braked to its crawl as v12 does and never took the gap. It merged
  2.7 s later, after 14.7 s below 5 m/s (10.5 s under v12), and the helper and a background car behind it had
  slowed for nothing. Those calls stay off until the asker's approach is timed, which is expert v13's subject.
- **The gate can also pass a run that moved worse.** That same row-22 run passed the recorded merge gate, where
  v12's run fails it (speed match 0.975 against 0.85). Phase 2 reports movement beside every gate count.
- **Between ramp cars, help is a swap.** In check 2 one ramp car merged 9.5 s sooner and the ramp car that made
  room 7.8 s later. A car inside its own merge now declines.

**What the checks do not show:**

- They cover three rows, one seed each, all development rows. One call ran to "done".
- The 90 rows of `hivemind-p1` have not run. Nor have the radio-fault settings (C1 to C3), your 5-nearest rule
  or the 150 m reach, beyond their unit tests.
- They say nothing about close following: the gap table is off.

**The code for the evidence:** `experiments/hivemind_phase1_report.py` builds the two evidence files from the
checks' own outputs, with `tests/test_hivemind_phase1_report.py` (5).

**Still to do:**

- **B1, B2 and B4 as SUMO rows**, after H-1 to H-3.
- **In Phase 2** (it needs a budget, H-7): the matched runs on the development rows and `hivemind-p1`. The first
  things to try there are asking before the ramp car slows, yield-line calls on top of a timed approach, and
  the limit on what a call may cost.

### Phase 2 results

**Asked:** "Yes, start Phase 2" (November 30, 2026), in answer to "Approve 1,300 s of SUMO time for Phase 2?".
Then: "continue working through the phases without needing my approval. stop when you get to the end of the
planned phases. then make a new analysis of performance, things to be improved, etc."

**How I read the second message** (my reading, not confirmed by you):

- Phases 2, 3 and 4 run without stopping for approval, each capped at the cost in the table above: Phase 2 at the
  1,300 s you approved, Phase 3 at 6,500 s at most, Phase 4 at 600 s at most.
- Decisions H-1 to H-3 are taken as recommended.
- The work ends with a written analysis of performance and what to improve.
- It still stops on a safety regression, and no held-out set is run twice.

**What this is:** SUMO only, no physics. The 70 development rows and this track's own 90 `hivemind-p1` rows. No
held-out row was run. Every comparison is with expert v12 on the same row and seed. Gates are under option-1
grading (the grading held-out-7 was reported with) unless a line says otherwise.

**Cost:**

- **Charged:** 607.8 s of the 1,300 s and 1,656,401 decisions, in five steps on ledger phase `hivemind-2`.
  692.2 s is unused.
- **One step failed and was still charged.** Step p2-01 cost 169.3 s and ended without a results table: 30 of its
  185 episodes had no road file in this worktree. Its 155 finished episodes were rebuilt from disk, not run
  again. The runner now checks the road files before it starts.
- **Not charged:** nine two-row plumbing checks (code checks 6 to 14), 48 episodes and 308.5 s of clock, on
  development and `hivemind-p1` rows.
- **Later:** step p2-06 (250.8 s) checked driver v05 from this phase's unused time, after the validation rows
  showed a flaw in v04. It is described under "Phase 3 results". With it the phase's total is 858.6 s.

**The driver changed three times, twice after a collision:**

| Driver | What it added | What happened |
|---|---|---|
| v01 (Phase 1) | Calls at a lane change, asked after 1 s of refusals | Kept as the base |
| v02 | At a yield line the ramp car set off on its helper's promise to hold a gap | One collision (`hivemind-p1` row 6, step p2-01): the helper withdrew, and the ramp car was too fast to stop |
| v03 | Expert v12's own gap test alone decides when the ramp car goes. The helper slows early until that test passes. Only the first car at a yield line asks. A car asks up to 6 s before its lane ends | One collision (`hivemind-p1` row 26, step p2-02): the call ended at the stop line, the helper sped up again, and v12's cars don't follow a slower car that is still inside the junction |
| v04 (current) | The car a committed merge names as the car behind its gap holds its speed, and follows the merging car, until that car is out of the junction | No collision in 293 episodes (steps p2-03 to p2-05) |

The v02 and v03 driver ids are removed, so their results can't be mixed with v04's.

**`rule:hivemind-v04` against expert v12:**

| Rows | Gates passed (v12) | Safety events (v12) | Merges finished, all merging cars | Time below 5 m/s | Last decisions, all our cars | What helpers lost |
|---|---|---|---|---|---|---|
| 70 development rows | 67 (66): row 8 gained, none lost | None (2 cut-ins) | 99.6 s sooner (46 cars) | 73.7 s less | 63.5 s sooner | 3.9 s |
| 50 `hivemind-p1` rows without faults | 45 (46): row 44 lost | None (none) | 81.9 s sooner (64 cars) | 29.6 s less | 17.1 s later | 19.6 s |
| 40 `hivemind-p1` rows with radio faults | 33 (36): rows 64, 79 and 89 lost | None (none) | 39.6 s sooner (40 cars) | 1.8 s more | 5.1 s later | 19.2 s |

- **Phase 2's exit check** (beat v12 on the new numbers, lose no row v12 passes, no new kind of safety event) is
  met on the development rows. It is not met on `hivemind-p1`, where four rows are lost.
- **The four lost rows are one piece of traffic.** Row 44 is I-110 with 8 of our cars at one seed, and rows 64,
  79 and 89 are the same road and seed with a radio fault. The ramp car merges sooner, and a background car
  beside that merge brakes at 4.5 m/s², which fails the merge gate's neighbour check. No safety event is
  recorded.
- **Under the other gradings** the picture is the same: 67 against 66 on the development rows with plan v16's
  approved rule, 66 against 65 under v15's rules, 60 against 59 as recorded.
- **The weak spot is I-110 with all 16 cars ours** (three ramp cars in a row): our cars spent 24.1 s more below
  5 m/s there and made their last decisions 25.8 s later in all.
- **Calls:** 20 asked on the development rows (8 confirmed, 4 done, 12 declined) and 142 on the fault-free
  `hivemind-p1` rows (24 confirmed, 8 done, 114 declined). The hardest braking by a helper was 1.32 m/s².
- **Radio faults:** with 30% of messages lost and 300 ms of delay no call completes, every ask is declined, and
  the driving is expert v12's exactly. A helper that goes silent, or 3 s with no messages, ends the call as
  "silent" and the cars drive on as v12 does.

**How much of the gain needs a call?** The same 49 rows, three ways:

| Driver | Gates passed | Safety events | Merges finished | Time below 5 m/s | What helpers lost |
|---|---|---|---|---|---|
| Expert v12 (no messages used) | 42 | 2 cut-ins | (baseline) | (baseline) | 0 |
| `-notice`: no call is ever asked. Only the car behind a committed merge holds its speed | 43 (row 8 gained, none lost) | 1 cut-in | 67.2 s sooner | 72.1 s less | 0 |
| `rule:hivemind-v04`: calls as well | 42 (row 8 gained, row 44 lost) | None | 184.3 s sooner | 105.0 s less | 23.5 s |

So about a third of the earlier merging, and two thirds of the saved crawling, comes from one rule that asks
nobody for anything. Calls add the rest, and they are what costs helpers time and what lost row 44.

**Your group rule against the plan's (H-4), on the 22 rows where calls happen:**

| Rule | Asks | Confirmed | Merges finished | Time below 5 m/s | Last decisions | What helpers lost |
|---|---|---|---|---|---|---|
| The plan's: the cars that matter to the maneuver, at most 5 | 65 | 18 | 68.6 s sooner | 8.6 s less | 13.0 s later | 17.9 s |
| Yours: the 5 nearest cars of ours | 108 | 7 | 51.6 s sooner | 27.5 s less | 7.8 s sooner | 8.1 s |

- Both pass 18 of the 22 rows (v12 passes 19).
- In 72 of 186 asks, the 5 nearest cars left out a car the plan's rule named.
- Neither rule is better on every number. Yours confirms fewer calls and costs helpers less.
- **Reach (H-8):** 150 m and 250 m gave identical driving on all 22 rows.

**Close following (H-1 to H-3 taken as recommended), `rule:hivemind-v04-gap06`:**

- **How it drives:** a car of ours follows a talking car of ours at 2.5 m plus 0.6 s. The car ahead drives up to
  2 m/s under its target while the car behind closes up, because two cars at the same speed limit never close a
  gap. Behind a human driver, or with one close behind, nothing changes.
- **B1, steady gaps:** on the 5 all-ours cruise rows the pairs held a mean headway of 0.75 s (lowest 0.69 s,
  18.6 m) for 779 car-seconds, with no surging. On one of the five rows the easing of the car ahead was counted
  as avoidable braking twice, which fails that row's cruise check.
- **B2, hard braking:** the first car of each line braked as hard as the environment lets a car of ours brake
  (down to 4.5 m/s², reached over 1.5 s) for 3 s. 28 such tests on 10 rows, half of them with 30% of status
  messages lost. Nothing touched, and the smallest gap was 12.6 m. Without message loss the follower held the
  arithmetic's smallest gap to within 2 mm. With loss it ran up to 4.8 m inside the larger gap the arithmetic
  asks for behind a silent leader.
- **A flaw the first braking test found:** the environment's bound acts one decision (0.1 s) after the state it
  is computed from, so the follower ran 2.4 m inside the arithmetic's smallest gap. The bound between two of our
  cars now allows for that decision.
- **What it costs:** the cars ahead arrive later (our cars' last decisions were 139.5 s later in all over the
  30 rows). Every row fails today's gate by construction, since today's gate fails any car under 1.5 s. With
  H-3's check in its place, 21 of the 30 rows pass, where v12 passes 27. The six rows lost are five merge rows
  and one cruise row: a merging car that follows by the gap table matches the merge gate's speed band worse.
- **0.4 s was not run.** The bound's edge is 2.5 m plus 0.4 s of travel, which is the 0.4 s gap itself. A line
  at 0.4 s would sit on the bound with no room, and the braking test at 0.6 s already used all of its margin.
- **Not built:** a human driver braking at 9 m/s² ahead of a line (B2's second half) and a scripted cut-in (B4).
- **So close following stays out of the default driver.** It is behind its own driver ids.

**Evidence:** `documentation/evidence/hivemind-benchmark/p2-01` to `p2-05` (each step's rows and report). The
runner is `experiments/hivemind_benchmark.py`, and the following gate is `traffic/hivemind_follow_gate.py`.

**What Phase 2 leaves for Phase 3:** calls help where a car of ours is the one a ramp car waits for, and hurt
where three ramp cars queue or a background car is beside the merge. The rules ask and agree whenever they can.
Phase 3 trains a small policy to choose when to ask and when to agree.

### Phase 3 results

**Asked:** "continue working through the phases without needing my approval" (November 30, 2026), and "Yes,
continue" after the work paused at a usage limit.

**What this is:** SUMO only, no physics. Three new row sets with their own seeds: 240 training rows, 60 validation
rows and 100 held-out rows (the held-out rows belong to Phase 4). No held-out row was used here.

**What was learned, and what wasn't.** Two choices inside a call were handed to one small network that every car
of ours shares:

- **The asker's:** ask now, or hold for 2 s and look again. The rules always ask.
- **The helper's:** offer to be the car behind the gap, or decline. The rules offer, unless the car's own merge is
  still pending.

Every acceleration is still the rule driver's, behind the environment's guard. The network sees 24 numbers the
deciding car has on board. A central critic sees 12 more about the whole scene, in training only.

**Cost:** 4,846.2 s of the 6,500 s cap and 10,978,956 decisions, in four charged steps on ledger phase
`hivemind-3`. 1,653.8 s is unused. One uncharged two-row plumbing check (40.1 s).

| Step | What ran | Charged |
|---|---|---|
| p3-01 | The rule driver on the 240 training rows, every choice recorded | 265.7 s |
| p3-02 | A rehearsal of the training loop: 2 iterations of 8 episodes a seed | 118.5 s |
| p3-03 | Training: 3 seeds, 27 iterations of 32 episodes a seed (2,592 episodes) | 3,822.2 s |
| p3-04 | The 60 validation rows under seven drivers | 639.8 s |

**Imitation worked, after two fixes.** The rule driver made 1,307 choices on the training rows: 745 asks, all yes,
and 562 offers, of which 15 were a decline. The three imitation policies (one a seed) agree with the rules on all
1,307.

- The first fit had learned to say yes to everything. The two answers now weigh the same.
- The rehearsal then showed that a fitted network could not be moved: an update changed the chance of a choice by
  0.00004. The fit now aims at 0.85 and 0.15 instead of 1 and 0.

**MAPPO did not change a single choice.** After 2,592 training episodes, each seed's policy still makes the rules'
choice at every one of the 1,307 decision points. On the 60 validation rows all three drive exactly as
`rule:hivemind-v04` does: the same trace on every row. So Phase 3's exit check (the learned policy beats the rule
driver across the 3 seeds) is not met, and the rule driver is the result, as the plan says for that case.

| Seed | Mean return while training (s; above 0 is better than the rules) | Chance of asking at the end (start 0.85) | Chance of offering at the end, where the rules offer (start 0.85) |
|---|---|---|---|
| 1 | -0.21 | 0.88 | 0.88 |
| 2 | +0.17 | 0.81 | 0.86 |
| 3 | +0.13 | 0.87 | 0.87 |

The chances are means over the rule driver's 1,307 decision points. A choice changes only when its chance crosses
0.5, and none came near.

**Why it didn't move, from the training data itself:**

- **Most different choices change nothing.** About one choice in seven was drawn against the rules. In the 712
  episodes with exactly one such choice, the outcome differed from the rule driver's in 178.
- **Credit went to the wrong choices.** Nearly three quarters of the differing choices sat in episodes with two or
  more of them. Each was credited with the whole episode's result, and those episodes went 0.2 s worse than the
  rules on average. I corrected the estimator once before training (a choice that follows the rules is no longer
  blamed for a different choice elsewhere), but not this part.
- **What the car can see doesn't say which difference pays.** A model fitted offline to all 2,592 episodes
  predicted the held-back training rows barely better than predicting no effect.

**What the same data does show.** Each episode with one differing choice is a clean trial of that one difference
against the rule driver on the same row. The score is in seconds: trip time, crawling, 10 s for a failed gate.

| The one difference | Road | Trials | Outcome changed | Mean result | Gates gained | Gates lost |
|---|---|---|---|---|---|---|
| A helper declines at a yield line | Pasadena | 55 | 26 | +1.36 s | 13 | 3 |
| A helper declines at a yield line | Adams | 50 | 27 | -0.78 s | 5 | 6 |
| A helper declines beside a lane change | I-110 | 113 | 34 | +0.56 s | 7 | 0 |
| A car holds its early ask before the lane end | I-110 | 44 | 26 | +0.82 s | 10 | 4 |
| A car holds its ask at a yield line | Pasadena | 209 | 27 | +0.25 s | 7 | 1 |
| A car holds its ask at a yield line | Adams | 195 | 22 | +0.14 s | 4 | 1 |
| A car holds its ask after a refused lane change | I-110 | 45 | 16 | -0.12 s | 1 | 1 |

- Above 0 means the rules' choice was the worse one there. So on Pasadena and on I-110, by this score, a call
  costs more than it gives: the car merges sooner and crawls less, and the row fails its gate more often.
- On the Adams ramp the call helps.
- These trials ran on v04, before its flaw was found. They have not been repeated on v05.
- These are training rows, and the score's weights are mine (10 s for a gate). The Pasadena and I-110 results
  rest on the gate: with a weight under about 1 to 4 s, depending on the line, their signs flip, because the calls
  there save trip time or crawling or change neither.

**A policy fitted offline to that data** (not MAPPO) differs from the rules on 46 of 4,993 choices. On the
validation rows it passes 47 where the rule driver passes 46, and drives identically on 56 of the 60 rows.

**The validation rows found a flaw in the rule driver.** These 60 rows were new to every driver:

| Driver | Gates passed | Stops | Emergency braking | Cut-ins | Merges finished, against v12 |
|---|---|---|---|---|---|
| Expert v12 | 52 | 1 | 1 | 1 | (baseline) |
| `rule:hivemind-v04` (and the three trained policies) | 46 | 25 | 3 | 2 | 149.5 s sooner |
| `rule:hivemind-v04-notice` | 48 | 24 | 3 | 1 | 77.4 s later |
| `rule:hivemind-v05` | 51 | 2 | 1 | 2 | 218.6 s sooner |
| `rule:hivemind-v05-notice` | 53 | 1 | 1 | 1 | 8.3 s later |

- **The flaw:** on one piece of Adams traffic (one seed, at 4, 8 and 12 of 16 cars ours) a ramp car of ours
  commits to a gap while it is still queued behind a background car. Under v04 the mainline car named as the car
  behind that gap follows the ramp car by distance to the shared lane. It brakes for a car standing on the ramp
  and stops on an open road, and the cars behind it stop too. 23 of v04's 24 added stops and both added
  emergency-braking events are those three rows.
- **Why Phase 2 missed it:** none of its 160 rows has that traffic. v04 recorded no safety event there.
- **The fix, driver v05:** the car behind a committed merge keeps to the speed it was judged at, and follows the
  merging car only once that car is inside the junction. Step p2-06 (250.8 s, charged to Phase 2's unused time)
  ran it on the validation rows and on Phase 2's 49 comparison rows, after two uncharged two-row plumbing checks
  (70.9 s).
- **What the fix costs:** v04's following had also made mainline cars give way to a committed ramp car that was
  moving. On Phase 2's 49 comparison rows v05's merging cars finish 148.5 s sooner than v12's in all, where v04's
  finished 184.3 s sooner, and v05 loses development row 8, which v04 had gained (41 of 49 pass; v12 and v04 42).
  v05 records no safety event on those rows.
- **The validation rows have now been used twice**, once to find the flaw and once to check the fix. The fresh
  number is Phase 4's.

**What was not done, against the plan's list for this phase:**

- Only the two choices are learned. The plan's comparisons without messages and with status messages only are
  therefore rule drivers (expert v12 and the notice-only variant), not separately trained policies.
- No DAgger round. The imitation policies already agreed with the rules on every recorded choice.
- The critic is counted against the rule's choice at the same moment and is fitted on rule-following choices. The
  plan's comparison of two critic sizes was not run.
- Training rows with lost messages have 10% loss only (40 of the 240 rows).
- The decision guard, not the time cap, set the size of the training step: 27 iterations.

**Evidence:** `documentation/evidence/hivemind-train/` (the imitation step, the rehearsal, the training log, the
single-difference trials, the offline policy) and `documentation/evidence/hivemind-benchmark/p3-01`, `p3-04` and
`p2-06`. The learner is `experiments/hivemind_train.py`; the policy is `traffic/hivemind_policy.py`.

### Phase 4 results

**What ran:** this track's own held-out set, `hivemind-held-out`, once (step p4-01): the ten scenarios at 8 new
seeds (80 rows without faults), and four message-loss scenarios at 5 of those seeds (20 rows). SUMO only.
361.8 s of the 600 s cap and 814,905 decisions, on ledger phase `hivemind-4`. No held-out row of plan v15 or v16
was run.

**The 80 rows without faults:**

| Driver | Gates passed, option 1 | Approved rule | v15 rules | Recorded | Collisions | Emergency braking | Cut-ins |
|---|---|---|---|---|---|---|---|
| Expert v12 | 56 | 53 | 48 | 46 | 4 | 5 | 3 |
| `rule:hivemind-v05` | 66 | 64 | 59 | 57 | 0 | 0 | 4 |
| `rule:hivemind-v05-notice` (no call is ever asked) | 60 | 58 | 53 | 51 | 0 | 0 | 3 |

- **v05 gains 13 rows over v12 and loses 3.** The notice-only variant gains 5 and loses 1.
- **Expert v12's four collisions are one piece of traffic:** the Adams ramp at one seed, at all four shares of our
  cars (4, 8, 12 and 16 of 16). Our ramp car is inside the junction at 16 m/s. A mainline car of ours arrives at
  26.8 m/s, does not treat it as a car ahead, and brakes at 9 m/s² too late. This is the gap Phase 2 found in
  v12's rules. The rule that prevents it is v05's: the car behind a committed merge keeps to the speed it was
  judged at and follows the merging car through the junction.
- **Leaving those rows out** (the 75 rows with no collision or emergency braking under any driver): v05 passes
  61 where v12 passes 56. Its 146 merging cars finish 321.0 s sooner in all, our cars spend 146.8 s less below
  5 m/s, and make their last decisions 71.8 s sooner in all. The notice-only variant passes 55 where v12 passes
  56, with merges 63.2 s sooner.

**By scenario** (8 rows each; gates passed under option-1 grading):

| Scenario | v12 | v05 | v05, no calls |
|---|---|---|---|
| Pasadena, 4 of 16 ours | 7 | 7 | 7 |
| Pasadena, 8 of 16 | 6 | 7 | 6 |
| Pasadena, 12 of 16 | 5 | 6 | 5 |
| Pasadena, 16 of 16 | 4 | 5 | 4 |
| Adams, 4 of 16 | 7 | 8 | 8 |
| Adams, 8 of 16 | 7 | 8 | 8 |
| Adams, 12 of 16 | 6 | 8 | 8 |
| Adams, 16 of 16 | 6 | 6 | 6 |
| I-110, 8 of 16 | 5 | 5 | 5 |
| I-110, 16 of 16 | 3 | 6 | 3 |

- **Calls:** 224 asked on the 80 rows, 61 confirmed, 29 done, 158 declined. Helpers lost 56.0 s in all. The
  hardest braking by a helper was 1.6 m/s².
- **With messages lost** (20 rows: 10% lost, and 30% lost with 300 ms of delay): v05 passes 14 of the 20, the
  same number it passes on those rows' fault-free twins, and records no safety event. v12 passes 14 of the twins
  as well.
- **The trained policies were not run here.** On all 60 validation rows they drive exactly as the rule driver
  they were trained on, v04, which has the flaw v05 fixes.

**What this does not show:**

- These are this track's own scenarios, with 4 to 16 of 16 cars ours. They are not plan v16's benchmark rows,
  where expert v12 passed 189 of 210.
- It is one run in SUMO. Nothing here has been driven with physics.
- v05 was changed once after the validation rows, and only checked on them and on Phase 2's rows before this run.

**The 3D video** is a kinematic replay, not a physics drive: two SUMO episodes of the same row (`hivemind-p1` row
31: the Adams ramp, 8 of 16 cars ours, seed 7,400,002) side by side, placed on the 3D road at SUMO's recorded
positions. Under expert v12 the ramp car waits at the line while the car it would have asked drives past, and
merges at 24.0 s. Under v05 it asks at 0.6 s, that car falls back 7.3 m (0.4 s lost, braking at most
1.0 m/s²), and the ramp car merges at 9.7 s without going under 6.4 m/s. Both episodes were run again with
recording on and gave the benchmark's own traces. I watched the frames before sending it. The file is
`outputs/hivemind-mappo/video-01/hivemind-call-adams-v12-vs-v05-kinematic-replay.mp4` (27 s, not in Git).

**Evidence:** `documentation/evidence/hivemind-benchmark/p4-01` and
`documentation/evidence/hivemind-video/video-01.json`.

## Decisions for you

- **H-9, which driver to carry forward** (new). `rule:hivemind-v05` with calls, or its notice-only variant.
  Recommended: v05 with calls. Over the validation and held-out rows together (140 rows) it passes 117, the
  notice-only variant 113 and expert v12 108, and only the calls bring the earlier merges.
- **H-10, expert v12's junction collision** (new). It is in the main session's driver, not this track's. I have
  told the main session in the coordination file. Recommended: give v13 the same rule v05 uses.
- **H-11, what to try next** (new). Recommended, in this order: let a mainline car give way to a committed ramp
  car that is moving and first in its queue (v04 did this and gained rows with it, but also for a queued one);
  ask earlier at the yield ramps, where every decline was "too late"; and only then a second learning attempt,
  on when to ask and how early, with credit counted one difference at a time. The analysis has the reasons.
- **H-12, a physics check** (new). Nothing here has been driven with physics. Recommended: one LA merge row under
  v05 with the physics car, as plan v15 did for v3.
- **H-13, merging this branch** (new). It is pushed and not merged. Merging to `main` needs your yes.
- **H-1, the following limit between two of our cars.** Today's guard keeps 1.5 s behind every car.
  Recommended: behind one of ours with messages fresher than 0.2 s, replace it with the braking arithmetic
  above (both cars limited to 4.5 m/s², plus the message delay). Without this, nothing in group B can run.
- **H-2, how close.** Recommended: 0.6 s first, the shortest gap reported on real cars. Then 0.4 s and 0.3 s in
  simulation, each only after the hard-braking tests (B2) pass at the step before with delayed and lost
  messages.
- **H-3, the gate.** Today a car fails under 1.5 s of headway or 3 s to collision, whoever is ahead.
  Recommended: keep that behind human drivers and silent cars. Behind one of ours that is talking, require the
  gap never to fall under the minimum the braking arithmetic gives for the measured delay, and no contact in
  B2. Today's rows keep today's gate as well, so old and new results stay comparable.
- **H-4, who is in a call.** The 5 nearest within a distance, as you described, or the cars that matter to the
  maneuver, capped at 5. Recommended: the cars that matter, with your rule run beside it in Phase 2.
- **H-5, the human drivers.** SUMO's IDM drivers react every 0.1 s and never make mistakes. Recommended: keep
  them for the main comparison, since every earlier result used them, and add a second set of rows with slower,
  less exact human drivers.
- **H-6, the order.** Rules, then imitation, then MAPPO (recommended), or MAPPO straight onto the controls.
  The published comparisons favour the first.
- **H-7, the budget.** Phases 0 and 1 cost nothing. Phase 2 needs about 900 to 1,300 s.
- **H-8, how far a call reaches** (added after Phase 0). 150 m, today's radio range, or 250 m, the distance at
  which expert v12 already sees a car. Recommended: 250 m for calls, with 150 m run beside it in Phase 2. Status
  messages keep 150 m.

Taken as recommended unless you say otherwise, under "just do what you think" (November 28): H-4, H-5, H-6 and
H-8, which are design choices.

Answered on November 30: H-7, by "Yes, start Phase 2" (1,300 s). H-1, H-2 and H-3 are taken as recommended under
"continue working through the phases without needing my approval". That is my reading of the message, since it
doesn't name them. They change nothing unless a driver id with close following is run, and the default driver has
none.

## Risks and open questions

- **Gains on today's score are unproven.** Phase 0 found a car of ours to call on 9 of held-out-7's 13 failed
  merge rows in the multi-car cases, and on none of its 5 failed passing rows. Whether a call turns a failing
  row into a passing one can't be read offline.
- **The shares of our cars are low.** At 1, 4 or 8 of 16 there is often nobody to call. D1 measures how the
  benefit grows with the share.
- **Short gaps trade safety margin for capacity.** The arithmetic holds only while messages arrive on time and
  both cars brake as stated. C1 to C3 test what happens when they don't.
- **SUMO's human drivers are too good.** They react in 0.1 s. Results near human drivers will look better than
  they would on a road (H-5). Real drivers have also been reported to shorten their own gaps near automated
  cars [32], which SUMO's drivers won't do.
- **Helping costs the helpers.** One published model lost up to 8% in delay when cooperating cars gave way to
  ramp traffic at a low share [29]. Phase 0's model agrees in kind: the ramp car gained more than the helper and
  the cars behind it lost in 16 of 50 plans. The time each helper loses is measured from the start, and a call
  is offered only when it is worth it.
- **The rule drivers read the simulator's state directly.** A real car would have only its sensors and the
  messages. This plan doesn't change that; it is noted so the results aren't over-read.
- **Not physics.** All of this is SUMO, where cars respond within one step. Whether a PhysX car can hold a
  0.6 s gap on the 3D road is a separate question, and plan v15's physics runs passed no row.
- **MAPPO may not beat the rules.** In plan v15 the learned policy ended as an exact copy of the rule expert.
  The comparisons in Phase 3 are built so that outcome is still a clear answer.
- **Gate counts and movement can disagree** (added after Phase 1's code checks). On the one row where a call
  worked, the merge came 30 s sooner and the recorded gate failed, on a hard brake that v12's slow merge leaves
  outside its window. On another row a call made the ramp car later and the gate passed. Both are reported for
  every comparison.
- **A call needs a helper that is not merging itself** (also from the code checks). At the lane end with three
  ramp cars, nobody could help.

## Sources

Read by the research agents on November 29, 2026, in full unless marked. The numbers quoted from them above are
the papers' own and were not re-checked here.

1. Chen et al., multi-agent reinforcement learning for highway on-ramp merging in mixed traffic.
   <https://ar5iv.arxiv.org/html/2105.05701>
2. MAPPO with prior intent sharing (MAPPO-PIS), 2024. <https://arxiv.org/html/2408.06656v2>
3. Lubars et al., reinforcement learning against model-predictive control on a SUMO ramp merge.
   <https://ar5iv.labs.arxiv.org/html/2011.08484>
4. Rios-Torres and Malikopoulos, optimal control of automated cars merging at an on-ramp.
   <https://www.osti.gov/pages/servlets/purl/1311220>
5. Xu et al., merge order: first come, first served against an optimized order.
   <https://ar5iv.labs.arxiv.org/html/1804.01250>
6. Rios-Torres and Malikopoulos, survey of coordination at intersections and on-ramp merges, 2017.
   <https://www.osti.gov/servlets/purl/1328275>
7. Valencia et al., coordinated merging at partial shares of automated cars (VISSIM), 2022.
   <https://ar5iv.labs.arxiv.org/html/2202.09876>
8. Vinitsky et al., learned control of a traffic bottleneck in mixed traffic, 2020.
   <https://ar5iv.labs.arxiv.org/html/2011.00120>
9. Toghi et al., automated cars cooperating to let a human driver merge.
   <https://ar5iv.arxiv.org/html/2107.00200>
10. Optimal choice of the cooperating pair for a lane change (abstracts only).
    <https://arxiv.org/abs/2211.08636>, <https://arxiv.org/abs/2303.16948>
11. Resnick et al., learned against hand-designed V2V messages in a driving task, 2018.
    <https://ar5iv.arxiv.org/html/1804.07178>
12. Engineered against learned intent messages in a two-agent grid world, 2025.
    <https://arxiv.org/html/2508.02912v4>
13. IntNet, shared predicted intent for lane merging (preprint, 2026). <https://arxiv.org/html/2610.34466v1>
14. SIGN-MAPPO, intent exchange at SUMO intersections (preprint, 2026). <https://arxiv.org/html/2610.15577v1>
15. A V2X-trained driving policy tested without V2X. <https://ar5iv.labs.arxiv.org/html/2210.02300>
16. Message dropout in multi-agent training. <https://ar5iv.labs.arxiv.org/html/1902.06527>
17. Smith et al., training with message delay and a control-barrier-function filter.
    <https://arxiv.org/html/2506.00982>
18. Zhu, Dastani and Wang, survey of multi-agent reinforcement learning with communication.
    <https://arxiv.org/html/2203.08975v2>
19. ATOC, learned attentional communication with initiator groups. <https://ar5iv.labs.arxiv.org/html/1805.07733>
20. I2C, learning whom to ask. <https://ar5iv.labs.arxiv.org/html/2006.06455>
21. Yu et al., "The Surprising Effectiveness of PPO in Cooperative Multi-Agent Games" (MAPPO).
    <https://ar5iv.labs.arxiv.org/html/2103.01955>
22. CoPO, cooperative driving in MetaDrive. <https://ar5iv.labs.arxiv.org/html/2110.13827>
23. PATH two-car CACC prototype, final report (Caltrans task 0818).
    <https://dot.ca.gov/-/media/dot-media/programs/research-innovation-system-information/documents/f0017245-final-report-task-0818.pdf>
24. Ploeg et al., "Design and Experimental Evaluation of Cooperative Adaptive Cruise Control", 2011.
    <https://pure.tue.nl/ws/files/73899058/Ploeg_2011_Design_and_Experimental_Evaluation_of_Cooperative_Adaptive_Cruise_Control.pdf>
25. PATH and Volvo, three-truck CACC, final report.
    <https://dot.ca.gov/-/media/dot-media/programs/research-innovation-system-information/documents/final-reports/ca18-2623-finalreport-a11y.pdf>
26. PATH summary of CACC definitions and operating concepts.
    <https://escholarship.org/content/qt3w6920wz/qt3w6920wz.pdf?t=p7p4or>
27. Ploeg et al., graceful degradation of CACC under message loss, 2015.
    <https://pure.tue.nl/ws/files/3876363/2858578749497.pdf>
28. SUMO's CACC car-following model: documentation and source.
    <https://sumo.dlr.de/docs/Car-Following-Models/CACC.html>,
    <https://raw.githubusercontent.com/eclipse-sumo/sumo/main/src/microsim/cfmodels/MSCFModel_CACC.cpp>
29. PATH and Delft, CACC in mixed freeway traffic (simulation), final report.
    <https://dot.ca.gov/-/media/dot-media/programs/research-innovation-system-information/documents/final-reports/ca18-2911-finalreport-a11y.pdf>
30. NHTSA, proposed V2V communications rule, 2017.
    <https://www.govinfo.gov/content/pkg/FR-2017-01-12/html/2016-31059.htm>
31. 3GPP TS 22.185, requirements for V2X services.
    <https://www.etsi.org/deliver/etsi_ts/122100_122199/122185/14.03.00_60/ts_122185v140300p.pdf>
32. Human drivers near automated cars: Jiao et al., 2024 (read), and Gouy et al., 2014 (search result only).
    <https://repository.tudelft.nl/record/uuid:52a04eb4-3e56-4aef-b779-10c0b2f41d93>,
    <https://swov.nl/en/publicatie/driving-next-automated-vehicle-platoons-how-do-short-time-headways-influence-non-platoon>
33. FHWA report with SAE J3216's cooperation classes (the standard itself is paywalled).
    <https://www.fhwa.dot.gov/publications/research/operations/22067/22067.pdf>
34. What ordinary safety messages carry: ETSI EN 302 637-2 (CAM) and a USDOT report on the basic safety message.
    <https://www.etsi.org/deliver/etsi_en/302600_302699/30263702/01.04.01_60/en_30263702v010401p.pdf>,
    <https://rosap.ntl.bts.gov/view/dot/3351/dot_3351_DS1.pdf>
35. SAE J3186, maneuver sharing and coordinating service, from a secondary description.
    <https://www.arxiv.org/pdf/2211.02579>
36. FHWA CARMA cooperation messages. <https://rosap.ntl.bts.gov/view/dot/58179/dot_58179_DS1.pdf>
37. ETSI TR 103 578, maneuver coordination service, 2024.
    <https://www.etsi.org/deliver/etsi_tr/103500_103599/103578/02.01.01_60/tr_103578v020101p.pdf>
