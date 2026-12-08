# Ramp driver v15-ramp: the ramp's order, a kept gap, and giving way at speed (v01)

December 7, 2026. Branch `2026-12-03-isaac-live-test`. Everything here is a SUMO run (kinematic, not physics) on the
LA model's Adams on-ramp: the live scene with 2,000 cars, 24 of them ours, and the merge drive's staged scenes. No
benchmark row was run, no gate, grade or environment rule changed, nothing was trained, and no person has driven.
The physics scene is unchanged. All runs are development runs outside the study ledger.

## What the user asked

> ok let's go again. analyze what the issue is, find papers, then implement

It followed `documentation/ramp-zipper-driver-v01.md` (driver v14-ramp), whose own list of what was not solved
began with the live seeds where our ramp cars still slowed to a crawl.

## In short

- **What starts the queues was found.** In the live scene the lane the ramp joins jams on some seeds while the
  two lanes beside it run at 45 to 53 mph. Every queue found there begins the same way: a main-road car of
  *ours*, giving way to a ramp car of ours, reaches the merge point at 15 to 26 mph (12 of 12 on the first 16
  new seeds). The rule it gave way by is slowest at the point itself, and one main-road car was asked by ramp
  car after ramp car.
- **The papers' answer is the opposite of both**: the car behind arrives at the merge at the speed of the car
  it follows, and the two roads take turns.
- **Built: `rule:hivemind-v15-ramp`**, now the live SUMO scene's driver. It keeps the ramp's own order, keeps
  the gap it chose, has a main-road car give way to one ramp car at a time, and has that car slow early and be
  back at the ramp car's speed at the point.
- **Measured on 16 seeds no setting was chosen on (25 to 40), v14-ramp to v15-ramp:** our hard-braking steps
  168 to 65; ramp passes that fall under 11 mph 25 to 14 (of 202 and 212); time ramp cars lose 1,016 to 883 s;
  the delay of every car through the merge area 6,496 to 5,981 s (8% less); queue starts 9 to 3. No collision.
- **Not solved:** the jams themselves. The joined lane is under 30 mph on 6 of those 16 seeds with either
  driver. Our cars in that lane cannot move over (the environment's lane-change rule allowed it at 2 of 8,404
  decisions), and with 1,500 cars instead of 2,000 the lane still jammed on 2 of 16 seeds (measured before the
  last two changes).
- v14-ramp's own numbers were flattering: it was tuned on seeds 1 to 8, where 3 of 78 passes fell under 11 mph;
  on new seeds about one in eight does.

## 1. What the issue is

Measured on the live scene as v14-ramp drives it: eight seeds of 180 s, every decision of every car of ours on the
ramp and its junction lane written out with the terms of its request, its plan and the car ahead
(`outputs/live-loop/merge-why/v14-s1..8`, 71 whole ramp passes after the first 30 s), then 16 further seeds
(9 to 24) that no setting had been chosen on.

### 1.1 Where the time goes

Against driving the ramp freely the 71 passes lose 261 s in all: median 2.5 s, worst 16.5 s. A car starts the
ramp at 45 mph, is at 36 mph 70 m before its end, and is slowest (median 32 mph) before the conflict point.

**The environment's guard is not the cause.** Summing the speed each braking request took off, by what set the
request: the guard 12 mph in all. The driver's own merge plan took off about 490 mph, and the following rule
behind another ramp car of ours about 330 mph more (those cars brake because the ramp car ahead of them braked
for its plan).

### 1.2 The plan changes the gap it aims for (a symptom more than a cause)

A ramp car plans, every 0.1 s, the gap in the right lane it will merge into (a "slot": the car it will follow
and the car that will follow it) and a speed profile that reaches it. The slot changes a median 2 times and up
to 38 times on one pass, and the passes with many changes are the slow ones:

| Slot changes on the pass | Passes | Lowest speed, median | Time on the ramp, median |
|---|---|---|---|
| none | 28 | 39 mph | 12.2 s |
| 1 to 3 | 16 | 36 mph | 13.2 s |
| 4 to 8 | 10 | 31 mph | 14.6 s |
| 9 or more | 17 | 16 mph | 20.1 s |

Why the slot changes (427 changes on seeds 1, 2, 7 and 8, each classified by a wrapper around the planner):

| Why | Changes |
|---|---|
| The kept slot was still possible; another cost a little less (the margin for keeping a slot is 0.25 m/s²) | 142 |
| The kept pair of cars was no longer a slot: a car came between them | 106 |
| The kept slot had no possible plan any more | 96 |
| The pair's front or rear car changed | 57 |
| The pair's two cars swapped order | 26 |

This table is a correlation, and the first reading of it (the changes cause the slowness) did not hold up.
Holding the slot harder, up to never giving it up while it can be driven, cut the changes and did not speed the
cars (section 5). A pass that is in a jam is long, and a long pass has many changes.

### 1.3 The plan did not know the ramp is one lane (a real fault)

A ramp car's list of the cars it merges among included the ramp cars behind it and ahead of it as if they were
on the main road. On 240 of 3,803 decisions behind another planning ramp car, the plan was to arrive before the
car in front of it; on 118 more, to merge *behind* a car that was behind it on the ramp (seed 1 at 10.8 s:
`agent_19` slowed for `agent_18`, 43 m behind it in the same lane). Each of these ends against the environment's
following rule or in a change of slot.

### 1.4 Most of the braking is forced by what the plan must respect, not chosen for being cheap

Of the 542 mph of speed the plan's braking took off on seeds 1, 2, 7 and 8:

- 87% was with no car within 2 s ahead of the ramp car in its own lane;
- 62% was while the car it meant to follow was still *behind* it by place (it was letting a faster main-road car
  go first);
- 55% was for plans that arrive 3 s or more later than driving freely would;
- 31% was for the open slot behind the last car it could see.

One example (seed 2, `agent_10`): at the top of the ramp it braked from 22 to 16 mph to arrive 21.8 s later,
behind every car it could see, then changed to a slot 9.7 s out and accelerated at 1.5 m/s².

Changing the cost so that waiting is dearer or accelerating cheaper moved the totals within the spread between
seeds (section 5), and the speed taken off by plan braking alone stayed between about 340 and 440 mph for every
variant (418 for v14). What forces it is the set of limits a plan must meet: the room the zipper order needs
behind each car, the time windows, and a 45 mph ramp joining a stream that is often faster.

### 1.5 SUMO's hard braking is mostly not at the merge

The live check counts steps at 4.5 m/s² or harder by SUMO's cars (582 on seeds 1 to 8). By place: 112 steps in
the first metres of the corridor's lanes (cars entering it), 174 in three events 350 to 400 m before the lane's
end, 191 in the other main lanes, and about 20 in the right lane's last 150 m, 15 of them behind a ramp car of
ours less than 15 m ahead. That total is a poor measure of the merge and is not used below.

### 1.6 The lane the ramp joins jams, beside lanes that do not

Mean speed in the last 160 m before the merge, 150 s per seed, v14-ramp, the 16 new seeds:

| | Right lane (the ramp joins it) | Next lane | Left lane |
|---|---|---|---|
| Mean of 16 seeds | 34.9 mph | 49.0 mph | 51.1 mph |
| Lowest seed | 16.6 mph | 44.9 mph | 47.8 mph |
| Seeds under 30 mph | 5 (11, 13, 15, 19, 22) | 0 | 0 |
| Seeds under 40 mph | 10 | 0 | 0 |

(By the live check's own measure of that lane, used in the tables of section 4, seed 20 is at 29.3 mph and
six seeds are under 30.) Once the right lane's queue forms it stays: on seed 22 from about 110 s the lane runs at 7 to 9 mph, on seed 11
from about 50 s at 10 to 17 mph, on seed 15 from about 70 s at 12 to 21 mph, with the left lane at 45 to 54 mph
throughout. In the standing queue (seed 22, 130 to 140 s) the main-road cars stand 10 m apart at 6 to 8 mph and
the ramp cars cross the conflict point at 8 to 20 mph, one car through every 2.3 s or so: an ordinary queue
discharging, not a planning fault.

Counted over the same runs: about 1,540 cars an hour appear in the right lane before the merge and about 240 an
hour come down the ramp (every ramp car is ours); about 1,400 an hour leave in the lane after the merge. The
other two lanes carry about 1,500 and 1,420 an hour at 50 mph.

Our main-road cars in that lane (seeds 1, 2, 7, 8, last 250 m) lose speed to the following rule behind SUMO cars
(the environment's bound 712 mph, the driver's own following 513 mph), behind cars of ours (447 and 395 mph),
the guard 153 mph, and yielding to a ramp car's plan 91 mph. They keep 1.5 s behind the car ahead; SUMO's
drivers in this scene keep 1.1 s.

### 1.7 Our cars in the jammed lane cannot move over

People move left ahead of an on-ramp, and the multilane merging papers plan it. In these runs **no car of ours
changed from the right lane to the next one** (0 changes on all 16 new seeds, v14 and v15 alike; on seeds 1, 2, 7 and 8 SUMO's own
cars made 1 to 6 each). A change is the environment's to allow: its lane-change mask let a right-lane car of ours
60 to 400 m before the merge move left at **2 of 8,404 decisions** (77 passes, seeds 2, 3 and 7). The refusals are
the mask's gap rule (`lane_gap`, `projected_maneuver_gap`): the gap to the car ahead and to the car behind in
the next lane, now and 3.1 s on at constant speeds, must each be at least the larger of 2.5 m + 1.5 s at the
follower's speed and a stopping-distance term (`traffic/highway_flow_rl_v03_rewards.required_gap`). At 50 mph in
both lanes that is about 36 m each side, a hole of about 77 m with the car's own length.

From the saved traces of the 16 new seeds (arithmetic only; a car length of 5 m assumed), the hole beside a
right-lane car of ours is 44 m at the median, and 77 m or more 2.6% of the time. The same rule with the 1.5 s
shortened to 1.0 or 0.8 s passes hardly more often (the stopping-distance term then binds). A looser, person-like
test (1.0 s to the car behind at its speed, 0.5 s to the car ahead at ours) would pass 16% of the time. This is
a count of holes, not a claim that such a change would be safe or would clear the jam: nothing was run with a
different rule.

### 1.8 How each queue starts: a car of ours giving way, slowest at the merge point itself

Looked for in the 16 new seeds under v14-ramp: every time a main-road car in the joined lane crossed the conflict
point under 27 mph when the car before it had crossed at 35 mph or more (the first car of a queue). There are 12,
and **all 12 are a main-road car of ours giving way to a ramp car of ours**; none is a SUMO car. At 150 m out
they were at 21 to 53 mph (nine of them at 36 mph or more); at the point, 15 to 26 mph, 1.0 to 1.4 s behind the
ramp car, braking at up to 4.5 m/s². The same holds for every other run on those seeds, the 1,500-car runs
among them (3 to 12 such events a run, all of this kind), and on the 16 later seeds 26 of 27 are (the other is a
SUMO car behind a ramp car).

Two causes, both in the driver:

- **The rule it gives way by is slowest at the point.** `_yield_term` asked for one steady acceleration that
  brings the car to the point 1 s after the ramp car's rear. A car `d` metres out at speed `v` that has to be
  there in `T` seconds then arrives at `2 d / T - v`: asked to lose 2 s over 200 m at 45 mph, it crosses at
  30 mph and is still slowing. Then the environment's following bound (2.5 m + 1.5 s) finds it too close to the
  ramp car and brakes it again, at the point. The cars behind it close up there, exactly where the next ramp
  car needs room.
- **One main-road car is asked by ramp car after ramp car.** Each ramp car read that car's arrival off its speed
  now. The more it slowed for the first, the more room the second found ahead of it. Seed 12 (as the first
  yield change drove it), 32 to 42 s: a main-road car at 46 mph, 117 m out, let in a ramp car at 27 mph and
  then the next at 33 mph, and crossed at 19 mph, 4.5 s late, after 5 s at 18 mph.

The ramp cars come in groups (seed 22: five in 15 s from 88 s), which is when this bites.

## 2. What the papers do about exactly this

Looked for: how automated-merging methods decide who goes where, and whether they keep the decision.

| Source | Read as | What it says on this |
|---|---|---|
| Rios-Torres and Malikopoulos (2017), "Automated and Cooperative Vehicle Merging at Highway On-Ramps", IEEE Trans. ITS 18(4); OSTI 1311220 | Full text | Each car gets its place in a first-in-first-out queue when it enters a "control zone" 400 m before a 30 m merge zone, and the place is not revisited. Cars on the same road keep their order. Each car is given the time it reaches the merge zone (the car ahead's exit time plus a safe gap) and a closed-form acceleration to get there, arriving at the speed it came in with. Against ramp cars stopping for the main road, no stop-and-go. All cars automated |
| Wang, Wu, Boriboonsomsin, Barth (2019), "Cooperative Ramp Merging System: Agent-Based Modeling and Simulation Using Game Engine", SAE Int. J. CAV 2(2), doi 10.4271/12-02-02-0008 | Full text | The roadside unit gives each car a sequence number once, when it comes into radio range, by its estimated arrival time. The car ahead in the sequence is "projected as a virtual car" onto its own lane, at the same distance from the merge point, and it follows that car with an ordinary gap-and-speed controller. Against four people driving the ramp car in a simulator: 7% less travel time, 8% less energy. All cars automated |
| Chen, van Arem, Alkim, Wang (2021), "A Hierarchical Model-Based Optimization Control Approach for Cooperative Merging by Connected Automated Vehicles", IEEE Trans. ITS, doi 10.1109/TITS.2020.3007647 | Full text | Two layers. The upper one chooses the merge order and when the ramp car starts adjusting; the lower one drives to it. The order is replaced only when the lower layer finds no possible plan for it, and near the end of the lane the car then takes "the next slot after the established target slot" without a new search. Choosing the order by cost instead of first-in-first-out gave 13 to 39% better scores in their cases. All cars automated |
| Chen, van Arem, Wang (2020), "Optimization of Traffic Efficiency at On-ramps with CAVs", IEEE FISTS, doi 10.1109/FISTS46898.2020.9264877 | Full text, skimmed | The conference version of the same method |
| Zhu, Easa, Gao (2022), "Merging control strategies of connected and autonomous vehicles at freeway on-ramps: a comprehensive review", J. Intelligent and Connected Vehicles; arXiv 2202.09457 | Full text | Calls following a "virtual vehicle" (the main-road and ramp cars mapped onto each other's lane) the typical approach, with the order from first-in-first-out, the mapping or estimated arrival time. On mixed traffic: most methods treat human-driven cars as following fixed rules and so "underestimate the uncertainties" |
| Xiao and Cassandras, arXiv 1809.07916; Li and others, arXiv 2311.14924 | Fetch report (abstract and part of the text) | First-in-first-out order from the control zone's entry; the second says the ordering "only needs to be conducted once a new CAV enters the control area" |
| Lu, Tan, Shladover, Hedrick (2000), California PATH report UCB-ITS-PRR-2000-16 (eScholarship 9sn473bg) | Abstract only (the PDF's text could not be extracted) | The original "virtual platoon" merge: the ramp car follows the main-lane car it will merge behind before the lanes meet |
| Schakel, Knoop, van Arem (2012) | Full text, in `documentation/merge-literature-v01.md` | People do the same: pick the car to follow about 9 s out and line up with it from the ramp |

What they agree on, and v14-ramp did not do:

1. **The order is decided once and kept.** None of them re-chooses the gap every tenth of a second. The one
   that does revisit it (Chen) does so only when the kept one cannot be driven.
2. **Cars on the same road stay in their order.** It is a constraint of the plan, not something the search finds.
3. **A slot is "behind that car"**, and the car follows it from before the lanes meet.
4. **A car reaches the merge at the speed of the car it follows.** Rios-Torres and Malikopoulos have each car
   arrive at the speed it entered with; Wang and others have it follow the projected car with an ordinary
   gap-and-speed controller, so it is behind it at its speed before the lanes meet. v14-ramp's main-road cars
   arrived at the point at their lowest speed (section 1.8).
5. **One from each road in turn** is what first-in-first-out by arrival time gives when two roads are both
   busy. v14-ramp let two or three ramp cars in ahead of the same main-road car.

What does not carry over: all of these assume every car is automated and its plan known. Ours merge among SUMO's
drivers, whose arrival times are a guess (their place over their speed). So a kept slot can still become
impossible, and the driver has to be able to give it up, as Chen's does.

## 3. What was built: driver `rule:hivemind-v15-ramp`

v14-ramp with four changes, all off for every earlier driver (`traffic/ramp_driver.py`; settings `RAMP_V15`, class
`RampMergeV15`, registered with the pool):

- **The ramp's own order** (`ramp_order`). A car behind this car in its own lane is not one of the cars it
  merges among, and no plan arrives before the car ahead of it on the ramp does: that car's own planned arrival
  if it has a plan, and otherwise the soonest it could get there at full acceleration (`_earliest`). A first
  version used the car's place over its speed now; a car that had slowed for a moment then looked 25 s away and
  the car behind planned to crawl (seed 1, 143.7 s).
- **The slot is kept** (`commit`). When the kept slot's pair of cars is no longer a slot, the slot that shares
  its front or rear car carries on as the kept one, and of two such (a car came between the pair) the one whose
  time window holds the planned arrival (`successor`). The margin another slot must win by is 1.0 m/s² (v14:
  0.25), and within 4 s of the planned arrival the kept slot stands whenever it has any possible plan
  (`commit_final_s`).
- **Giving way at speed** (`yield_match`, function `ease_in`). A main-road car of ours that a ramp car's plan
  merges ahead of brakes early to a lower speed, holds it, and speeds up again at 1.5 m/s² so that it reaches
  the point behind the ramp car at the ramp car's speed. It tries, in turn, 1.5 and 2 m/s² of braking for the
  full speed, then a lower arrival speed (85%, 70%, 50%) before harder braking (3 m/s²); when none fits, the old
  steady rule stands. The gap it aims for behind the ramp car's rear is 2.5 m + 1.1 s. With the environment's
  own 1.5 s as the aim, the cars through the merge area fell from 1,185 to 1,150 an hour; the ramp car is
  speeding up as it merges, so the gap opens by itself, and the environment's bound still holds the car to
  1.5 s (its overrides of our cars: 0 on the 16 confirmation seeds, 1 under v14).
- **One ramp car at a time** (`yield_one`). The other ramp cars see a main-road car that is giving way arrive
  when it means to, with nothing more to give, so the next ramp car goes behind it.

Also built, and **off**: `make_room`, a car of ours on the main road that a ramp car's plan merges ahead of
moves to the lane on its left, 90 to 300 m before the conflict point, where the environment's mask and v05's own
safety test allow. With it on, seeds 2 and 7 drove exactly as without, because the mask does not allow the change
(section 1.7). It stays in the code, tested, for the day that rule is looked at.

Nothing else changed: the plan's limits, the zipper rules, the request's other terms and the environment's rules
are v14-ramp's. **The live SUMO scene now drives v15-ramp** (`live_loop.ZIPPER_DRIVER`, and the merge drive's
`ZIPPER_DRIVER`). The physics scene keeps its priority node and v09-ramp. v15-ramp is a development driver for
the live SUMO scene: no benchmark row, no held-out row, no physics run.

## 4. What it measured

All SUMO, kinematic. No collision in any run below. "Merge area" is from 300 m before the conflict point to
250 m after it for main-road cars that start in the joined lane, and from 180 m before to 250 m after for ramp
cars; its delay is every such car's travel time less the time at the lane's free speed. A "queue start" is a
main-road car crossing the point under 27 mph when the car before it crossed at 35 mph or more. The joined
lane's speed over its last 160 m is each seed's median over every car and step there after the first 30 s;
the tables give the mean of the seeds' medians.

### 4.1 The confirmation: 16 seeds that no setting was chosen on (25 to 40; 180 s each)

Run once, after v15-ramp's settings were fixed.

| | v14-ramp | Order and slot only | Giving way only | **v15-ramp** |
|---|---|---|---|---|
| Ramp passes | 202 | 207 | 210 | 212 |
| Passes that fell under 11 mph | 25 | 30 | 14 | **14** |
| Passes that fell under 20 mph | 72 | 76 | 54 | **57** |
| Our hard-braking steps (4.5 m/s² or harder) | 168 | 186 | 104 | **65** |
| Our steps at 3 m/s² or harder | 1,646 | 1,698 | 1,019 | **871** |
| Time ramp cars lose on the ramp | 1,016 s | 1,115 s | 883 s | **883 s** |
| Merge area: delay of all cars | 6,496 s | 6,541 s | 6,521 s | **5,981 s** |
| Merge area: main-road car, mean (90th) | 31.3 (39.0) s | 31.5 (40.8) s | 31.4 (40.9) s | **30.5 (38.5) s** |
| Merge area: ramp car, mean (90th) | 27.1 (35.8) s | 27.0 (34.4) s | 26.5 (34.1) s | **26.5 (33.4) s** |
| Queue starts | 9 | 8 | 7 | **3** |
| Joined lane, last 160 m, mean of seeds | 34.0 mph | 33.9 mph | 33.6 mph | **35.5 mph** |
| Seeds with that lane under 30 mph | 6 | 6 | 7 | **6** |
| Decisions planned against the ramp's order | 1,137 | 3 | 1,362 | 16 |
| The environment's overrides of our cars | 1 | 31 | 1 | 0 |

- v15-ramp is better than v14-ramp on every row but the jams: the joined lane is faster on 12 seeds and slower
  on 4 (30, 33, 38, 40), and it is under 30 mph on 6 seeds with either.
- **Order and slot alone is not a gain.** On the first 16 new seeds it had looked like a small one (section
  4.2); here it is a little worse than v14-ramp. It removes the faults of section 1.3 from the decisions and
  pays only together with the changes to giving way: each half alone leaves the area's delay where it was, the
  two together take 8% off.
- The committed driver was run again by its own name on six of these seeds (25, 26, 27, 28, 33, 38): the same
  totals as the variant measured here.

`outputs/live-loop/merge-why/charts/` (not tracked): `lane-speeds-by-seed.png` (the joined lane by seed, both
drivers, and the lane beside it), `merge-paths-seed25.png` and `merge-paths-seed33.png` (every car's path
through the merge, before above after: seed 25 where the queue of 130 s on does not form, seed 33 where it
forms with both and is deeper with v15-ramp).

### 4.2 The seeds the changes were worked out on (9 to 24)

No setting had been chosen on these when v14-ramp and "order and slot" were first run on them; the queue starts
of section 1.8 were then found on them and the changes to giving way tried on them, in this order:

| | Passes under 11 / 20 mph | Our hard-braking steps | Our steps at 3 m/s² | Time lost on the ramp | Merge area delay | Cars out of the area per hour | Queue starts |
|---|---|---|---|---|---|---|---|
| v14-ramp | 23 / 56 | 120 | 1,291 | 892 s | 6,380 s | 1,180 | 12 |
| Order and slot | 26 / 53 | 98 | 1,341 | 854 s | 6,161 s | 1,185 | 11 |
| + giving way at speed, gap 1.5 s | 9 / 40 | 70 | 687 | 749 s | 7,008 s | 1,145 | 12 |
| + one ramp car at a time | 17 / 53 | 40 | 675 | 826 s | 6,174 s | 1,150 | 7 |
| + gap 1.1 s (**v15-ramp**) | 14 / 44 | 46 | 913 | 740 s | 5,690 s | 1,188 | 3 |
| Order and slot + one at a time (old steady rule) | 23 / 60 | 70 | 1,078 | 854 s | 6,011 s | 1,170 | 7 |

Giving way at speed with the environment's own 1.5 s gap made the ramp cars better and the main road worse (the
area's delay up 14%): each merge then costs the main-road car 0.4 s more. The speed of the joined lane's last
160 m fell from 36 to 29 mph with it, which is partly the measure: a car that slows early slows inside those
160 m, one that slows late slows after them. The merge area's delay was added as the measure for that reason.

### 4.3 Staged scenes (the merge drive, driver alone, one ramp car of ours)

| | v14-ramp | v15-ramp |
|---|---|---|
| Grid, 48 scenes: merged | 48 | 48 |
| Lowest speed | 20 mph | 20 mph |
| Hard-braking steps (scenes) | 12 (5) | 12 (5) |
| Time lost, median / worst | 1.1 / 3.5 s | 1.1 / 3.5 s |
| Starter list, 16 scenes: merged | 16 | 16 |

The same, as expected: with one ramp car and no main-road car of ours there is no ramp order to keep and no one
of ours to give way; 47 of the 48 grid scenes are identical line for line (the other differs by 0.5 m/s in its
lowest speed). v14-ramp re-run with the new code reproduces its saved grid exactly, so the earlier drivers are
unchanged (`outputs/merge-drive/final-grid`, `v14-grid-now`, `v15-grid`, `v15-start`).

### 4.4 Seeds 1 to 8 (the seeds v14-ramp was tuned on)

Run before the changes to giving way existed.

| | Passes | Under 11 mph | Under 20 mph | Our hard-braking steps | Joined lane | Ramp | Time lost |
|---|---|---|---|---|---|---|---|
| v14-ramp | 78 | 3 | 17 | 51 | 37.6 mph | 32.9 mph | 261 s |
| `ramp_order` alone | 78 | 8 | 22 | 95 | 38.3 | 30.9 | 304 |
| + `commit`, margin 0.25 | 78 | 8 | 21 | 98 | 38.4 | 31.2 | 291 |
| + margin 1.0, last 4 s held ("order and slot") | 78 | 7 | 21 | 85 | 38.7 | 32.3 | 307 |
| + margin 3.0, last 6 s held | 78 | 2 | 24 | 76 | 38.8 | 32.6 | 302 |
| slot never given up while drivable | 78 | 9 | 22 | 74 | 38.1 | 31.2 | 332 |

On these seeds every variant looks a little worse than v14-ramp on the ramp cars' own numbers. That is what a
driver tuned on eight seeds looks like against anything else on the same eight. On the two later sets v14-ramp's
share of passes under 11 mph is 12.6% and 12.4%, against 3.8% here. **The numbers for v14-ramp in
`documentation/ramp-zipper-driver-v01.md` are from its tuning seeds and overstate it**; later work should hold
seeds back as section 4.1 does.

## 5. Tried and not kept

On seeds 1 to 8, against the v14 row of section 4.4. None is clearly better; the differences are inside the
spread between seeds.

| Variant | Under 11 / 20 mph | Our hard-braking steps | Joined lane | Ramp | Time lost |
|---|---|---|---|---|---|
| Waiting ten times dearer (`early_weight` 0.3) | 16 / 22 | 40 | 36.4 mph | 30.3 mph | 393 s |
| Twenty times dearer (0.6) | 6 / 19 | 67 | 38.0 | 32.4 | 306 |
| 0.3, and speeding up counted at 0.3 of braking | 4 / 23 | 65 | 36.8 | 32.3 | 320 |
| 0.6, and speeding up counted at 0.3 | 6 / 20 | 75 | 39.1 | 33.5 | 305 |
| `make_room` on (seeds 2 and 7) | as v14 | as v14 | as v14 | as v14 | as v14 |

The weight on a plan's speeding up was removed from the code again. The margins and the never-given-up slot are
in section 4.4; giving way with a 1.5 s gap, and one-at-a-time under the old steady rule, in section 4.2.

## 6. Fewer cars: 1,500 instead of 2,000 (seeds 9 to 24)

The live app's slider. Run before the changes to giving way existed, so "order and slot" stands for v15 here.

| | 2,000 cars, v14 | 2,000, order and slot | 1,500, v14 | 1,500, order and slot |
|---|---|---|---|---|
| Passes under 11 / 20 mph | 23 / 56 | 26 / 53 | 13 / 39 | 9 / 33 |
| Our hard-braking steps | 120 | 98 | 169 | 179 |
| Joined lane, last 160 m | 34.7 mph | 36.3 mph | 43.2 mph | 44.3 mph |
| Seeds with that lane under 30 mph | 6 | 5 | 2 | 2 |
| Time lost on the ramp | 892 s | 854 s | 551 s | 527 s |
| Merge area delay | 6,380 s | 6,161 s | 3,565 s | 3,499 s |

A quarter fewer cars takes 44% off the delay and leaves 2 seeds of 16 jammed (seed 9 at 12 mph, which did not
jam with 2,000 cars: which seeds jam is chance). Our hard braking goes *up*, because the cars arrive faster at
the same kind of queue start. So the traffic level matters more than anything in this note, and it is not the
whole of it.

**Decided later on December 7 ("Yes, 1,500 cars"): the live scene now starts at 1,500 cars.** Measured again
with v15-ramp itself on 16 unused seeds (41 to 56) in `live-traffic-level-v01.md`: 2 jammed seeds against 9 and
a third of the delay, but our hard braking is 251 steps against 77, and a ramp car of ours can stop at the end
of the ramp.

## 7. What is not solved, and whose decision it is

- **The jams.** The joined lane is under 30 mph on 6 of 16 seeds with either driver. Queue starts are down to 3,
  so most of what is left starts some other way, and groups of ramp cars (five in 15 s) into a lane carrying
  about 1,540 cars an hour is the likely one; not measured. Three things would bear on it, and each is the
  user's decision, not a driver setting:
  1. the environment's lane-change gap rule, so that a car of ours can move over ahead of the ramp (`make_room`
     is built for it; section 1.7 counts the holes). **Tested later on December 7 after "yes test"
     (`ramp-make-room-whatif-v01.md`): it is not the lever.** At 1.0 s three cars move in 16 runs; only with the
     braking term and the driver's test dropped do one or two a run move, the jam seeds stay, and at 0.7 s our
     hard braking is seven times as much. Not adopted;
  2. the environment's 1.5 s following rule (SUMO's drivers here keep 1.1 s);
  3. the scene's traffic level (section 6). **Answered "Yes, 1,500 cars"** (`live-traffic-level-v01.md`).
- **At 1,500 cars a ramp car of ours can stop at the end of the ramp** (seed 44: it changes its gap five times
  in 7 s, has none left, is held and waits 18 s; main-road cars of ours brake at 4.5 m/s² beside it). v15-ramp
  was worked out at 2,000 cars, where the stream is slow. The next driver fix; `live-traffic-level-v01.md`
  section 2.
- **A main-road car can still be asked for more than it can ease into** (a ramp car that appears 60 m out):
  the old steady rule then stands and it crosses slowly. 3 queue starts remain on the 16 confirmation seeds: one
  from 49 mph to 27 mph, two inside a queue that was already there.
- **Mixed traffic.** Every paper in section 2 assumes all cars automated with known plans. Ours guess SUMO cars'
  arrival times from place and speed, and SUMO's own drivers give way by SUMO's zipper rule, late.
- **Seeds 9 to 24 are used up** for this driver (its changes were worked out on them); 25 to 40 have been run
  once, and 41 to 56 were run for the traffic level. The next change needs new seeds (57 on). (Seeds 57 to 72 were then used for
  driver v16-ramp, `ramp-stall-driver-v01.md`: 73 on.)
- Not run: the physics scene, any benchmark row, any held-out row. No person has driven the merge drive. The
  path diagrams are drawn from the SUMO runs' saved positions; a recording of v15-ramp in the 3D viewer at
  1,500 cars was made later (`live-traffic-level-v01.md` section 4).

## Files

- `traffic/ramp_driver.py`: RAMP's `ramp_order`, `commit`, `commit_final_s`, `yield_match`, `yield_one`,
  `yield_tries`, `yield_regain_m_s2`, `yield_gap_s`, `yield_gap_m`, `make_room`, `room_*`, `floor_spare_s`;
  `successor`, `ease_in`, `_earliest`, `_make_room`, `_yield_term`; `RAMP_V15`, `RampMergeV15`.
- `traffic/live_loop.py`, `traffic/merge_drive.py`: `ZIPPER_DRIVER` is v15-ramp.
- `experiments/hivemind_pool.py`: `rule:hivemind-v15-ramp`.
- `experiments/live_merge_check.py`: `run --driver` and `--dir`; `area` (the merge area's travel times and
  delay, and the queue starts: `merge_area`, `queue_starts`), `paths` (every car's path through the merge for
  one seed of two runs) and `lanes` (the joined lane and the next lane by seed). For example
  `area v14g v16g --dir merge-why` gives 6,496 and 5,981 s and 9 and 3 queue starts.
- `tests/test_ramp_driver.py`: nine new tests (the settings are off before v15, the kept slot's successor, the
  floor on a slot's start, the stream on one lane, one ramp car per main-road car, the held slot near the
  arrival, making room, easing in, the yield term); `tests/test_live_merge.py`, `tests/test_merge_drive.py`: the live driver's name; the merge
  area's times and a queue start counted on made-up rows.
- Runs (untracked): `outputs/live-loop/merge-why/`: seeds 1 to 8 `v14-s*`, `ord`, `com`, `com1`, `com3`,
  `hold`, `ew*`, `room`; seeds 9 to 24 `v14f`, `comf`, `ym`, `ym1`, `ym1b`, `yo`, `v14t15`, `v15t15`; seeds 25 to
  40 `v14g`, `v15g`, `yog`, `v16g` (v15-ramp's settings), `v15final` (the committed driver). Staged:
  `outputs/merge-drive/v15-grid`, `v15-start`, `v14-grid-now`. Ten batches of 8 live runs and twelve of 16, a
  batch about five minutes, all development runs outside the study ledger.
