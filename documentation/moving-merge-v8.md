# Merging while moving: why cars stopped to merge, and release v8's two rules (December 17, 2026)

The note behind `traffic/sumo_merge.py` and release v8. The how-to is [release-v8.md](release-v8.md). Sections 1
to 6 are the diagnosis, the two rules and the results of the build as it was first checked; section 7 is the
check of that build against its bar (no full stop at a merge unless something ahead needs it), which it does not
meet; section 8 is a candidate with five corrections; section 9 is thirty seeds of it, the one correction that
counts, a rule for what was left after it (arms `av-v8-room` and `av-v8-ahead`), the cause of the hivemind stops
left after that (SUMO's braking figure for a car is the one it was made with), the build that corrects it, which
is the release, what that build still leaves, where its higher jerk comes from, and its dense runs scored with
real roads and return loops apart.

**Names.** Two builds carry "v8" in this note. **v8-first** (arm `av-v8-first`) is the build as it was first
checked: sections 1 to 8 are about it, and it is not a release. **Release v8** (arm `av-v8`) is v8-first with
three corrections: the room for a regular car, asking ahead of a lane that ends, and the car's own braking figure
(section 9). Until the release was cut the two arms were called `av-v8` and `av-v8-own`, and the outputs of the
tags named in this note carry those names in their cell folders.

## 1. What was seen

In the live 3D view of release v7 (600 cars, half of them hivemind), a hivemind car that had to merge slowed to a
complete stop at the end of its lane, and the hivemind car that let it in stopped as well, with open road ahead of
it. The cars behind both stopped too. The same happened at zipper merges: a line of hivemind cars braked hard and
the cars at its back stood.

## 2. Where the stops were

Every full stop of a 20-minute run was logged with SUMO's own lane-change state of the car (600 cars, 50% share,
seed 1, after a 2-minute warm-up). A full stop is a car under 0.3 m/s that was over 4 m/s in the 30 s before.

| | release v7 | plain automated cars (no hivemind layer) |
| --- | --- | --- |
| Full stops | 44 | 65 |
| at the I-10 eastbound on-ramp and lane drop | 36 | 59 |
| at zipper merges | 5 | 0 |
| elsewhere (other lane changes) | 3 | 6 |

**One place gives most of them.** I-10 eastbound: the on-ramp `w1050929552` joins as lane 0 of `w25448272`
(3 lanes, 146 m), a lane drops at node n15 (`w1035902840`, 76 m, then `w519308884`, 34 m), and at the split n62 the
right lane leads only to the Grand Ave exit. That exit leaves the looped model, so no car's route uses it: the lane
is a dead end for every car, and a car from the ramp has about 260 m to cross into the one lane that goes on, beside
through traffic that passes at 55 to 67 mph while it does 37 mph. Of the cars that came from the ramp, 30 of 149
stood still at least once under v7 (57 of 138 as plain automated cars); of the cars already on I-10, 2 of 153.

**Zipper stops are a cost of tight lines.** Plain automated cars had none. At the CA-110 north ramp (n35), 11 of
130 hivemind ramp cars fell under 5 mph under v7 and 5 stood.

The view's all-human scene is not a fair comparison (its regular cars drive random routes and use this ramp 4.5
times less), so plain automated cars are the baseline here.

## 3. The rules that stop the cars

No hivemind layer tells a car to stop for a merging car, and release v7 has no hivemind rule for merging at all.
Both stops are rules of SUMO's own driver, which every car keeps (the build's safety rule: SUMO's checks stay on for
every car, and the link may only make a car brake earlier).

**SUMO's lane-change check.** A car may move in front of another only if the road behind it (bumper to bumper) is
at least

    follower's time gap x follower's speed
      + follower's speed x (follower's speed - merging car's speed) / (2 x sqrt(accel x decel))

with the follower's own settings (3.46 m/s² for the hivemind car type). Measured by starting two cars at set gaps
and reading whether the change began:

| follower | merging car | legal from | formula |
| --- | --- | --- | --- |
| 45 mph, 0.4 s time gap | 45 mph | 8.0 m | 8.0 m |
| 45 mph, 0.8 s | 45 mph | 16 m | 16.1 m |
| 44 mph, 1.5 s | 44 mph | 29.5 m | 29.5 m |
| 45 mph, 0.4 s | 37 mph | 30 m | 28.2 m |
| 62 mph, 0.4 s | 37 mph | 104 m | 100.6 m |
| 49 mph, 1.5 s | 37 mph | 70 m | 68.0 m |

Two things follow. A speed difference costs far more road than the time gap does: a car at 37 mph needs 104 m of
clear road in front of a car at 62 mph, and a standing car about 235 m. And opening a helper's time gap (what the
"make room" layers of v5 did: 0.4 s to 1.5 s) *raises* the road a merging car needs, from 8 m to 29.5 m at 45 mph.

**SUMO slows the car that is waiting.** A car on a lane that does not lead on must always be able to stop before
the lane ends, so it brakes as the end comes nearer. Before that, SUMO's lane-change model slows a blocked car so
that a faster car behind it on the wanted lane can go by. Each mph it loses adds to the road it needs, by the rule
above. The traced pair (two hivemind cars, v7, 336 to 370 s): the merging car was blocked for 24 s and went from
37 mph to 0; the car behind it on the wanted lane slowed with it, and the change became legal only when both stood,
7 m apart. Both stood for 4 to 8 s.

**SUMO's zipper.** At a zipper junction SUMO ranks the single cars on both roads by arrival time and makes the
later one fall in behind, in the last 3 s or 35 m. It only brakes, and it knows nothing of lines. Slotting a car
into a hivemind line with 7 m gaps made the line car brake at 4.7 m/s² to 6 mph from 35 m out; the two cars behind
it braked at over 7 m/s² and stood.

**Why the build is this way.** SUMO's driver was adopted on December 11 for zero collisions. Merge nodes are
zippers because priority nodes made ramps wait for minutes (December 4). Exits leave the looped model and cars are
never removed, which is what makes the Grand Ave lane a dead end. Six "make room" layers were tried between
December 12 and 14, scored on distance driven, and lost.

## 4. The two rules

Both use what the link gives a hivemind car: the position, speed and lane wish of the cars around it. Neither
commands a lane change, speeds a car up or switches off a check. All they send is a wish to go slower (and, for a
car about to follow a hivemind car, the link's time gap). SUMO still decides every lane change and every junction.

### Lane changes: the pact (`MergePactAll`)

A car asks when SUMO says its route needs the next lane and the change is blocked. Each hivemind car within 120 m
behind it on that lane is then decided once:

- **It yields** if, easing off at no more than 2 m/s², it can be down to the *legal speed* before it is beside the
  asking car. The legal speed is the rule of section 3 turned around: the fastest the car may go, at its distance,
  for SUMO to let the asking car in. Far back that is a few mph off its speed; close behind it is the asking car's
  own speed. A car that yields within 60 m also takes the 0.4 s link gap towards a hivemind asking car, which is
  about to be its link leader.
- **It goes by first**, at its own speed, if it cannot. Slowing such a car keeps it beside the asking car for
  longer, and SUMO slows the asking car further for a slower car that is passing it.

When the route needs two lanes (a ramp car crossing to the far lane), the cars on the lane beyond start at once,
not when the car has finished its first change. A regular car that asks is helped the same way, by the helpers'
own time gap (which `MergeRoom` opens to 1.5 s for it, as since v5).

### Zipper merges: slots (`ZipperSlots`)

From 250 m before each of the network's 10 zipper merges, the cars on both roads are put in the order SUMO will
rank them (arrival time, speeding up to the lane's limit). A hivemind car that would arrive too soon behind a car
from the *other* road eases off, at no more than 1.5 m/s², so that it arrives one car and a 0.5 s gap after a
hivemind car, or one car and 1.0 s after a regular car. Its line follows it by car-following and the link.

### The link sends the wishes (`LinkBrakeWish`)

Release v7's link (`LinkBrakeEase`), which also reads the wishes each step. Per car it sends the lowest of its own
braking and the wishes; a wish above the car's speed is dropped; when a wish ends the braking is wound down as
after link braking. SUMO's safe speed stays on top.

### Why the cars are not sped up instead

The link cannot make a car go faster: SUMO takes the lower of a commanded speed and its own, and its own is what
slows the merging car (it must be able to stop at the lane's end, and it gives way to a faster car behind). So the
rules work on the other side of the gap: the cars that will be behind the merging car arrive at a speed and
distance at which SUMO allows the change while everyone is still moving, and the merging car is no longer slowed
for them.

## 5. Three versions, and what the log of blocked merges showed

1. *The nearest hivemind car behind drops back* (within 40 m, slower than the asking car by up to 3 m/s). Ramp
   stops 32 to 24: in 82% of blocked moments there was no hivemind car within 40 m behind, because the through cars
   are 25 mph faster and come from further back.
2. *Every hivemind car within 120 m eases to the legal speed*, at 1.5 m/s². All stops 45 to 22. A log of every
   blocked merge at the I-10 ramp (0.3 s steps) showed who still blocked: in about 60% of them a hivemind car that was
   already easing off but could not be slow enough in time and ended up beside the asking car, in 16% a hivemind
   car with no pact, in 11% a regular car.
3. *Yield or go by first, decided once; the lane beyond; 2 m/s²* (released). The car that cannot make it goes by
   at speed, and the ones behind it have the distance to yield.

## 6. Results

### A lane drop in SUMO itself (`tests/test_sumo_merge.py`)

One car at 37 mph on a lane that ends in 260 m, beside and behind it a line of hivemind cars at 60 mph and the
0.4 s gap.

| line spacing | without the pact | with the pact |
| --- | --- | --- |
| 40 m | the car stands at the lane's end and changes lane at 0 mph after 27 s; 14 line cars come to a stop | changes lane after 6 s at 35 mph; nobody stops; the line's slowest car does 39 mph |
| 25 m | the same, 22 line cars stop | after 8 s at 36 mph; nobody stops; slowest line car 27 mph |

No collisions; with the pact nobody in the line brakes harder than 3 m/s².

### The 3D view's traffic (`experiments/merge_stops.py`)

600 cars, 50% share, 20 minutes, counted after 2 minutes, release v7's layers against v8-first's on the same commit,
seeds 1 to 5 (tag `v8-view-5`, on the 16-core PC; the cloud's runs of the same seeds gave the same counts).

| five seeds together | v7 | v8-first |
| --- | --- | --- |
| Full stops | 259 | **42** |
| seed by seed | 41, 65, 59, 51, 43 | 15, 4, 21, 0, 2 |
| where a car could not change lane in time | 119 | 17 |
| at zipper merges | 42 | 1 |
| other | 98 | 24 |
| Cars that fell under 5 mph | 395 | 137 |
| Seconds stood, all cars | 3,429 | 190 |
| Hard brakes over 3 m/s², hivemind cars | 534 | 219 |
| Hard brakes over 4.5 m/s², hivemind cars | 329 | 99 |
| Hard brakes over 3 m/s², regular cars | 487 | 444 |
| Distance, hivemind cars | 39,074 km | 39,038 km |
| Distance, regular cars | 40,425 km | 40,490 km |
| Collisions, teleports | 0 | 0 |

v8-first has fewer full stops and fewer hivemind hard brakes in every seed; distance is the same within 0.5%.

**Five seeds flatter v8.** Seeds 6 to 10 were added for section 7 (recorded in the cloud, same traffic and stop
rule): v8-first's ten seeds count 15, 4, 21, 0, 2, 3, 2, 68, 1, 35: 151 together, against 507 for v7
(40, 64, 59, 51, 43, 56, 33, 58, 41, 62). What is left under v8-first comes in jams at one place, so a seed has
next to none or dozens; v7 has 33 to 64 in every seed. **Ten seeds flatter it too:** thirty count 618, 20.6 a
seed against 15.1 (section 9). Quote thirty seeds for a stop count of v8, and do not rank two builds of v8 on fewer.

### Denser traffic (`experiments/sumo_sweep.py`, the 16-core PC)

The sweep's own traffic (every car has goals), 80% share, three seeds, 40 minutes with the last 20 measured, on
identical traffic, commit cad4085 (v8-first's driving code has not changed since). 0 collisions and 0 teleports in all
21 runs; `check --strict` finds no problems (only the known goal-notice flag). The `av-hive` and `av-v7` cells at
2,000 cars reproduce release v7's check (`v7-dense-check`) to the kilometre.

**2,000 cars** (tag `v8-dense`; mean of three seeds):

| | plain AVs (`av-off`) | v3 (`av-hive`) | v7 | v8-first | v8-first against v7 |
| --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 18,780 km | 25,736 km | 26,786 km | 29,628 km | **+10.6%**, every seed |
| Mean speed | 17.5 mph | 23.9 mph | 25.1 mph | 27.5 mph | |
| Share of time standing | 15.7% | 23.6% | 26.7% | 21.3% | **-20%**, every seed |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.063 | 0.301 | 0.610 | 0.642 | **+5.3%**, every seed (per km: -4.6%, two of three) |
| Hard brakes over 4.5 m/s² per 1,000 car-steps | 0.011 | 0.014 | 0.050 | 0.040 | per km -27%, every seed |
| Jerk over 10 m/s³ per 1,000 car-steps | 2.37 | 3.18 | 7.59 | 8.71 | +15% (hivemind cars per km: +5%, two of three) |
| Fuel per 100 km | 11.5 l | 9.93 l | 10.0 l | 9.53 l | -5.1%, every seed |
| Missed splits per 100 counted legs, all cars | 3.28 | 2.77 | 1.76 | 1.33 | |
| the same, regular cars | 3.66 | 4.96 | 4.03 | 3.13 | -22%, every seed |
| Cars per hour through the I-10 eastbound lane drop | 1,496 | 1,608 | 1,800 | 1,869 | +3.8% |
| Cars per hour through the I-110 northbound funnel | 2,388 | 3,428 | 3,597 | 3,953 | +9.9% |

v8-first's distance by seed: 29,116, 27,472 and 32,297 km.

**1,400 cars** (tag `v8-1400`; mean of three seeds):

| | plain AVs (`av-off`) | v7 | v8-first | v8-first against v7 |
| --- | --- | --- | --- | --- |
| Distance, whole fleet | 17,774 km | 26,035 km | 30,146 km | **+15.8%**, every seed |
| Mean speed | 23.7 mph | 34.7 mph | 40.0 mph | |
| Share of time standing | 13.4% | 17.2% | 12.1% | **-30%**, every seed |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.075 | 0.593 | 0.371 | **-37%**, every seed |
| the same per 1,000 km, hivemind / regular cars | 33.8 / 223 | 385 / 378 | 199 / 249 | -48% / -34%, every seed |
| Hard brakes over 4.5 m/s² per 1,000 car-steps | 0.019 | 0.076 | 0.041 | per km -53%, every seed |
| Jerk over 10 m/s³ per 1,000 car-steps | 2.82 | 7.11 | 7.16 | +1% (per km: -13%) |
| Fuel per 100 km | 9.75 l | 8.67 l | 8.17 l | -5.8%, every seed |
| Missed splits per 100 counted legs, all cars | 3.11 | 1.14 | 1.04 | |
| the same, regular cars | 2.84 | 2.73 | 1.70 | -38%, two of three seeds |
| Cars per hour through the I-10 eastbound lane drop | 1,442 | 1,693 | 1,794 | +6% (queued 65%, 65%, 54% of the time) |
| Cars per hour through the I-110 northbound funnel | 2,309 | 3,588 | 4,272 | +19% |

At both densities v8-first beats v7 in every seed on distance, time standing, hard brakes over 4.5 m/s² and fuel.
**Hard brakes over 3 m/s² are the split result:** clearly fewer at 1,400 cars, and at 2,000 cars 5% *more* per
car-step in every seed (the unit of the release guides), fewer only per kilometre. Jerk over 10 m/s³ per car-step
is up 15% at 2,000 cars and level at 1,400.

## 7. v8-first checked frame by frame: what still stops

The bar for this release: no build-up at the merges, every car moving, and no car at a complete stop at a merge
unless something ahead of it makes it stop. Checked on recordings of the 3D view's traffic (every car twice a
second, 600 cars, 50% share, seeds 1 to 10, 18 counted minutes each) by drawing the merges over time and tracing
each stop that was left. **v8-first does not meet the bar. It is far closer to it than v7.**

**The bar as a number.** `experiments/merge_stops.py` now tells each full stop by what was ahead of the car in its
own lane when it halted (columns "hive: road open / behind hive / behind reg.", `why` in the JSON):

- *road open*: no car within 12 m ahead that was under 2 m/s. Nothing in its lane made it stop: it stood at the
  end of a lane it had to leave, waited for its turn at a zipper, or stopped to let a car in.
- *behind hivemind* / *behind regular*: it halted in a queue (each car within 12 m of the next and under 2 m/s),
  and the first car of that queue is a hivemind car / a regular car. A queue behind a regular car is mostly one
  the hivemind cars could not prevent; in a long jam its first car may be a regular car that was itself held up
  by hivemind cars creeping ahead of it (cause 1 below).

| ten seeds, 180 counted minutes | v7 | v8-first |
| --- | --- | --- |
| Full stops | 507 | **151** |
| hivemind car, road ahead open | 162 | **26** |
| hivemind car in a queue behind a hivemind car | 180 | 48 |
| hivemind car in a queue behind a regular car | 40 | 37 |
| regular car | 125 | 40 |
| at the I-10 eastbound ramp and lane drop | 374 | 134 |
| at zipper merges | 73 | 1 |
| on the two five-lane loops | 8 | 10 |
| elsewhere | 52 | 6 |
| Jams at the I-10 lane drop (stops less than 30 s apart) | 108 | 19 |
| Jams on the whole map (stops within 30 s and 150 m of one another) | 169 | 28 |
| the same seed by seed | 13, 19, 17, 19, 19, 14, 21, 16, 20, 11 | 7, 3, 3, 0, 2, 1, 2, 5, 1, 4 |
| Car-seconds under 5 mph | 11,672 | 2,253 |
| Mean speed, hivemind / regular cars | 53.98 / 55.75 mph | 53.95 / 55.85 mph |
| Collisions, teleports | 0 | 0 |

(The recording counts 257 for v7's seeds 1 to 5 where the tool counts 259: two stops at the edge of the
warm-up.)

**What is left, by cause** (each traced in a recording and a step log of the cars involved):

1. **The I-10 lane drop: 134 of v8-first's 151 stops, in 19 jams.** 16 of the jams began
   with a car standing at the end of the dead-end lane with the road ahead of it open: 10 regular cars and
   6 hivemind cars. Most jams are 1 to 4 cars; a few grow (the largest: 46 stops in 85 s, seed 8, 39 of
   them hivemind cars). Three forms were traced:
   - *A regular car does not take the gap held open for it* (seed 8, 392 to 416 s). The hivemind car behind it on
     the through lane yields from 62 m back and keeps to the legal speed all the way; the regular car does not
     change lane (cause 5); SUMO slows it for its lane's end, the legal speed falls with it, and both come to a
     stand side by side, with open road ahead of the hivemind car and the through lane queueing behind it. In the
     largest jam (seed 8, from 126 s) five hivemind cars in a row crept past the same standing regular car at 4 to
     7 mph, each yielding to it in turn.
   - *A hivemind car whose only follower on the through lane is regular* (the candidate of section 8, seed 5, 530
     to 549 s): a regular car 25 to 35 m back and a little faster, which the pact cannot ask. The hivemind car
     runs out of lane and stands.
   - *A regular car beside a slow hivemind line* (the candidate, seed 5, 186 to 212 s): the line crawls at 12 mph
     at the 0.4 s gap, 3 to 5 m between cars, and there is no gap to take. The regular car stands at its lane's
     end until SUMO stops one line car to let it in, and the 10 cars behind that car stop.

   v8-first makes far fewer cars get that far (v7: 108 jams in ten seeds, most of them begun by a hivemind car);
   once a car stands, the car that lets it in stops as in v7.
2. **A regular car pacing the asking car** on the two five-lane loops, for up to 75 s and 1.8 km: the asking car
   never drops back, and stands at the road's end (5 of the 11 hivemind stops of seeds 1 and 2).
3. **Two lanes of one road that zip together** at n129 are not covered by the slots (4 stops in the first 45 s
   of seed 1, the same 4 as in v7).
4. **Copied emergency braking.** A leader that SUMO brakes at 9 m/s² for a step or two (a lane change begun about
   2 s before a zipper junction leaves the car's shadow on the zipper lane; SUMO's warnings of emergency braking
   cluster on zipper approach lanes in every build) is copied by its link follower, and v7's eased let-off then
   brakes the follower for 2 s more: it halts on an open road.
5. **A regular car that asks and never takes the gap** held open for it: the hivemind car behind creeps to a
   stand (first traced at the 45 mph lane drop `w119052435`; cause 1 is mostly this). A regular driver of the
   sandbox wants up to 1 / 0.8 of the road SUMO's rule gives it, and the pact holds exactly SUMO's figure.
6. **Queues behind regular cars that stood** (two regular cars standing off at a lane's end): needed by the bar.

## 8. A candidate with five corrections (`av-v8-next`): ten seeds could not rank it

Corrections for causes 2 to 5, and one for a way the pact itself failed at the I-10 lane drop. Each has a test
(`tests/test_sumo_merge.py`) and removes the stop it was traced from. They are classes of their own, in an arm of
their own, so that v8-first stays exactly the code of sections 4 to 6 and the two run on identical traffic:

| | traced cause | correction | where |
| --- | --- | --- | --- |
| 1 | a regular car paces the asking car (cause 2) | the asking car *drops back*: after 2 s blocked by cars the pact cannot move it eases off (at most 1.5 m/s²) to 2.5 m/s under the slowest of them, never under 8 m/s, then keeps to the speed of the regular car it will be behind. Not while SUMO calls the change urgent: near a lane's end SUMO slows the regular car for the asking car too, and both stood (one jam of 50 cars) | `MergePactDropBack` |
| 2 | lanes of one road that zip (cause 3) | the slots also cover them (found by SUMO's link state `Z`) | `ZipperSlotsLanes` |
| 3 | a regular car never takes the gap (cause 5) | a regular car that asks gets 1.3 times SUMO's road | `MergePactDropBack` |
| 4 | copied emergency braking (cause 4) | a let-off takes at most 1.5 m/s off the car (its rate is set when it starts); braking under 3.5 m/s² is let off as in v7 | `traffic.sumo_link:LinkBrakeWishShort` |
| 5 | a car that yields ends up beside the asking car, the faster of the two: SUMO slows the asking car to let it by while the pact slows it to let the asking car in, and both slow to a stand | after 1 s of that it goes by after all | `MergePactDropBack` |

Arm `av-v8-next` = `av-v8-first` with those three classes in place of `MergePactAll`, `ZipperSlots` and
`LinkBrakeWish`; in the 3D view, the viewer's `--behaviour` with that arm's layers. run.json `layer_counts` gains `pact_drops_back`
(about 360 to 420 a run), `pact_drop_back_steps`, `pact_yields_given_up` (11 to 45) and `let_offs_shortened`
(2 to 12).

**Ten seeds could not tell it from v8.** (Thirty could, and told the five apart: section 9.)

| ten seeds, 180 counted minutes | v8-first | candidate |
| --- | --- | --- |
| Full stops | 151 | 120 |
| seed by seed | 15, 4, 21, 0, 2, 3, 2, 68, 1, 35 | 2, 2, 5, 1, 71, 1, 5, 4, 18, 11 |
| hivemind car, road ahead open | 26 | 24 |
| at the I-10 eastbound ramp and lane drop | 134 | 107 |
| on the two five-lane loops | 10 | 7 |
| at zipper merges, elsewhere | 1, 6 | 0, 6 |
| Jams at the I-10 lane drop | 19 | 21 |
| of them begun by a hivemind car standing at the dead-end lane's end | 6 | 13 |
| Jams on the whole map | 28 | 29 |
| the same seed by seed | 7, 3, 3, 0, 2, 1, 2, 5, 1, 4 | 2, 2, 3, 1, 9, 1, 4, 2, 3, 2 |
| Car-seconds under 5 mph | 2,253 | 1,982 |
| Mean speed, hivemind / regular cars | 53.95 / 55.85 mph | 53.92 / 55.82 mph |
| Collisions, teleports | 0 | 0 |

The difference between the totals is well inside the spread from seed to seed: v8-first's three worst seeds carry 124
of its 151 stops (68, 35, 21), the candidate's three worst 100 of its 120 (71, 18, 11), and each build has one seed
in which the I-10 lane drop jams again and again (seed 8 for v8-first, seed 5 for the candidate). Hivemind stops with the
road open are the same (26 and 24), and so is the number of jams (28 and 29: a jam is one standing car and the
cars it stops, the steadier count, since one jam is 1 stop or 46). Away from the I-10 lane drop the candidate has 13 stops against
17. At the lane drop it has **more jams begun by a hivemind car standing at the dead-end lane's end,
13 against 6**, and fewer begun by a regular car (7 against 10). Chance alone gives a split
like 13 to 6 about one time in ten, so this is a suspicion, not a finding: one of the corrections may strand
asking cars there (correction 5, which lets a helper go by, and correction 1 are the suspects; they were not
separated). Earlier builds of the candidate with three, four and five of the corrections counted 19, 3 and 89
stops on two, two and five seeds: counts on a few seeds say nothing here, which is why none of it was adopted on
one. The candidate was not run at 1,400 or 2,000 cars.

To take any of it into a release: run it beside `av-v8-first` on thirty seeds
(`python experiments/merge_stops.py --arms av-v8-first av-v8-next --seeds 30`; a stack that is not an arm, such as one
correction alone, with `--stack name=module:Class+...`), compare the jams (the tool's second table: how many, and
whether a hivemind or a regular car halted first), and run the dense check of section 6 on it.

## 9. Thirty seeds: the one correction that counts, a rule for what was left, and the cause of the rest

Thirty seeds of the view's traffic a build, on the 16-core PC (tag `v8-jams-30a`, commit 2f9b17d, 18 counted
minutes a seed, so 9 hours of traffic a build; 0 collisions and 0 teleports in the 90 runs): v8-first, the
candidate with all five corrections, and v8-first with correction 3 alone (a regular car that asks is given 1.3 times
SUMO's road).

| thirty seeds, 540 counted minutes | v8-first | five corrections | correction 3 alone |
| --- | --- | --- | --- |
| Full stops | 618 | 302 | **205** |
| a seed: median, least to most | 9, 0 to 85 | 5, 0 to 71 | 3.5, 0 to 32 |
| hivemind car, road ahead open | 97 | 66 | 69 |
| hivemind car in a queue behind a hivemind car | 179 | 78 | 43 |
| hivemind car in a queue behind a regular car | 184 | 78 | 52 |
| regular car | 158 | 80 | 41 |
| Jams (stops within 30 s and 150 m of one another) | 108 | 77 | **75** |
| of 5 stops or more; the largest | 26; 66 | 16; 43 | 11; 23 |
| begun by a hivemind car: jams, stops in them | 61, 192 | 53, 153 | 60, 134 |
| begun by a regular car: jams, stops in them | 47, 426 | 24, 149 | **15, 71** |
| at the I-10 lane drop: jams, stops in them | 81, 562 | 52, 241 | 46, 165 |
| Seconds stood, hivemind / regular cars | 4,203 / 1,334 | 1,510 / 381 | 901 / 190 |
| Hard brakes over 3 m/s², hivemind / regular cars | 1,560 / 2,847 | 1,459 / 2,913 | 1,549 / 2,857 |
| Distance, hivemind / regular cars | 233,994 / 241,983 km | 234,075 / 242,008 km | 234,379 / 242,144 km |
| Collisions, teleports | 0 | 0 | 0 |

(The PC's v8-first counts for seeds 1 to 10 are those of section 7 except seed 8, 69 for 68: the tool counts a stop at
the edge of the warm-up that the recordings leave out, as in section 7's note; the tool run in the cloud counts 69
too. **Runs repeat exactly on one machine, not always across machines:** v8-first with the room, seed 4, counts 8 stops
in the cloud and 1 on the PC on the same code, and a second cloud run of it is the first car for car. Compare
builds on one machine.)

**How sure.** Seeds drawn again from the thirty (20,000 draws, the ratio of the totals, 95% of the draws):

| | full stops | jams |
| --- | --- | --- |
| correction 3 alone against v8-first | x 0.33 (0.18 to 0.63), fewer in 22 of 30 seeds | x 0.70 (0.52 to 0.92) |
| five corrections against v8-first | x 0.48 (0.24 to 1.02) | x 0.71 (0.51 to 1.01) |
| correction 3 alone against the five | x 0.69 (0.33 to 1.35) | x 0.99 (0.71 to 1.31) |

So the room for a regular car is a gain, and the five together are no more than that one alone: the other four add
nothing that thirty seeds can see. Ten seeds drawn from v8-first's thirty sum to anything from 102 to 314 (nine draws in
ten), which is why ten seeds could not rank the builds in section 8. Distance and hard braking do not move.

**The other four, one at a time** (tag `v8-jams-30b`, the same thirty seeds, v8-first with one correction each; 120
runs, 0 collisions, 0 teleports):

| thirty seeds | v8-first | 1: drops back | 5: goes by | 2: zipper lanes | 4: short let-off | 3: room |
| --- | --- | --- | --- | --- | --- | --- |
| Full stops | 618 | 553 | 579 | 632 | 499 | **205** |
| hivemind car, road ahead open | 97 | 101 | 87 | 97 | 86 | 69 |
| Jams | 108 | 119 | 110 | 106 | 91 | **75** |
| of 5 stops or more; the largest | 26; 66 | 27; 60 | 34; 62 | 25; 63 | 24; 63 | 11; 23 |
| begun by a hivemind car: jams, stops in them | 61, 192 | 69, 148 | 59, 238 | 63, 299 | 49, 157 | 60, 134 |
| begun by a regular car: jams, stops in them | 47, 426 | 50, 405 | 51, 341 | 43, 333 | 42, 342 | 15, 71 |
| Seconds stood, hivemind / regular cars | 4,203 / 1,334 | 3,001 / 1,013 | 3,605 / 1,399 | 4,956 / 1,495 | 3,950 / 1,211 | 901 / 190 |

None of the four is told from v8-first: 0.81 to 1.02 times its stops, where the five together, at 0.48 times, still had
an interval that reached 1.02. The largest jam is v8-first's in all four (60 to 63 stops); only the room ends it (23).
The short let-off has the fewest of the four (499 stops, 91 jams, 49 begun by a hivemind car against 61); that is
within what thirty seeds leave open, and it is the one of the four that could be looked at again.

**What it does.** A jam begun by a regular car was v8-first's large jam (47 jams, 426 stops: the car does not take the
gap held for it, the hivemind car beside it stands with it and the through lane queues behind them, section 7).
With the room there are 15, and they stay short (71 stops). The jams begun by a hivemind car are untouched: 61 and
60.

**What was left: one hivemind car standing at the end of the dead-end lane, a hivemind car beside it.** With the
room in, 11 of 16 jams at the I-10 lane drop in the cloud's ten seeds began that way. Traced with the two cars alone
on the road (seed 1, 870 to 889 s): a car from the ramp has two lanes to cross in 256 m. While it makes the first
change (3 s), SUMO's lane-change state does not say that it wants the second, so the pact, which reads that state,
is idle. When the car asks, the hivemind car in the through lane is 35 m behind and 17 mph faster. It yields and
eases off at the pact's 2 m/s² for 12 s, from 60 to 10 mph, with 100 to 300 m of open road ahead; SUMO brakes the
asking car at the same rate, to let the faster car by and for its lane's end; they stay beside each other, and the
asking car stands 72 m before the lane's end. This is the stop the release set out to end, with v8-first's own yield
taking part in it. Two cars in SUMO itself give the limit: with less than about 150 m of lane left SUMO slows the
merging car whatever the car behind does, so a rule has to act earlier, not harder.

**Asking ahead of time (`MergePactAhead`, arm `av-v8-ahead`).** The route says what SUMO's state leaves out. Lanes
that lead nowhere beside a lane that goes on are found from the lane graph (`lane_ends`: no lane after them within
500 m, the lane beside going on 600 m further; the network has four, the I-10 dead-end lane among them). On every
road that ends within 300 m before such a lane's end, a car asks for each lane its route needs from the moment it
is on that road, blocked or not, changing lane or not. The cars asked do what they do in v8-first: keep to the speed at
which SUMO lets the car in, which is their own speed when the road behind it is enough already. `av-v8-ahead` =
`av-v8-room` with this added; run.json `layer_counts` gains `pact_asks_ahead_of_time`.

In SUMO itself (`tests/test_sumo_merge.py`: three lanes, 256 m left, one car at 38 mph on the right lane, one
hivemind car on the left lane 62, 45 and 30 m behind it and 20 to 26 mph faster): with v7 the car is in after 15,
9 and 7 s, down to 14 mph in the first case; with v8-first after 6.4, 7.9 and 6.6 s at 41 to 44 mph, the other car down
to 48, 40 and 42 mph; asked ahead of time after 4.6, 5.4 and 4.6 s at 44 mph, the other car down to 50, 46 and
45 mph. Nobody stops in either.

The view's traffic, ten seeds (recorded in the cloud as in section 7, on this commit's code; a first reading,
ten seeds being what they are):

| ten seeds, 180 counted minutes | v7 | v8-first | v8-first + room | v8-first + room + asking ahead |
| --- | --- | --- | --- | --- |
| Full stops | 507 | 151 | 56 | **36** |
| seed by seed | 40, 64, 59, 51, 43, 56, 33, 58, 41, 62 | 15, 4, 21, 0, 2, 3, 2, 68, 1, 35 | 10, 2, 3, 8, 1, 2, 14, 0, 4, 12 | 0, 24, 5, 1, 2, 0, 1, 2, 0, 1 |
| at the I-10 eastbound ramp and lane drop: stops, jams | 374, 108 | 134, 19 | 43, 16 | **4, 4** |
| jams there begun by a hivemind car standing at the dead-end lane's end | 47 | 6 | 11 | 2 |
| on the two five-lane loops | 8 | 10 | 3 | 24 |
| at zipper merges | 73 | 1 | 6 | 7 |
| elsewhere | 52 | 6 | 4 | 1 |
| hivemind car, road ahead open | 162 | 26 | 22 | **9** |
| Jams on the whole map | 169 | 28 | 27 | **12** |
| begun by a hivemind car: jams, stops in them | 122, 384 | 15, 48 | 21, 45 | 9, 11 |
| begun by a regular car: jams, stops in them | 47, 123 | 13, 103 | 6, 11 | 3, 25 |
| Car-seconds under 5 mph | 11,672 | 2,253 | 672 | 818 |
| Mean speed, hivemind / regular cars | 53.98 / 55.75 mph | 53.95 / 55.85 mph | 53.96 / 55.81 mph | 54.12 / 55.86 mph |
| Collisions, teleports | 0 | 0 | 0 | 0 |

At the I-10 lane drop four single cars stand in ten seeds, where v7 has 374 stops: two hivemind cars and one
regular car at the very end of the dead-end lane, and one hivemind car behind a slow regular car. The jams begun by
a hivemind car, which the room did not touch, fall from 21 to 9 and are one or two cars each. What is left
elsewhere: 23 of the 24 stops on the loops are one queue behind a regular car that stood at the end of a loop
road (seed 2; cause 6 of section 7). Five of the seven stops at zipper merges are hivemind cars on one approach
lane, `w399273685_1`, where v8-first has 1 and the build with the room 3; that road is also one before a lane that ends,
so the rule is at work there, and whether 5 against 3 is chance is for the thirty seeds to say. A run makes about
as many pacts as under v8-first (2,300 to 2,700), 4,400 to 4,900 of its asks ahead of time. `av-v8-first` itself is unchanged
by the new code: seeds 1 and 8 put every car where the recordings of section 7 have it.

**Thirty seeds of both candidates, and of v7** (tag `v8-jams-30c`, commit 5049f01, the PC, the same thirty seeds
as above; 90 runs, 0 collisions, 0 teleports; `av-v8-room` repeats the scratch build of the first table car for
car, and `av-v8-ahead`'s first ten seeds are the cloud's ten above):

| thirty seeds, 540 counted minutes | v7 | v8-first | v8-first + room | v8-first + room + asking ahead |
| --- | --- | --- | --- | --- |
| Full stops | 1,705 | 618 | 205 | **67** |
| a seed: median, least to most | 57.5, 32 to 84 | 9, 0 to 85 | 3.5, 0 to 32 | 1, 0 to 24 |
| seeds without a full stop; with two or fewer | 0; 0 | not listed | 2; 12 | 9; 24 |
| hivemind car, road ahead open | 503 | 97 | 69 | **24** |
| hivemind car in a queue behind a hivemind car | 613 | 179 | 43 | 10 |
| hivemind car in a queue behind a regular car | 184 | 184 | 52 | 4 |
| regular car | 405 | 158 | 41 | 29 |
| Jams | 479 | 108 | 75 | **34** |
| of 5 stops or more; the largest | 100; 37 | 26; 66 | 11; 23 | 2; 23 |
| begun by a hivemind car: jams, stops in them | 344, 1,244 | 61, 192 | 60, 134 | **23, 33** |
| begun by a regular car: jams, stops in them | 135, 461 | 47, 426 | 15, 71 | 11, 34 |
| at the I-10 lane drop: jams, stops in them | 318, 1,355 | 81, 562 | 46, 165 | **9, 10** |
| at zipper merges: stops | 249 | 8 | 15 | 12 |
| Seconds stood, hivemind / regular cars | 12,243 / 7,420 | 4,203 / 1,334 | 901 / 190 | 190 / 185 |
| Hard brakes over 3 m/s², hivemind / regular cars | 3,091 / 3,353 | 1,560 / 2,847 | 1,549 / 2,857 | 1,458 / 2,790 |
| Distance, hivemind / regular cars | 234,305 / 241,635 km | 233,994 / 241,983 km | 234,379 / 242,144 km | 235,121 / 242,311 km |
| Collisions, teleports | 0 | 0 | 0 | 0 |

Seeds drawn again from the thirty (20,000 draws, the ratio of the totals, 95% of the draws): asking ahead against
the room alone, full stops x 0.33 (0.14 to 0.74), jams x 0.45 (0.29 to 0.66), hivemind stops with the road open
x 0.35 (0.22 to 0.52); against v7, full stops x 0.039 (0.019 to 0.070), fewer in all thirty seeds. So asking ahead
of time is a gain on top of the room, and the jams begun by a hivemind car, which the room left at 60, are 23 and
hold 33 stops between them. One jam is 23 of the 67 stops (seed 2: the queue behind two regular cars on a loop
road, above); without it a seed has 1.5 full stops in its 18 minutes of 600 cars. What is left at the I-10 lane
drop: ten stops in nine jams in nine hours of traffic, four of the jams begun by a hivemind car (the event below).

**The dense check of both candidates** (the sweep's traffic on the PC as in section 6: 80% share, three seeds, 40
minutes with the last 20 measured, commit 5049f01; tags `v8-room-dense` and `v8-room-1400`). 24 runs, 0
collisions, 0 teleports, `check --strict` without problems (the known goal-notice flag only). The `av-v7` and
`av-v8-first` cells are those of section 6 again, to the kilometre. Means of three seeds:

| 2,000 cars | v7 | v8-first | `av-v8-room` | `av-v8-ahead` | `av-v8-ahead` against v8-first, by seed |
| --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 26,786 km | 29,628 km | 30,326 km | 30,109 km | +1.6% (+5.5, +7.5, -6.9) |
| Share of time standing | 26.7% | 21.3% | 21.6% | 21.8% | lower in two seeds, higher in one |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.610 | 0.642 | 0.588 | 0.647 | +0.7% (-1.2, -3.6, +6.7) |
| Hard brakes over 4.5 m/s² per 1,000 car-steps | 0.050 | 0.040 | 0.037 | 0.040 | level |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.59 | 8.71 | 8.71 | 8.93 | +2.6%, every seed |
| Fuel per 100 km | 10.05 l | 9.53 l | 9.43 l | 9.47 l | -0.6% |
| Missed splits per 100 counted legs, all cars | 1.76 | 1.33 | 1.57 | 1.57 | |
| the same, regular cars | 4.03 | 3.13 | 4.26 | **4.42** | **+41%, every seed** (3.72, 5.11, 4.43 against 3.05, 3.05, 3.30) |
| Cars per hour through the I-10 eastbound lane drop | 1,800 | 1,869 | 1,771 | 1,737 | -7% (-13, +1, -8) |

| 1,400 cars | v7 | v8-first | `av-v8-room` | `av-v8-ahead` | `av-v8-ahead` against v8-first, by seed |
| --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 26,035 km | 30,146 km | 30,775 km | 30,895 km | +2.5% (+7.8, +0.1, -0.0) |
| Share of time standing | 17.2% | 12.1% | 11.8% | 11.7% | lower in one seed, higher in two |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.593 | 0.371 | 0.386 | 0.354 | -4.6%, every seed |
| Hard brakes over 4.5 m/s² per 1,000 car-steps | 0.076 | 0.041 | 0.045 | 0.036 | -12% |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.11 | 7.16 | 7.17 | 7.10 | level |
| Fuel per 100 km | 8.67 l | 8.17 l | 8.13 l | 8.10 l | -0.9% |
| Missed splits per 100 counted legs, all cars | 1.14 | 1.04 | 1.04 | 0.82 | |
| the same, regular cars | 2.73 | 1.70 | 2.78 | 1.49 | lower in two seeds, higher in one |
| Cars per hour through the I-10 eastbound lane drop | 1,693 | 1,794 | 1,835 | 1,731 | -3.5% |

By the bar set before these runs (against v8-first on the same seeds: mean distance not more than 2% lower and not lower
in every seed, hard brakes over 3 m/s² not more than 5% higher in every seed, time standing not higher in every
seed, 0 collisions) both candidates pass at both densities: where the roads are full, the two corrections cost no
distance and no braking. Asking ahead of time makes 92,000 to 95,000 asks of its own in three runs and the count
of pacts does not grow (1.07 million against 1.06 million at 2,000 cars).

Two things outside that bar go the other way at 2,000 cars in these three seeds. Regular cars miss more of their
splits than with v8-first: 4.4 per 100 legs against 3.1, in every seed, with either candidate (the room alone: 4.3, in every seed, and
at 1,400 cars 2.8 against 1.7 in every seed; asking ahead of time at 1,400: 1.5). That is v7's level (4.0, and
`av-v8-ahead` is above v7 in every seed, by 4 to 15%), so the gain v8-first had there over v7 is not kept. And the I-10
lane drop passes 7% fewer cars an hour than with v8-first (3.5% fewer than with v7) while the fleet as a whole covers
more distance. Three seeds; the split counts of single seeds range from 1.0 to 5.8 (next paragraph).

**Neither reading is carried by three seeds; five runs do not tell the builds apart.** Two cells each of v8-first and
`av-v8-ahead` at 2,000 cars (seeds 2 and 3) were run again in the cloud with a log of every missed split, and
the PC's cells were counted again from their `legs.csv`. At this density the same code and seed do not give the
same run on the two machines (seed 3 of v8-first: 16 missed splits of regular cars in the scored legs on the PC, 19 in
the cloud), so the cloud's cells are two more runs of each build, not repeats. The figure of the tables above
(legs that arrived, `legs_score` of `run.json`) counts 11 to 25 missed splits of regular cars a run. The handoff
guide's count (every leg of the measured window, arrived or not: `counted` in `legs.csv`) has 28 to 63.

| 2,000 cars, regular cars | v8-first | `av-v8-ahead` |
| --- | --- | --- |
| Missed splits per 100 scored legs, PC seeds 1, 2, 3 | 3.1, 3.0, 3.3 | 3.7, 5.1, 4.4 |
| the same, cloud seeds 2, 3 | 2.9, 4.6 | 2.7, 2.6 |
| the five runs together | 3.4 (73 in 2,162 legs) | 3.7 (78 in 2,109), x1.10 (0.75 to 1.45) |
| Missed splits per 100 legs of the measured window, PC seeds 1, 2, 3 | 5.5, 10.0, 6.8 | 10.0, 13.1, 8.5 |
| the same, cloud seeds 2, 3 | 7.4, 10.1 | 7.6, 7.2 |
| the five runs together | 7.9 (197 in 2,484 legs) | 9.2 (225 in 2,435), x1.17 (0.88 to 1.50) |
| Cars per hour through the I-10 eastbound lane drop, PC seeds 1, 2, 3 | 1,944, 1,743, 1,920 | 1,692, 1,755, 1,764 |
| the same, cloud seeds 2, 3 | 1,851, 1,746 | 1,668, 1,887 |
| the five runs together | 1,841 | 1,753, -5% |

(Ranges: the ratio of the two builds' totals with the runs drawn again 20,000 times.) On the PC the larger count
says the same as the smaller one, more missed splits with asking ahead in each of the three seeds; in the cloud
the two seeds say level and fewer. Over the five runs the corrected build has 10 to 17% more missed splits of
regular cars and 5% less flow at the lane drop, and neither is told apart from no difference: one run differs
from the next by more than the builds do (5.5 to 10.1 per 100 legs within v8-first; the lane drop's flow over five
minutes is anywhere between 1,570 and 2,320 cars an hour within one run). v7 on the PC's three seeds:
9.4 per 100 legs of the window (11.2, 10.1, 7.0), so the corrected build is at v7's level and v8 as first checked
may be below it. **Where** the splits are missed does not move: in the four cloud runs 82 to 87% of regular
cars' missed splits of the measured window are at the two short exits with standing queues where they have been
since v5 (the ends of `w519326495` and `w969805084`: 82 of 98 and 74 of 85 with asking ahead, 77 of 94 and 94 of
108 with v8-first), and no road has misses with one build that it does not have with the other. Ten seeds a build at
2,000 cars would settle whether there is a cost of this size; these five do not.

**A rule that was tried and dropped.** Judging a yield with the asking car's own braking, and giving it up when it
can no longer be reached, so that the two do not slow each other down: 170 full stops in four seeds against 23
with the room alone, worse in every seed. With correction 5 of the candidate (a helper beside the asking car goes
by) this says the same thing twice: a helper that goes by strands the asking car. Fewer yields, more stops.

**Why two hivemind cars still stood there: SUMO's figure for a car is the one it was made with.** Both hivemind
stops at the dead-end lane's end under `av-v8-ahead` (seeds 5 and 10) are one event. Two hivemind cars come up the
ramp as a pair, 12 m apart, and both ask for the through lane from the first metre of the three-lane road (the
rule above at work). A through car is beside the first of them, which has to let it by; its mate, behind it, finds
room behind the through car and changes first. The mate is now 22 m behind the asking car on the lane it wants and
3 mph faster. It yields, takes the link gap and keeps to the legal speed. SUMO calls the change blocked by that
follower for the next ten seconds, slows the asking car for the end of its lane, the mate eases off with it, and
they stand side by side.

Read from SUMO each step (`getNeighbors` gives the road its lane changer sees behind the car): the road was 0.8 to
1.0 m more than the rule of section 3 takes, which is the pact's margin, and SUMO said blocked. That rule has
2 x sqrt(acceleration x braking) of the car behind in it, and the pact took the AV type's (3.46, from 1.5 and
2.0 m/s²). SUMO 1.27.1's IDM works the figure out once, when a driver type is made (`MSCFModel_IDM`:
`const double myTwoSqrtAccelDecel`); `setAccel` and `setDecel` on a car change what `getAccel` and `getDecel`
report and leave the figure as it was. In the sandbox every car is made as a type of its own with a regular
driver's draw, and a hivemind car is given the AV type's values afterwards (`driver_traits.apply_av`). For a
hivemind car SUMO's rule therefore still has the draw's figure: 2.94 at the median, 2.2 to 3.9 for nine cars in
ten, and under the AV type's 3.46 for five cars in six. Measured in SUMO itself (a car at 62 mph and 0.4 s behind
one at 37 mph that wants its lane): 73.9 m of road for a type made at 1.5 and 2.0 m/s²; 84.9 m for a type made at
1.2 and 1.8 and set to 1.5 and 2.0 afterwards, where the rule with 1.2 and 1.8 says 84.8; 52.8 m for one made at
2.0 and 3.5.

So for five helpers in six v8-first's legal speed was too fast, by more the larger the speed difference, and SUMO went on
blocking until the difference had all but gone. While the asking car is free to keep its speed that only delays
the change. Once SUMO slows the asking car for its lane's end the difference never goes, and the two stand.

The event with three cars in SUMO itself (`tests/test_sumo_merge.py`, `_ramp_mates`: the asking car on the middle
lane at 47 mph with 143 m of lane left, a car beside it on the lane it wants, its mate 20 m behind on that lane,
made at 0.9 and 1.3 m/s² and set to the AV type's values; one car in thirty is made gentler than that): with
`av-v8-ahead`'s pact the asking car stands and the mate is down to 6 mph, as with v8-first's. With a mate made
as the AV type the asking car is in after 4.4 s and nobody is under 33 mph. A mate of the median draw stands the
same way when the car beside is faster and it is 22 m behind.

**Two rules for it**, each `av-v8-ahead` with one setting more, and the two together:

- `MergePactOwn`, arm `av-v8`: the legal speed is worked out with the car's own figure, read from the type it
  was made with (`_own_k`: the part of the car's type name before '@'). This is the rule of section 3 as SUMO
  applies it; a car made to brake harder than the AV type now slows less than before, the others more.
- `MergePactPace`, arm `av-v8-pace`: a car that yields within 60 m behind the asking car goes no faster than it
  (while the asking car does at least 18 mph; in a queue the legal speed alone holds). The room it holds does not
  shrink while something else still blocks the asking car, whatever the figure.
- `MergePactOwnPace`, arm `av-v8-own-pace`: both.

In the three-car test the asking car is in after 4.4, 4.3 and 4.3 s and nobody is under 33 mph.

Ten seeds of each in the view's traffic (recordings in the cloud, the machine of `av-v8-ahead`'s ten above; ten
seeds do not rank builds, they show whether the event is gone and whether something else got worse):

| Ten seeds, 600 cars, 50% | `av-v8-ahead` | `av-v8` | `av-v8-pace` | `av-v8-own-pace` |
| --- | --- | --- | --- | --- |
| Full stops | 36 | 15 | 24 | 23 |
| a seed | 0, 24, 5, 1, 2, 0, 1, 2, 0, 1 | 1, 3, 0, 1, 0, 3, 0, 7, 0, 0 | 7, 0, 3, 3, 0, 1, 8, 0, 0, 2 | 0, 0, 0, 0, 0, 4, 16, 0, 0, 3 |
| at the I-10 lane drop | 4 | **0** | **0** | **0** |
| on the five-lane loops; at zipper merges; elsewhere | 24; 7; 1 | 12; 3; 0 | 10; 9; 5 | 5; 4; 14 |
| hivemind car, road ahead open | 9 | 8 | 8 | 8 |
| Car-seconds under 5 mph | 818 | 248 | 322 | 386 |
| Mean speed, hivemind / regular cars | 54.12 / 55.86 mph | 54.17 / 55.86 mph | 54.21 / 55.93 mph | 54.12 / 55.84 mph |
| Steps in which a car eased off for a pact | 168,559 | 156,915 | 201,284 | 199,866 |
| Collisions | 0 | 0 | 0 | 0 |

In these ten seeds there is no full stop at the I-10 lane's end with any of the three, and 2 car-seconds under
5 mph on its roads with the car's own figure, where `av-v8-ahead` has 85, v8-first 1,824 and v7 10,439 (thirty seeds,
below, have stops there again, from other causes). With the car's own figure the cars ease off in fewer steps than before (a car made to brake harder than
the AV type was being slowed more than SUMO asked), with the pace rule in a fifth more. Speeds are not lower. The
totals (15, 24, 23) do not rank the three: one jam of 16 behind a regular car is most of the last column, as one
of 23 is most of `av-v8-ahead`'s. The hivemind stops with the road ahead open are as many as before, 8 against 9
in each, and they are elsewhere:

- **The end of the east five-lane loop** (`w9000000004`, lane 3; 5 of the 8 under `av-v8`, 1 of the 9 under
  `av-v8-ahead`; in the twenty seeds after these ten it is 4 jams against 3, so the ten were chance). One event each time, read from the frames: a hivemind car
  two lanes left of the lanes its route needs begins to change about 700 m before the split, as SUMO's driver
  does. A regular car is 10 to 30 m behind it on the next lane, or beside it, and slows in step with it from 60
  mph to a stand; no hivemind car is in the way. It is section 7's second cause: a regular car cannot be
  asked, and dropping back from it (correction 1) was no gain over thirty seeds. What would reach it is the
  hivemind car changing lane earlier, where there is room (`traffic/sumo_lanes.py` has such a layer; it asks
  SUMO for the change, which the rules of this note do not, and it was not tried here).
- **The approach lanes of the zipper merges** (`w113403571_0`, `w399273685_1`): SUMO's emergency braking of
  limit 10.

**Thirty seeds of the three** (tag `v8-jams-30d`, commit d6a7ade, the PC, the same thirty seeds as above; 120
runs, 0 collisions, 0 teleports; `av-v8-ahead` repeats its thirty of the table above run for run, and the first
ten seeds of each are the cloud's ten):

| thirty seeds, 540 counted minutes | `av-v8-ahead` | `av-v8` | `av-v8-pace` | `av-v8-own-pace` |
| --- | --- | --- | --- | --- |
| Full stops | 67 | 55 | 61 | 51 |
| a seed: median, least to most | 1, 0 to 24 | 0.5, 0 to 10 | 1, 0 to 9 | 1, 0 to 16 |
| seeds without a full stop; with two or fewer | 9; 24 | 15; 22 | 9; 20 | 14; 24 |
| hivemind car, road ahead open | 24 | 18 | 27 | 17 |
| hivemind car in a queue behind a hivemind car | 10 | 4 | 8 | 14 |
| hivemind car in a queue behind a regular car | 4 | 10 | 0 | 5 |
| regular car | 29 | 23 | 26 | 15 |
| Jams | 34 | 22 | 38 | 24 |
| of 5 stops or more; the largest | 2; 23 | 4; 10 | 2; 7 | 2; 16 |
| begun by a hivemind car: jams, stops in them | 23, 33 | 18, 45 | 27, 48 | 14, 37 |
| begun by a regular car: jams, stops in them | 11, 34 | 4, 10 | 11, 13 | 10, 14 |
| at the I-10 lane drop: jams, stops in them | 9, 10 | 4, 11 | 6, 6 | 2, 2 |
| of those, begun by a hivemind car | 4, 4 | 3, 10 | 2, 2 | 0, 0 |
| at the end of the east five-lane loop: jams, stops in them | 4, 32 | 9, 26 | 6, 21 | 5, 11 |
| on the approach lanes of the zipper merges: jams, stops in them | 7, 9 | 5, 6 | 12, 17 | 4, 8 |
| Splits missed by hivemind cars (the whole run) | 223 | **172** | 170 | 175 |
| Seconds stood, hivemind / regular cars | 190 / 185 | 112 / 82 | 122 / 60 | 147 / 77 |
| Hard brakes over 3 m/s², hivemind / regular cars | 1,458 / 2,790 | 1,502 / 2,878 | 1,375 / 2,952 | 1,265 / 2,870 |
| Distance, hivemind / regular cars | 235,121 / 242,311 km | 235,171 / 242,125 km | 235,187 / 242,353 km | 235,182 / 242,221 km |
| Steps in which a car eased off for a pact | 499,595 | 478,329 | 611,229 | 602,972 |
| Collisions, teleports | 0 | 0 | 0 | 0 |

Seeds drawn again (20,000 draws, the ratio of the totals, 95% of the draws), the car's own figure against
`av-v8-ahead`: full stops x 0.82 (0.35 to 2.02), jams x 0.65 (0.37 to 1.07), hivemind stops with the road open
x 0.75 (0.41 to 1.30). **Thirty seeds do not tell the three from `av-v8-ahead` by their stops, or from one
another**: 51 to 67 full stops in nine hours of traffic is what each of the four has. The pace rule alone has more
jams than the car's own figure (x 1.73, 1.04 to 3.00), and the two together are the car's own figure again (full
stops x 0.93, 0.35 to 2.36). What thirty seeds do tell: **hivemind cars miss fewer of their splits**, 172 against
223 with the car's own figure (x 0.77, 0.66 to 0.90; fewer in 21 seeds, more in 7), and as many fewer with the
pace rule or with both. That fits a change that goes through sooner; it was not traced. Distance, hard braking
and the steps eased are level.

**The ten seeds' reading of the I-10 lane drop did not hold.** Ten seeds had no full stop there with any of the
three. Thirty have 4 jams with 11 stops with the car's own figure, where `av-v8-ahead` has 9 jams with 10: fewer
jams, one of them of 8 cars. A hivemind car came to a stand at the end of the dead-end lane with the road ahead
open three times (seeds 11, 14 and 15), where `av-v8-ahead` has four (seeds 5, 8, 10 and 25; 5 and 10 are the
event above, which does not come back). The three were replayed in the cloud, where those seeds count what they
count on the PC, and read from the frames and SUMO's state each step:

- **Seeds 11 and 15: a regular car is passing the ramp car while its lane runs out.** The regular car is on the
  through lane, 12 to 20 mph faster, and cannot be asked. When it is past, the ramp car has 140 m of lane left
  and SUMO is braking it for the lane's end at 2 m/s². The next hivemind car on the through lane, 50 to 60 m
  back and 20 mph faster by now, yields and eases off at the pact's 2 m/s². That is the rate at which the ramp
  car is losing speed, so the difference between the two does not close, SUMO goes on calling the change blocked
  by the car behind, and the ramp car stands at the lane's end.
- **Seed 14, the jam of 8: a line of four ramp cars meets a line of five through cars at 65 mph, all hivemind.**
  The first three through cars are beside the ramp cars or too close to slow in time and go by first, as the
  rule has it. The fourth and fifth begin to yield to the second ramp car, 34 and 59 m ahead of them. Within
  two seconds the third and fourth ramp cars come onto the road beside them, each the nearest asking car in its
  turn, and for a car beside it a through car goes by first. **A car has one pact, with the nearest asking car,
  and a new nearest car replaces it**: the room the two were making for the second ramp car is given up (the
  fifth car's pact changes asking car seven times in twelve seconds). When the line is past, the first ramp car
  is 140 m from its lane's end and what follows is seeds 11 and 15 again.

What the three share is their last ten seconds: **once SUMO brakes a car for the end of its lane, a car behind
it that may ease off at no more than 2 m/s² cannot fall back from it**, and the two reach a crawl side by side.
Up to that point the rules do their work; what is left are the times when the lane beside the ramp car is taken
until that point by cars that cannot be asked, or that go by. Not corrected here: a car that yields harder near a
lane's end is a change to what the pact may ask of a car, and a pact that keeps a yield when a nearer car asks
was tried and is not a gain (next paragraph).

**A pact that keeps its yields: tried in a copy outside the tree, not taken.** The rule: a yield stands for as long
as the car is behind the car it yielded to, whichever car is the nearest; a car may hold several and keeps to the
lowest of their speeds (a unit test with two asking cars; with the setting off the arm above is the same run, every
frame of seed 8). On the event it was written for it works: seed 14 run again with the setting switched on four
seconds before the two lines meet, the same run to that moment frame for frame, has no full stop where eight cars
stopped. All four ramp cars are in the through lane 18 s after the first came onto the road, and the slowest of the
nine cars is at 17 mph. Over the ten seeds it is not a gain: 26 full stops against 15 (by seed 1, 2, 0, 10, 2, 1, 0,
1, 1, 8 against 1, 3, 0, 1, 0, 3, 0, 7, 0, 0), 6 of them at the I-10 lane drop where the ten seeds without it have
none; 1,732 yields kept among 21,644; mean speeds the same (54.2 and 55.9 mph); 0 collisions. Ten seeds do not rank
two builds, and most of the difference is jams of the kinds above that fall in other seeds. One stand is the rule's
own (seed 10, minute 2:09 to 2:24): two ramp cars are blocked from the middle lane and slow to a stand; a through
car that yielded to them from 100 m back eases off all the way down from 58 mph, and when it is beside them at 9
mph, where the rule above takes the nearest asking car and goes by, it goes on yielding and stands with the road
ahead open; the car behind it stands too. So the two faults are the two sides of one decision: going by a car that
asks strands it (the rule dropped above, correction 5 of the candidate, the line of seed 14), and yielding on to a
car that is losing speed takes the through lane down with it. What tells the two apart at the moment of deciding,
whether the asking car will still be moving when the room is there, was not found here.

**The dense check of the three** (tags `v8-own-dense` and `v8-own-1400`, commit d6a7ade, the PC; 2,000 and 1,400
cars, 80%, seeds 1 to 3, beside the cells of v8-first and `av-v8-ahead` on the same seeds from the check above; 18
runs, 0 collisions, 0 teleports, strict check without problems):

| 2,000 cars | v8-first | `av-v8-ahead` | `av-v8` | `av-v8-pace` | `av-v8-own-pace` | `av-v8` against v8-first, by seed |
| --- | --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 29,628 km | 30,109 km | 29,264 km | 29,136 km | 29,820 km | -1.2% (-2.5, +5.8, -6.0) |
| Share of time standing | 21.3% | 21.8% | 22.9% | 23.6% | 22.3% | higher in two seeds, lower in one |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.642 | 0.647 | 0.643 | 0.608 | 0.621 | +0.1% (-0.3, -3.5, +3.8) |
| Hard brakes over 4.5 m/s² per 1,000 km | 32.4 | 32.0 | 32.4 | 31.0 | 34.0 | level |
| Jerk over 10 m/s³ per 1,000 car-steps | 8.71 | 8.93 | 8.68 | 8.81 | 9.00 | -0.3% |
| Fuel per 100 km | 9.53 l | 9.47 l | 9.60 l | 9.65 l | 9.52 l | +0.8% |
| Missed splits per 100 scored legs, regular cars | 3.14 | 4.42 | 4.87 | 4.35 | 4.45 | 3.6, 5.1, 5.9 against 3.1, 3.0, 3.3 |
| the same per 100 legs of the measured window | 7.4 | 10.5 | 10.6 | 10.3 | 9.1 | 9.2, 9.8, 12.6 against 5.5, 10.0, 6.8 |
| Cars per hour through the I-10 eastbound lane drop | 1,869 | 1,737 | 1,735 | 1,733 | 1,793 | -7% (-13, +7, -13) |

| 1,400 cars | v8-first | `av-v8-ahead` | `av-v8` | `av-v8-pace` | `av-v8-own-pace` | `av-v8` against v8-first, by seed |
| --- | --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 30,146 km | 30,895 km | 30,374 km | 30,119 km | 30,761 km | +0.8% (+5.5, +2.0, -4.8) |
| Share of time standing | 12.1% | 11.7% | 11.4% | 12.9% | 11.6% | lower in two seeds, higher in one |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.371 | 0.354 | 0.388 | 0.407 | 0.357 | +4.4% (+5.1, -2.8, +10.6) |
| Hard brakes over 4.5 m/s² per 1,000 km | 23.0 | 19.7 | 22.7 | 23.9 | 25.0 | level |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.16 | 7.10 | 7.43 | 7.33 | 7.32 | +3.8% |
| Fuel per 100 km | 8.17 l | 8.10 l | 8.14 l | 8.21 l | 8.13 l | -0.4% |
| Missed splits per 100 scored legs, regular cars | 1.69 | 1.49 | 1.70 | 2.66 | 1.66 | 0.6, 2.2, 2.3 against 1.3, 2.4, 1.4 |
| the same per 100 legs of the measured window | 3.4 | 2.8 | 3.1 | 4.6 | 3.6 | |
| Cars per hour through the I-10 eastbound lane drop | 1,794 | 1,731 | 1,810 | 1,739 | 1,795 | +0.9% |

By the bar of the check above (against v8-first on the same seeds: mean distance not more than 2% lower and not lower
in every seed, hard brakes over 3 m/s² not more than 5% higher in every seed, time standing not higher in every
seed, 0 collisions) the car's own figure passes at both densities and so do the two rules together; the pace
rule alone does not (more time standing than v8-first in every seed at 2,000 cars). The car's own figure passes
without room to spare at 2,000 cars: 1.2% less distance than v8-first and 2.8% less than `av-v8-ahead`, more time
standing in two seeds of three, where single seeds differ by 6% either way. By the rule set before its thirty
seeds (full stops and hivemind stops with the road open not above `av-v8-ahead`'s, no more jams begun by a
hivemind car at the I-10 lane drop, this bar passed) **the car's own figure, arm `av-v8`, is release v8**,
ahead of `av-v8-ahead`: one more cause removed that is shown in SUMO itself, a quarter fewer splits
missed by hivemind cars over thirty seeds, and nothing that thirty seeds or this check tell apart in stops,
distance or braking.

Regular cars' missed splits at 2,000 cars read as they did for asking ahead of time: each of the five corrected
variants is above v8-first's three cells (8.8 to 10.6 per 100 legs of the window against 7.4; v7 9.4) and passes 4 to
7% fewer cars through the lane drop. All five are set against the same three cells of v8-first, and the cloud's two
further runs of v8-first are higher than those three (7.4 and 10.1). Whether v8 as first checked is better here than
the corrected builds or its three cells were light ones, three seeds do not say. Ten seeds of v7, v8-first and
`av-v8` at 2,000 cars are the check for it:

**Ten seeds at 2,000 cars** (tag `v8-dense-10`, commit d6a7ade, the PC: `av-v7`, v8-first and release v8, seeds 1
to 10, 80%, 40 minutes with the last 20 measured; 30 runs, 0 collisions, 0 teleports, strict check without
problems; seeds 1 to 3 repeat the cells of the checks above in every field). Means of ten seeds; a range is the
ratio of the two means with the seeds drawn again 20,000 times, 95% of the draws; in brackets after a rate, the
number of missed splits:

| 2,000 cars, ten seeds | v7 | v8-first | release v8 | release v8 against v7 | against v8-first |
| --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 27,779 km | 29,711 km | 29,939 km | **+7.8%** (+6.2 to +9.1), every seed | +0.8% (-1.6 to +3.1) |
| Share of time standing | 25.3% | 21.2% | 21.9% | **-13%** (-15 to -12), every seed | +3.0% (-1.4 to +8.2) |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.604 | 0.620 | 0.620 | +2.7% (-3.2 to +8.9), 8 seeds of 10 | 0.0% (-5.3 to +5.1) |
| Hard brakes over 4.5 m/s² per 1,000 km | 45.3 | 34.0 | 33.6 | -26% (-37 to -12), 8 seeds of 10 | -1.1% (-8.6 to +7.7) |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.37 | 8.63 | 8.73 | **+18%** (+16 to +21), every seed | +1.1% (-0.9 to +3.8) |
| Fuel per 100 km | 9.85 l | 9.49 l | 9.47 l | **-3.8%** (-4.4 to -3.1), every seed | -0.2% (-1.3 to +1.0) |
| Cars per hour through the I-10 eastbound lane drop | 1,737 | 1,806 | 1,782 | +2.6% (-3.5 to +8.3) | -1.3% (-7.3 to +4.8) |
| Regular cars' missed splits per 100 scored legs | 3.44 (134) | 3.31 (143) | 4.13 (181) | x 1.20 (0.96 to 1.63), 7 seeds of 10 | x 1.25 (1.00 to 1.51), 8 of 10 |
| the same per 100 legs of the measured window | 8.72 (410) | 8.19 (405) | 9.84 (500) | x 1.13 (0.95 to 1.36), 5 of 10 | x 1.20 (0.96 to 1.50), 7 of 10 |
| per 100 legs begun in the measured window | 7.34 (669) | 6.49 (642) | 7.36 (728) | x 1.00 (0.88 to 1.14) | x 1.13 (0.95 to 1.35) |
| per 100 legs of the whole run | 6.82 (1,553) | 6.35 (1,540) | 6.55 (1,592) | x 0.96 (0.89 to 1.03) | x 1.03 (0.91 to 1.17) |
| Hivemind cars' missed splits per 100 legs of the measured window | 3.34 (731) | 3.35 (772) | 3.26 (771) | x 0.98 (0.83 to 1.17) | x 0.97 (0.85 to 1.13) |
| the same per 100 legs of the whole run | 2.92 (2,871) | 2.53 (2,617) | 2.34 (2,439) | x 0.80 (0.74 to 0.87), every seed | x 0.92 (0.84 to 1.02) |

Against v7, release v8 covers more distance, stands less and uses less fuel in every one of the ten seeds, and
has more jerk in every one. Two readings of the three seeds do not hold: hard brakes over 3 m/s² per car-step,
5% above v7's in three seeds, are 2.7% above over ten and not told apart from v7's; the lane drop's flow, 3.6%
below v7's in three seeds, is 2.6% above and not told apart either. Against v8-first nothing in distance, time
standing, braking, fuel or the lane drop's flow differs (the three seeds' -1.2% of distance is +0.8%).

Regular cars' missed splits are the one thing that leans against the corrections. By each count of the measured
window release v8 has more than v8-first (x 1.13 to x 1.25, the ranges beginning at 0.95 to 1.00): a cost of
the order of a fifth is the likely reading, and ten seeds do not quite establish it. Against v7 it is x 1.00 to
x 1.20 and not told apart; over every leg of the run there is no difference with either. Three seeds had
overstated it (10.6 against 7.4 per 100 legs of the window): v8-first's three cells were light ones (5.5, 10.0
and 6.8, where its ten seeds average 8.2). Hivemind cars miss a fifth fewer splits than with v7 over the whole
run, in every seed.

**What a missed split is at 2,000 cars: a car that stood beside a queue.** The count is a count of stands. A
split is counted as missed when a car is under 1 m/s within 100 m of the end of a lane that does not lead to its
route's next road (`LATE_M`, `LATE_MPS` in `traffic/goal_legs.py`); the car is then sent on by that lane and
finds another way to the same goal. A car is never driven past its exit: SUMO brakes it for the end of its lane,
and the other kind the code knows (a car on a road off its plan) does not occur with these arms. So the question
is not whether the cars stood but what they stood beside.

Four runs with a log around `GoalLegs` (scratch, not in the tree: at each missed split the cars on the car's own
lane and on the lane it needed, from 60 m behind it to 120 m ahead, and the car's own speed over the half minute
before): `av-v7` and release v8, seeds 2 and 3, 2,000 cars, 80%, in the cloud on commit b06a27e's code (at this
density the cloud's runs are not the PC's runs of those seeds; 0 collisions and 0 teleports in the two that ran to
the end; the two of release v8 were cut off by a restart of the machine, their logs ending at minutes 38.9 and
39.5, so all four are counted from minute 20 to minute 38.8). Missed splits of that window, the two seeds together:

| | v7: hivemind cars | regular cars | v8: hivemind cars | regular cars |
| --- | --- | --- | --- | --- |
| Missed splits | 325 | 180 | 304 | 174 |
| at the end of `w519326495`; of `w969805084`; elsewhere | 131; 76; 118 | 61; 84; 35 | 160; 41; 103 | 87; 63; 24 |
| The lane the car needed, within 30 m of it: standing (under 2 m/s) | 278 (86%) | 166 (92%) | 251 (83%) | 151 (87%) |
| crawling (2 to 5 m/s) | 33 (10%) | 9 (5%) | 43 (14%) | 20 (11%) |
| moving (over 5 m/s) | 11 (3%) | 5 (3%) | 6 (2%) | 3 (2%) |
| empty | 3 (1%) | 0 (0%) | 4 (1%) | 0 (0%) |
| The car had been over 10 m/s in the half minute before | 306 (94%) | 169 (94%) | 280 (92%) | 169 (97%) |
| It stood first in its lane (no standing car within 20 m ahead of it) | 220 (68%) | 164 (91%) | 251 (83%) | 150 (86%) |
| The queue also stood 35 to 60 m behind it | 211 (65%) | 140 (78%) | 168 (55%) | 114 (66%) |
| Hivemind cars among the cars beside it | 75% | 80% | 70% | 72% |

- **Beside a queue.** In 96% of v7's missed splits and 97% of release v8's, the cars within 30 m of the car on
  the lane it needed were standing or crawling (under 5 m/s on average; under 2 m/s in 86 to 91% of those). The
  car came up its own, freer lane at speed (94% had been over 10 m/s in the half minute before), past cars that
  were already standing (in 59 to 70% the queue also stood 35 to 60 m behind it), and SUMO braked it to a stand
  for the end of its lane, usually as the first car of that lane. There is no moving gap to be had, the pact
  slows nobody under 3 m/s, and nothing in v8 acts here.
- **Beside moving traffic.** 16 of v7's 505, typically a line of hivemind cars passing at 20 to 30 mph and 14 m
  apart: the stop the pact was built for. Release v8 has 9 of 478. Before the queues have filled it is a larger
  part: from minute 5 to minute 20 of the same runs, 37 of v7's 315 missed splits and 7 of release v8's 269.
- **Where.** 70% (v7) and 73% (release v8) are at the two short exits named above: the left lane of the
  three-lane road that ends in `w519326495` (its two right lanes are the queue for the I-10 eastbound mainline
  and its lane drop; the left lane leaves for another road), and the end of `w969805084` at n92.
- **Who.** 64% of the cars are hivemind cars, which are 80% of the fleet; of the cars beside them, 70 to 80%
  are hivemind cars.

So the part of the missed splits that is a merge failed at speed is small at this density, 53 of v7's 820 from
minute 5 on, and release v8 takes most of it away (16 of 747). The rest is a car beside a queue that is there
because more cars want the exit than it passes. That is why the corrections do not lower the count at 2,000 cars
(505 and 478 in the window of these four runs), and why the count follows the queue: at 1,400 cars, where the
queues are short, v8 has fewer missed splits of regular cars than v7 (1.7 against 2.7 per 100 scored legs).
What would act on it is outside this release: a shorter queue, cars that take their lane before the queue's end,
or cars in the queue that let a car in. The last was tried in v5 (`MergeRoomQueue`, not in the tree) and cost
distance and braking for little; the second asks for lane changes or holds a car in the free lane, and was not
tried. A car that misses goes round by the other road, so letting every such car in would lengthen the queue;
whether it would move more cars was not measured.

**The same figure is in every release's car-following.** The IDM uses it for how much room a car wants while it
closes on the car ahead (speed x closing speed / the figure). Every car of the uniform AV type, hivemind or plain
(`av-off`), therefore follows with its own draw's figure: the AV type is uniform in time gap, acceleration,
smallest gap and speed, and not in how hard it reacts to closing on a car, where five cars in six react more than
the AV type's values say. A seed's cars carry the same draws in every arm, so differences between arms are not
touched by it; the AV arms' own numbers are those of this type as it runs. It is not changed here: that would
move every arm's cells (a new baseline).

**The release.** The car's own figure, arm `av-v8`, is release v8. `av-v8-first`, `av-v8-room` and `av-v8-ahead`
(the steps to it) and `av-v8-pace`, `av-v8-own-pace` and `av-v8-next` (measured and left out) stay in the tree so
that the tables of this note can be run again. None of them is a release.

**The release arm repeats the measured cells.** The tables above were measured under the arm's earlier name,
`av-v8-own` (commit d6a7ade). On the released code (08ead33, the PC) `av-v8` gives the same runs car for car:
thirty seeds of the view's traffic (tag `v8-release-30`) equal those of `v8-jams-30d` in every field of every
seed (55 full stops, 22 jams, 18 hivemind stops with the road open), and three seeds at 2,000 cars (tag
`v8-release-dense`) give `legs.csv` and `cars.csv` identical byte for byte to `v8-own-dense` (28,380.47,
29,060.47 and 30,350.48 km). The release smoke on 08ead33 (tag `smoke-v8-08ead33`): 29 cells, 0 collisions, 0
teleports, strict check 0 problems, 0 flags. Of release v8's 55 full stops over thirty seeds, 15 are at a lane
change the car could not make, 5 at a zipper merge and 35 elsewhere; against v7 the count is x 0.032 (0.017 to
0.050 with the seeds drawn again). At 1,400 cars hard brakes over 4.5 m/s² per 1,000 km are 22.7 against v7's
49.0 (three seeds, lower in each).

**Where the higher jerk comes from: the cars' own commands, at speed.** The count is of car-steps in which a car's
acceleration changed by more than 1 m/s² within the 0.1 s step (`traffic/car_ledger.py`). Over the ten seeds it is the
hivemind cars' count that rises (8.42 to 10.14 per 1,000 car-steps, +20%, every seed); regular cars' does not (3.19 to
3.09). Seeds 1 to 3 of the ten were run again on the released code with a logger outside the tree that writes, for
every counted car-step, what was commanding the car in that step and in the step before (2,000 cars, `av-v7` and
`av-v8`, the measured half; in each of the six cells the logged count equals the ledger's and `legs.csv` is identical
byte for byte to the measured cell; 0 collisions). There v7 has 7.59 and release v8 8.68 counted car-steps per 1,000
(+1.09, +14%; +12.6%, +17.5% and +13.0% by seed):

| Counted car-steps per 1,000 car-steps, by what commanded the car | release v8 minus v7 |
| --- | --- |
| The pact or a zipper slot easing the car: the step it starts, the step it ends, the steps between | +0.78 (the pact's starts alone +0.54) |
| The link handing the car back to SUMO's driver | +0.44 |
| A braking command of the link: the step it starts, the steps between | +0.30 |
| SUMO's driver alone, nothing commanded | -0.44 |
| All | +1.09 |

By speed, +0.67 of the +1.09 is above 15 m/s (34 mph), +0.36 between 5 and 15 m/s and +0.06 under 5 m/s: it is made in
moving traffic, not in queues. By road, +0.36 is on the north-east return loop (`w9000000007`) and +0.28 on the
north-west one (`w9000000001`): over half of the rise is on two roads. By car, hivemind cars go from 8.63 to 10.07 and
regular cars from 3.42 to 3.10. Recordings of single merges at 2,000 cars show four shapes behind it:

1. **The first step of a yield.** The pact and the slots wish a speed 0.2 m/s under the car's own from one step to the
   next: 2 m/s² at once, without a ramp. 71% of the pact's counted starts are changes of 1 to 1.5 m/s², a car that was
   gaining a little speed and is told to lose a little.
2. **A wish made in one step and not in the next.** A yielding car that has reached the legal speed is at the edge of
   the rule: it wishes in one step and not in the next, and its acceleration alternates between about +0.9 and -0.6
   m/s² while its speed moves by about 0.1 mph.
3. **The hand-back.** The link lets its braking off to 0 at 4 m/s³ (v7's let-off), and SUMO's driver then takes the
   car at about +1.3 m/s² in one step.
4. **The line that forms behind the merged car.** `ChainFormEase` makes the car that has just merged the head of a
   line (92% of the speed until its follower has closed up): it brakes at about 2.3 m/s² and the car behind copies it,
   a larger change than the yield that let it in.

A yield for a car two lanes away costs the most. Of 62 pact starts sampled from one run of release v8, 30 were for an
asking car two lanes from the yielding car's lane (the lane beyond starts at once, section 4). That car was in the
lane between within 10 s in 2 of the 30, against 20 of the 32 that asked from the next lane, and the yielding car's
median over the following 18 s was 19 counted steps against 5.

**A link that ramps its commands: tried in a copy outside the tree, not taken.** The copy sends a wish as a braking
that grows at 4 m/s³ and, after the let-off, raises its command at 4 m/s³ to +1.5 m/s² before SUMO's driver takes the
car. One seed at 2,000 cars (a cloud run, not one of the PC's cells), v7, release v8 and the copy: jerk 7.37, 9.05 and
6.45 per 1,000 car-steps; distance 28,302, 28,958 and 27,324 km; time standing 22.4%, 23.1% and 26.5%; fuel 9.68, 9.63
and 9.97 l per 100 km; 0 collisions. In the view's traffic over ten seeds the copy has 27 full stops where release v8
has 15 on the same seeds (more in seven seeds, fewer in none; v7 507). So the jerk is the shape of the commands, and
on that seed the ramp takes it below v7's; but a yield that starts gently starts late, and stops that this release
removed come back. Not tried: the first step of a yield left as it is, a wish held over the steps where the rule
flips, and a ramp for the hand-back only.

**Real roads and return loops scored apart.** Of the 29.1 km of road that goals are drawn on, 14.4 km are the model's
return loops: four five-lane roads of 2.8 to 4.3 km (`w9000000001`, `w9000000004`, `w9000000007`, `w9000000012`) and
ten joins of 41 to 99 m, which close the map so that no car leaves it. In a 600-car run 40% of the goals were on them,
and at 2,000 cars they carry 64% of the fleet's car-time and 70% of its distance (56% and 70% at 1,400 cars). Every
fleet-wide figure of this note is therefore mostly traffic on the return loops. The ten seeds at 2,000 cars and the
three at 1,400, `av-v7` and `av-v8`, were run again on the released code (08ead33, the PC) with a scorer outside the
tree. After every step it books the change of each car's row in the sweep's own ledger (car-steps, metres, fuel,
hard-brake steps, jerk steps, standing steps) to the way the car is on, a car inside a junction to the way it came
from, and each missed split of the measured window to the lane the car stood on. In all 26 cells the sums by road
equal the cell's ledger with no car-step left over, `legs.csv` and `cars.csv` are identical byte for byte to the
measured cell of the same seed, and there are 0 collisions and 0 teleports: these are the measured runs, split by
road. Release v8 against v7; ranges as above (the seeds drawn again in pairs, 95% of the draws):

| 2,000 cars, ten seeds | real roads: v7 | v8 | | return loops: v7 | v8 | |
| --- | --- | --- | --- | --- | --- | --- |
| Share of the fleet's car-time, of its distance (v7) | 36%, 30% | | | 64%, 70% | | |
| Distance | 8,244 km | 8,883 km | +7.7% (+6.2 to +9.1), every seed | 19,535 km | 21,057 km | +7.8% (+6.2 to +9.2), every seed |
| Mean speed | 21.1 mph | 22.4 mph | **+6.2%** (+4.6 to +7.5), every seed | 28.6 mph | 31.1 mph | **+8.7%** (+6.6 to +10.7), every seed |
| Share of time standing | 26.2% | 23.5% | -10.3% (-12.4 to -8.0), every seed | 24.8% | 20.9% | -15.5% (-18.7 to -12.0), every seed |
| Fuel per 100 km | 10.91 l | 10.45 l | -4.2% (-5.1 to -3.2), every seed | 9.39 l | 9.05 l | -3.6% (-4.4 to -2.7), every seed |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.516 | 0.406 | **-21.3%** (-30.3 to -10.0), 9 seeds of 10 | 0.654 | 0.745 | **+14.0%** (+4.1 to +23.6), 8 seeds of 10 |
| Hard brakes over 4.5 m/s² per 1,000 km | 120.8 | 64.3 | **-46.8%** (-56.4 to -34.3), every seed | 13.4 | 20.7 | **+53.7%** (+24.8 to +93.3), 9 seeds of 10 |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.40 | 8.45 | +14.1% (+11.0 to +17.6), every seed | 7.36 | 8.90 | +20.9% (+18.2 to +23.5), every seed |
| Missed splits of the measured window, a run | 236.8 | 236.4 | -0.2% (-9.3 to +10.1) | 9.6 | 10.9 | +13.5% (-28.4 to +53.7) |
| the same per 1,000 km | 28.72 | 26.61 | -7.3% (-15.8 to +2.0) | 0.49 | 0.52 | +5.3% (-32.8 to +41.5) |

| 1,400 cars, three seeds | real roads: v7 | v8 | | return loops: v7 | v8 | |
| --- | --- | --- | --- | --- | --- | --- |
| Share of the fleet's car-time, of its distance (v7) | 44%, 30% | | | 56%, 70% | | |
| Distance | 7,714 km | 9,020 km | +16.9% (+11.9 to +21.1), every seed | 18,321 km | 21,355 km | +16.6% (+11.6 to +21.9), every seed |
| Mean speed | 23.6 mph | 26.2 mph | **+10.9%** (+6.8 to +15.9), every seed | 43.2 mph | 52.5 mph | **+21.6%** (+8.8 to +35.5), every seed |
| Share of time standing | 23.0% | 18.6% | -19.4% (-28.5 to -14.0), every seed | 12.6% | 5.3% | -58.2% (-85.9 to -32.8), every seed |
| Fuel per 100 km | 10.05 l | 9.25 l | -8.0% (-9.9 to -6.0), every seed | 8.09 l | 7.67 l | -5.1% (-8.0 to -2.0), every seed |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.639 | 0.445 | **-30.3%** (-39.0 to -24.2), every seed | 0.557 | 0.339 | **-39.2%** (-62.0 to -17.0), every seed |
| Hard brakes over 4.5 m/s² per 1,000 km | 149.1 | 52.6 | **-64.7%** (-67.7 to -56.8), every seed | 6.5 | 10.1 | +53.5% (-2.9 to +150.5) |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.41 | 7.87 | +6.1% (+2.1 to +15.1), every seed | 6.88 | 7.06 | +2.6% (-7.9 to +16.8) |
| Missed splits of the measured window, a run | 106.3 | 91.7 | -13.8% (-64.9 to +20.4) | 6.3 | 1.0 | -84.2% (-100.0 to -50.0), every seed |
| the same per 1,000 km | 13.78 | 10.16 | -26.3% (-68.6 to -0.6), every seed | 0.35 | 0.05 | -86.5% (-100.0 to -55.2), every seed |

- **Distance cannot differ by road.** Cars circulate, so the loops have 70% of the distance in every cell and the
  change on any group of roads is the fleet's. What a group of roads shows on its own is speed (its distance over the
  car-time spent on it) and time standing.
- **The gains are not made on the loops alone.** On the real roads release v8 is faster (+6.2%, +4.6 to +7.5), stands
  less and uses less fuel per km than v7 in every one of the ten seeds. The gain in speed is smaller there than on the
  loops (+8.7%), and more so at 1,400 cars (+11% against +22%).
- **Hard brakes are two opposite results.** Fleet-wide, hard brakes over 3 m/s² per car-step were not told apart from
  v7's (+2.7%, -3.2 to +8.9). On the real roads they are a fifth fewer (-21%, -30 to -10; nine seeds of ten) and those
  over 4.5 m/s² are nearly halved per km (-47%, every seed). On the return loops there are more of both: +14% (+4 to
  +24) and +54% per km (+25 to +93; nine seeds of ten), from a low level (13.4 to 20.7 per 1,000 km, where the real
  roads have 120.8 to 64.3). At 1,400 cars hard brakes over 3 m/s² are fewer on both (-30% and -39%, every seed of
  three).
- **Jerk is higher on both**: +14% on the real roads and +21% on the loops, every seed, in line with the split by
  cause above.
- **Missed splits are a real-road count, and do not differ.** 96% of them are on real roads (236.8 of v7's 246.4 a
  run). Release v8 has 236.4 there (-0.2%, -9.3 to +10.1), and 7% fewer per km, not told apart (-15.8 to +2.0).
  Regular cars' on the real roads lean higher a run (92.7 against 86.1, +7.7%, +0.1 to +16.2; seven seeds of ten) and
  do not differ per km (-1.1%, -8.8 to +7.5). The first five seeds alone had said 12.5% more a run on real roads, more
  in all five; ten do not.
- **What this does not show.** The loops are still in the traffic: cars reach the real roads from them, and four goals
  in ten are on them. Runs with goals on real roads only were not made. Why release v8 brakes hard more often on the
  loops was not traced; the split of jerk by cause puts the commands' cost at speed and on the loops.

## 10. Limits

1. **Where it was measured.** The stop counts are from the 3D view's traffic, where regular cars drive random
   routes without goals, at 600 cars and 50% share. Stops come in jams: with v8-first one seed in five carried
   most of them, with release v8 a seed has none or a dozen. Quote thirty seeds (section 9: ten could not rank two
   builds). The sweep's traffic is covered at 2,000 cars (ten seeds) and 1,400 cars (three), 80% share, by
   distance, standing and braking, not by stop counts.
2. **One place carried most of v7's stops and nearly all of v8-first's**, and its shape is partly the model's:
   the Grand Ave exit lane is a dead end only because exits leave the looped model. On a road without such a
   funnel v7 already stopped rarely.
3. **A car that does come to a stand is not helped, and the car that lets it in can still stop.** Beside traffic
   at 62 mph a standing car needs about 235 m; no car within reach can yield for that, so they go by and the
   standing car waits for a natural gap, as in v7. And a helper that keeps to the legal speed behind a car that
   never takes the gap slows to a stand with it (section 7, cause 1). The rules' whole effect is that fewer cars
   get that far. With release v8 this is what is left at the I-10 lane's end: three stands begun by a hivemind
   car in nine hours of traffic (section 9).
4. **Regular cars behind the asking car cannot be asked.** With a low hivemind share the rules have fewer cars to
   work with; shares under 50% were not measured. A regular car that paces a hivemind car which needs its lane is
   not moved by anything here: at the end of the east five-lane loop that is 9 jams and 26 stops over thirty
   seeds with release v8, its largest group.
5. **Nobody is sped up** (section 4), so a ramp car still merges at its own speed and the through cars slow for
   it: by a few mph from far back, down to its speed when close.
6. **The pact also answers route wishes kilometres before a lane ends**, where the change is not yet urgent. It
   cost no distance where measured; it is not limited by distance to the lane's end.
7. **The hivemind arm's cells change.** `av-v8` is a new arm; `av-v7` and every older arm are untouched, so their
   cells stay comparable with earlier releases.
8. **Jerk at 2,000 cars.** Jerk over 10 m/s³ per car-step is 18% above v7's with release v8, in every one of ten seeds
   (17% with v8-first); at 1,400 cars it is within 5% (three seeds). It is made by the hivemind cars' own commands at
   speed (the first step of a yield, a wish made in one step and not in the next, the link's hand-back, the line
   forming behind a merged car), +14% on the real roads and +21% on the return loops; a link that ramps its commands
   took it away on one seed and brought full stops back, and is not in the release (section 9). Hard brakes over 3
   m/s² per car-step, 5% above v7's in three seeds, are 2.7% above over ten and not told apart from v7's fleet-wide (a
   fifth fewer on the real roads, 14% more on the return loops), and the hardest (over 4.5 m/s²) are a quarter fewer
   per km (section 9).
9. **Causes 2 to 4 of section 7 are still in release v8.** Of the five corrections for causes 2 to 5, the room for
   a regular car (cause 5) is a gain over thirty seeds and is in the release; the other four, each alone, add
   nothing (section 9) and are not.
10. **SUMO's emergency braking on zipper approach lanes** (a lane change that finishes at the junction) is in
    every arm. Holding the lane before zipper junctions, as release v6 does before ten other junctions, would
    change every arm's baseline; it was not tried.
11. **SUMO's braking figure for a car is the one it was made with** (section 9). v8-first worked the speed a car
    keeps to behind a merging car out with the AV type's figure, too fast for five hivemind cars in six; release
    v8 reads each car's own. A hivemind car still stands at the I-10 lane's end three times in nine hours of
    traffic, from other causes.
12. **The uniform AV type is not uniform in one term of SUMO's car-following**, for the same reason, in every arm
    of every release since v2 (section 9). Differences between arms are not touched by it; a text that describes
    the AV type by its acceleration and braking should say so. Not changed here: it would move every arm's cells.
13. **Regular cars' missed splits at 2,000 cars are not below v7's with release v8**, and may be above: over ten
    seeds 9.8 per 100 legs of the measured window against 8.7 (x 1.13, 0.95 to 1.36), against v8-first's 8.2
    x 1.20 (0.96 to 1.50); no difference over every leg of the run. A missed split there is a car that stood
    beside a queue in the lane it needed (section 9), which the rules of this release do not act on.
14. **Fleet-wide figures are mostly traffic on the return loops** (64% of the car-time and 70% of the distance at
    2,000 cars), in this note and in every release's guide. Release v8's gains over v7 hold on the real roads alone
    (section 9); hard brakes and the size of the gain in speed read differently by road. The scorer that splits a run
    by road is not in the tree, a real-road figure still comes from traffic that the loops feed, and runs with goals
    on real roads only were not made.
