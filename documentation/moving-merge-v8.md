# Merging while moving: why cars stopped to merge, and release v8's two rules (December 17, 2026)

The note behind `traffic/sumo_merge.py` and arm `av-v8`. The how-to is [release-v8.md](release-v8.md).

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

600 cars, 50% share, 20 minutes, counted after 2 minutes, release v7's layers against v8's on the same commit.

| | v7, seed 1 | v8, seed 1 | v7, seed 2 | v8, seed 2 |
| --- | --- | --- | --- | --- |
| Full stops | 41 | **15** | 65 | **4** |
| of them hivemind cars | 34 | 9 | 51 | 2 |
| at the I-10 eastbound ramp and lane drop | 31 | 2 | 54 | 1 |
| at zipper merges | 9 | 0 | 7 | 0 |
| Cars that fell under 5 mph | 68 | 48 | 88 | 17 |
| Seconds stood, all cars | 338 | 54 | 1,379 | 10 |
| Hard brakes over 3 m/s², hivemind cars | 103 | 73 | 106 | 36 |
| Hard brakes over 4.5 m/s², hivemind cars | 67 | 40 | 72 | 11 |
| Hard brakes over 3 m/s², regular cars | 102 | 78 | 66 | 78 |
| Distance, hivemind cars | 7,831 km | 7,784 km | 7,800 km | 7,811 km |
| Distance, regular cars | 8,113 km | 8,110 km | 8,085 km | 8,133 km |
| Hivemind cars' missed splits | 17 | 12 | 17 | 6 |
| Collisions | 0 | 0 | 0 | 0 |

Both seeds together: full stops 106 to 19, seconds stood 1,717 to 64, hivemind hard brakes over 3 m/s² 209 to 109 and
over 4.5 m/s² 139 to 51, distance within 0.6% either way.

**The two seeds differ by a factor of four under v8 (15 and 4), and that is spread, not a trend.** Once the ramp no
longer produces stops every minute, what is left are rare events that each stop several cars. v8's 15 in seed 1
are: 4 at the zipper n129 in the first seconds after the warm-up (v7 has the same 4); a regular car that stood at
the end of another dropping lane (`w119052435`) and the four cars, three of them regular, that stopped behind it;
three stops of two hivemind cars whose route asked for two lanes within 70 m of the end of I-110 north; and three
more, two of them at the I-10 ramp. An earlier 20-minute run of v8 on seed 1, on a build that differed only in how
long a shortened time gap is held, counted 3.

### Denser traffic

The sweep's own traffic (every car has goals), 1,400 cars, 80% share, seed 1, 30 minutes measured from minute 10,
plain automated cars, v7 and v8 on identical traffic. **One seed, in the cloud**: an indication, not a result. The
three-seed runs at 1,400 and 2,000 cars are the check to wait for (see the pull request).

| | plain AVs (`av-off`) | v7 | v8 | v8 against v7 |
| --- | --- | --- | --- | --- |
| Collisions, teleports | 0 | 0 | 0 | |
| Distance, whole fleet | 19,295 km | 25,908 km | 29,429 km | **+13.6%** |
| Mean speed | 25.7 mph | 34.5 mph | 39.2 mph | +13.6% |
| Share of time standing | 11.7% | 17.1% | 11.6% | **-32%** |
| Goal legs finished (counted legs) | 1,586 | 2,475 | 2,823 | +14% |
| Mean time of a counted leg | 328 s | 320 s | 295 s | -7.8% |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.073 | 0.539 | 0.444 | -18% |
| the same, hivemind cars / regular cars | 0.036 / 0.221 | 0.553 / 0.482 | 0.432 / 0.490 | -22% / +2% |
| Hard brakes over 4.5 m/s² per 1,000 car-steps | 0.017 | 0.065 | 0.033 | -49% |
| Jerk over 10 m/s³ per 1,000 car-steps | 2.98 | 7.29 | 7.75 | +6% |
| Fuel per 100 km | 9.28 l | 8.64 l | 8.20 l | -5.1% |
| Missed splits, all cars | 331 | 122 | 89 | -27% |
| Cars per hour through the I-10 eastbound lane drop | 1,539 | 1,695 | 1,902 | +12% |
| Cars per hour through the I-110 northbound funnel | 2,403 | 3,456 | 4,005 | +16% |

Regular cars gain as much as hivemind cars (mean speed 32.4 to 37.2 mph, against 35.0 to 39.7 mph). The same arm
has differed by up to 2.5% in distance between builds, so +13.6% in one seed is outside that, but it is still one
seed. These three cells ran on commit 74e1850, one change before the released code (how long a shortened time gap
stays held); the stop counts above are from the released code.

## 7. Limits

1. **Where it was measured.** The stop counts are from the 3D view's traffic, where regular cars drive random
   routes without goals, at 600 cars and 50% share, two seeds. Stops come in clusters (one standing car stops the
   cars behind it), so a single seed can be off by half. The sweep's traffic and 2,000 cars are covered only as far
   as section 6 says.
2. **One place carried most of the stops**, and its shape is partly the model's: the Grand Ave exit lane is a dead
   end only because exits leave the looped model. On a road without such a funnel v7 already stopped rarely.
3. **A car that does come to a stand is not helped.** Beside traffic at 62 mph it needs about 235 m; no car within
   reach can yield for that, so they all go by and the standing car waits for a natural gap, as in v7. The rule's
   whole effect is that fewer cars get that far.
4. **Regular cars behind the asking car cannot be asked.** With a low hivemind share the rules have fewer cars to
   work with; shares under 50% were not measured.
5. **Nobody is sped up** (section 4), so a ramp car still merges at its own speed and the through cars slow for
   it: by a few mph from far back, down to its speed when close.
6. **The pact also answers route wishes kilometres before a lane ends**, where the change is not yet urgent. It
   cost no distance at 600 cars; it is not limited by distance to the lane's end.
7. **The hivemind arm's cells change.** `av-v8` is a new arm; `av-v7` and every older arm are untouched, so their
   cells stay comparable with earlier releases.
8. **Two zipper merges are not covered**: at n129 two pairs of lanes of the same road zip into one lane each
   (`w9000000013` and `w9000000014` into `w9000000012`); the slots only cover merges of two roads.
