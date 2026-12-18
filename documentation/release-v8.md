# Release v8: hivemind cars merge while moving (December 18, 2026)

What this release is: release v7.2 ([release-v7.2.md](release-v7.2.md)) plus one new hivemind arm, **`av-v8`** =
`av-v7` with two merging rules ahead of the link and the link that sends their wishes. Every other arm, the junction
lane hold and repeatable runs are unchanged, so v7 cells and v8 cells of the same arm and seed are comparable;
`av-v8` itself is a new arm with new cells.

Start from the [handoff guide](handoff.md) and the v3 to v7 guides; this page only covers what is new. The
diagnosis, the measurements behind the rules and the versions that were tried are in
[moving-merge-v8.md](moving-merge-v8.md).

**The sweep to report has not been run for this release.** The numbers below were made while building and
checking it (the dense check ran on the 16-core PC, three seeds). They tell the analysis what to expect and are
not results.

**v8 does not end full stops at merges.** It cuts them to about a third of v7's in the 3D view's traffic and
drives 11 to 16% further in dense traffic, but hivemind cars still halt with the road ahead of them open, nearly
all at one lane drop (limit 1).

## 1. What changed: merging while moving

| Arm | Treated cars are | Use |
| --- | --- | --- |
| `av-v8` | v7 with `MergePactAll` and `ZipperSlots` ahead of the link, and `LinkBrakeWish` as the link | **the v8 hivemind arm** |
| `av-v7` | v7, unchanged | what the merging rules add |

Why: in v7 a car that had to change lane into a full lane, or a line that met a car at a zipper merge, could come to
a complete stop and stop the cars behind it. Neither stop was a hivemind rule. SUMO lets a car move in front of
another only if the road behind it is long enough for the follower's time gap and for the speed difference (104 m
for a car at 37 mph in front of one at 62 mph); it slows the waiting car for its lane's end, which makes that road
longer still; and its zipper only brakes the later car, in the last 3 s. v7 had no hivemind rule for merging.

How it drives: as v7, plus

- **Lane changes.** When a car's route needs the next lane and the change is blocked, each hivemind car within
  120 m behind it on that lane either *yields* (it keeps to the fastest speed at which SUMO will let the car in,
  easing off at no more than 2 m/s²) or, if it could not be slow enough before it is beside the car, *goes by first*
  at its own speed. When the route needs two lanes, the cars on the lane beyond start at once. A regular car that
  asks is helped the same way.
- **Zipper merges.** From 250 m out, a hivemind car that would reach the merge point too soon behind a car from the
  other road eases off (at most 1.5 m/s²) so that it arrives one car and a link gap behind it.

**Like v5 to v7, it can only slow a car.** The rules send wishes to go slower; the link sends the lowest of its own
braking and the wishes, with SUMO's driver and safe-speed check on. No lane change is commanded, nobody is sped up
and nothing is handed over. run.json `layer_counts` gains `pact_asks`, `pacts`, `pact_yields`, `pact_goes_by_first`,
`pact_ease_steps`, `slots_made`, `slot_ease_steps` and `wish_steps`.

In the 3D view, a car that asks is drawn in the "asking for a gap" colour and the cars that yield or take a slot in
the "opening one" colour, as for the older gap layers.

**Also fixed, in the 3D view only:** the live scene never told the layers which cars are regular, so v5's "room for
a regular car" rule (`MergeRoom`, part of v5, v6 and v7) did nothing in the view. It ran in every sweep. The view
now gives the layers the same list as the sweep does.

## 2. Measured while building

### A lane drop in SUMO itself

One car at 37 mph on a lane that ends in 260 m, beside and behind it a line of hivemind cars at 60 mph and the
0.4 s gap, 40 m apart. Without the pact the car stands at the lane's end, changes lane at 0 mph after 27 s, and 14
cars of the line come to a stop. With it the car changes lane after 6 s at 35 mph and nobody stops. This is a test
(`tests/test_sumo_merge.py`).

### The 3D view's traffic

600 cars, 50% share, 20 minutes counted after a 2-minute warm-up, the layers of v7 and of v8 on the same commit
(`python experiments/merge_stops.py --arms av-v7 av-v8 --seeds 5`, tag `v8-view-5`). A full stop is a car under
0.3 m/s that was over 4 m/s in the 30 s before.

| five seeds together | v7 | v8 |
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

**Five seeds flatter v8.** Over seeds 1 to 10 v8 counts 15, 4, 21, 0, 2, 3, 2, 68, 1, 35 (151 together) against v7's
507: what is left under v8 comes in jams at one place, the I-10 eastbound lane drop, so a seed has next to
none or dozens, where v7 has 33 to 64 in every seed. Of v8's 151, 26 are hivemind cars that halted
with the road ahead of them open (v7: 162); [moving-merge-v8.md](moving-merge-v8.md), section 7, says what
they are. **Ten seeds flatter it as well:** thirty seeds of v8 count 618 full stops, 20.6 a seed, in 108 jams, 97
of them hivemind cars with the road ahead open (section 9 there).

### Denser traffic

The sweep's own traffic (every car has goals), 80% share, three seeds, 40 minutes with the last 20 measured, on
identical traffic, 21 runs on the 16-core PC (tags `v8-dense`, `v8-1400`): 0 collisions, 0 teleports, and
`check --strict` finds no problems. Means of three seeds, v8 against v7:

| | 2,000 cars: v7 | v8 | | 1,400 cars: v7 | v8 | |
| --- | --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 26,786 km | 29,628 km | **+10.6%** | 26,035 km | 30,146 km | **+15.8%** |
| Share of time standing | 26.7% | 21.3% | -20% | 17.2% | 12.1% | -30% |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.610 | 0.642 | **+5.3%** | 0.593 | 0.371 | -37% |
| Hard brakes over 4.5 m/s² per 1,000 car-steps | 0.050 | 0.040 | | 0.076 | 0.041 | |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.59 | 8.71 | +15% | 7.11 | 7.16 | +1% |
| Fuel per 100 km | 10.0 l | 9.53 l | -5.1% | 8.67 l | 8.17 l | -5.8% |
| Missed splits per 100 counted legs, regular cars | 4.03 | 3.13 | -22% | 2.73 | 1.70 | -38% |

Distance, time standing, hard brakes over 4.5 m/s² and fuel are better in every seed at both densities. Hard brakes
over 3 m/s² are not: 5% more per car-step at 2,000 cars in every seed (fewer per kilometre), 37% fewer at 1,400.
Plain automated cars and v3 on the same traffic, and the per-kilometre figures, are in
[moving-merge-v8.md](moving-merge-v8.md), section 6.

## How to run it

Setup, commands and output files are those of release v3.

**3D view** (`view-launcher.cmd`): **Hivemind layers** now offers v8 and starts on it. Pick v7 in the same window
to see the difference; the I-10 eastbound on-ramp before the Grand Ave exit is where v7 stops most. The list also
has three candidates that are not releases ("v8 + room for a regular car that asks", "v8 + room + asking ahead of a
lane end", "v8 + five corrections"): see the limits.

**Sweep launcher** (`sweep-launcher.cmd`): under "More options", tick **Moving merges (v8)**. The "Dense v8 test"
preset fills in 2,000 cars, 80% share, 3 seeds with v7 and v8 ticked: plain AVs, v3, v7 and v8 on identical traffic
(15 runs).

**Command line:**

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-v7 av-v8 av-tight-app --tag <tag>

`smoke` now also runs `av-v8`.

**Counting full stops.** The sweep reports time standing (`standing_share`), not how often a car that was driving
came to a halt. `experiments/merge_stops.py` counts that in the 3D view's traffic, without the view:

    python experiments/merge_stops.py --arms av-v7 av-v8 --seeds 30
    python experiments/merge_stops.py --arms av-off av-v7 av-v8 --cars 1400 --share 80 --minutes 30 --jobs 3

It prints full stops by where they happened (a lane change the car could not make, a zipper merge, other) and, for
hivemind cars, by what was ahead of the car in its own lane when it halted: *road open* (no car under 2 m/s within
12 m: nothing in its lane made it stop), *behind hive* and *behind reg.* (in a queue whose first car is a hivemind
or a regular car). "Hivemind stops with the road open" is the number this release is judged on. Then cars under
5 mph, seconds stood, hard brakes, distance and collisions; one JSON a run under
`outputs/live-loop/merge-stops/<tag>/`. A second table has a line an arm over its seeds with the stops as *jams*
(stops that follow one another within 30 s and 150 m: one standing car and the cars it stops) and which kind of
car halted first. Compare builds by their jams as well: ten seeds of v7 have 11 to 21 jams each, of v8 0 to 7,
while full stops under v8 run from 0 to 85 a seed. Use thirty seeds: ten could not rank two builds of v8 that thirty
told apart. `--stack name=module:Class+module:Class` runs a stack of layers that is not a sweep arm beside the arms.

## Known limits (read before writing a claim)

Every limit in the v3 to v7 guides still applies. New in v8:

1. **Hivemind cars still come to a stop at merges.** The bar was none unless something ahead needs it; over ten
   seeds of the view's traffic 26 hivemind stops had the road ahead open (v7: 162). Nearly all of
   what is left is at the I-10 eastbound lane drop: a regular car that does not take the gap a hivemind car holds
   open for it slows to a stand at its lane's end, the hivemind car beside it stands with it, and the one through
   lane queues behind them ([moving-merge-v8.md](moving-merge-v8.md), section 7).
2. **The stop counts come from the 3D view's traffic**, not the sweep's: regular cars there drive random routes
   without goals. Under v8 stops come in jams, and one seed in five carries most of them: report thirty seeds,
   and do not rank two builds on fewer.
3. **Most of v7's stops were at one place**, the I-10 eastbound on-ramp before the Grand Ave exit, where three lanes
   funnel into one within 260 m because the exit lane is a dead end in the looped model. Part of what v8 fixes is
   therefore a feature of this map.
4. **A car that does come to a stand is not helped**: beside traffic at 62 mph it needs about 235 m of clear road,
   and nobody is slowed to a crawl for it. v8's effect is that far fewer cars get that far.
5. **Regular cars behind a merging car cannot be asked**, so the rules do less at a low hivemind share. Shares
   under 50% were not measured.
6. **Nobody is sped up.** A ramp car merges at its own speed and the through cars slow for it.
7. **The pact also answers route wishes far before a lane ends.** It cost no distance where measured; it is not
   limited by distance to the lane's end.
8. **Hard braking at 2,000 cars**: hard brakes over 3 m/s² per car-step are 5% above v7's in every seed, and jerk
   over 10 m/s³ 15% above. Both are level or lower at 1,400 cars.
9. **Two zipper merges are not covered**: at n129 two pairs of lanes of the same road zip into one lane each
   (`w9000000013` and `w9000000014` into `w9000000012`); the slots only cover merges of two roads.
10. **Six candidate arms are in the tree and are not release v8. Do not report them.**
    `av-v8-next` is `av-v8` with five corrections for stops that were traced in v8 (the asking car drops back
    behind a regular car that paces it; the slots cover the n129 lanes; a regular car gets more road; a bounded
    let-off after copied emergency braking; a helper whose yield failed goes by). `av-v8-room` is `av-v8` with the
    third of them alone. Over thirty seeds of the view's traffic: v8 618 full stops in 108 jams, the five 302 in
    77, the one alone 205 in 75, so the one is a gain and the other four add nothing to it. `av-v8-ahead` is
    `av-v8-room` with a rule for the stop that was left after it (before a lane that ends, a car asks for the lanes
    its route needs ahead of time): 67 full stops in 34 jams over the same thirty seeds, where v7 has 1,705 in 479.
    `av-v8-own`, `av-v8-pace` and `av-v8-own-pace` are `av-v8-ahead` with a correction for the cause of the
    hivemind stops still left (item 11). `av-v8-room` and `av-v8-ahead` passed the dense check at 1,400 and 2,000
    cars against v8 (0 collisions, distance +2% on average, hard braking level), with regular cars' missed splits
    at 2,000 cars at v7's level in three seeds (4.4 per 100 legs against v8's 3.1) and 10 to 17% above v8's over
    five runs, which those runs do not tell apart from no difference; over thirty seeds the last three
    count 51 to 61 full stops, not told from `av-v8-ahead`'s 67, with a quarter fewer splits missed by hivemind
    cars; in the dense check `av-v8-own` and `av-v8-own-pace` pass against v8 (`av-v8-own`: distance -1.2% at 2,000
    cars and +0.8% at 1,400, hard braking level, 0 collisions) and `av-v8-pace` does not
    ([moving-merge-v8.md](moving-merge-v8.md), sections 8 and 9).
11. **The speed a car keeps to behind a merging car is too fast for five hivemind cars in six.** The rule takes
    the AV type's braking figure (2 x sqrt(1.5 x 2.0)) for every hivemind car. SUMO 1.27.1 works that figure out
    when a driver type is made, and a hivemind car is made with a regular driver's draw and given the AV type's
    values afterwards, which do not reach it. SUMO therefore still calls the change blocked for a while after the
    car behind is at the rule's speed; next to the end of a lane the two cars can slow each other to a stand
    (traced, and reproduced with three cars in SUMO itself). The candidates of item 10 correct it.
12. **The same figure is in every release's car-following.** For the same reason every car of the uniform AV type,
    hivemind or plain (`av-off`), follows with the figure of the regular driver's draw it was made with (median
    2.94, 2.2 to 3.9 for nine cars in ten; the AV type's values give 3.46): the type is uniform in time gap,
    acceleration, smallest gap and speed, and not in how hard a car reacts to closing on the car ahead. A seed's
    cars carry the same draws in every arm, so differences between arms are not touched; the AV arms' own numbers
    are those of the type as it runs. True of every release since v2, and not changed in v8: it would move every
    arm's cells.

## Checks for this release

See the pull request for the test and smoke output of the released commit.
