# Release v8: hivemind cars merge while moving (December 18, 2026)

What this release is: release v7.2 ([release-v7.2.md](release-v7.2.md)) plus one new hivemind arm, **`av-v8`** =
`av-v7` with two merging rules ahead of the link and the link that sends their wishes. Every other arm, the junction
lane hold and repeatable runs are unchanged, so v7 cells and v8 cells of the same arm and seed are comparable;
`av-v8` itself is a new arm with new cells.

Start from the [handoff guide](handoff.md) and the v3 to v7 guides; this page only covers what is new. The
diagnosis, the measurements behind the rules and the versions that were tried are in
[moving-merge-v8.md](moving-merge-v8.md).

**The sweep to report has not been run for this release.** The numbers below were made while building and
checking it (on the 16-core PC). They tell the analysis what to expect and are not results.

**v8 nearly ends full stops at merges. It does not end them.** In the 3D view's traffic it has 55 full stops over
thirty seeds where v7 has 1,705 (a seed: 0.5 at the median, v7 57.5), 18 of them hivemind cars that halted with the
road ahead of them open (v7: 503). In dense traffic the fleet covers 8% more distance than v7 at 2,000 cars (in every
one of ten seeds) and 17% more at 1,400. What is left is limit 1; what it costs is limits 7 and 8. Two thirds of that
dense traffic is on the model's return loops: the gains hold on the real roads alone, and hard braking reads
differently by road (limit 14).

## 1. What changed: merging while moving

| Arm | Treated cars are | Use |
| --- | --- | --- |
| `av-v8` | v7 with `MergePactOwn` and `ZipperSlots` ahead of the link, and `LinkBrakeWish` as the link | **the v8 hivemind arm** |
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
  asks is helped the same way and is given 1.3 times the road SUMO's rule asks for, because a regular driver of
  the sandbox may want that much before it takes a gap.
- **Before a lane that ends.** On a road that ends within 300 m before the end of a lane that leads nowhere (the
  map has four such lanes, the I-10 eastbound lane before the Grand Ave exit among them), a car asks for the lanes
  its route needs from the moment it is on that road, and not only once SUMO calls its change blocked.
- **Zipper merges.** From 250 m out, a hivemind car that would reach the merge point too soon behind a car from the
  other road eases off (at most 1.5 m/s²) so that it arrives one car and a link gap behind it.

**Like v5 to v7, it can only slow a car.** The rules send wishes to go slower; the link sends the lowest of its own
braking and the wishes, with SUMO's driver and safe-speed check on. No lane change is commanded, nobody is sped up
and nothing is handed over. run.json `layer_counts` gains `pact_asks`, `pact_asks_ahead_of_time`, `pacts`,
`pact_yields`, `pact_goes_by_first`, `pact_ease_steps`, `pact_own_k_found`, `slots_made`, `slot_ease_steps` and
`wish_steps`.

In the 3D view, a car that asks is drawn in the "asking for a gap" colour and the cars that yield or take a slot in
the "opening one" colour, as for the older gap layers.

**Also fixed, in the 3D view only:** the live scene never told the layers which cars are regular, so v5's "room for
a regular car" rule (`MergeRoom`, part of v5, v6 and v7) did nothing in the view. It ran in every sweep. The view
now gives the layers the same list as the sweep does.

## 2. Measured while building

### In SUMO itself (`tests/test_sumo_merge.py`)

**A lane drop.** One car at 37 mph on a lane that ends in 260 m, beside and behind it a line of hivemind cars at
60 mph and the 0.4 s gap, 40 m apart. Without the pact the car stands at the lane's end, changes lane at 0 mph
after 27 s, and 14 cars of the line come to a stop. With it the car changes lane after 6 s at 35 mph and nobody
stops.

**Two cars from a ramp.** A car at 47 mph with 143 m of lane left, a car beside it on the lane it wants and its
ramp mate 20 m behind on that lane. With the speed worked out from the hivemind car type's braking the car stands
at the lane's end and its mate is down to 6 mph; with SUMO's own figure for the mate (limit 9) the car is in after
4.4 s and nobody is under 33 mph.

### The 3D view's traffic

600 cars, 50% share, 18 minutes counted after a 2-minute warm-up, thirty seeds a build on identical traffic
(`python experiments/merge_stops.py --arms av-v7 av-v8-first av-v8 --seeds 30`; nine hours of traffic a build). A
full stop is a car under 0.3 m/s that was over 4 m/s in the 30 s before. `av-v8-first` is the build as it was
checked first, without the room for a regular car, asking ahead of time and SUMO's own figure; it is not a release.

| thirty seeds together | v7 | `av-v8-first` | **v8** |
| --- | --- | --- | --- |
| Full stops | 1,705 | 618 | **55** |
| a seed: median, least to most | 57.5, 32 to 84 | 9, 0 to 85 | 0.5, 0 to 10 |
| seeds of thirty without a full stop | 0 | 2 | 15 |
| hivemind car, road ahead open | 503 | 97 | **18** |
| hivemind car in a queue behind a hivemind car | 613 | 179 | 4 |
| hivemind car in a queue behind a regular car | 184 | 184 | 10 |
| regular car | 405 | 158 | 23 |
| Jams (stops within 30 s and 150 m of one another) | 479 | 108 | **22** |
| at the I-10 eastbound lane drop: jams, stops in them | 318, 1,355 | 81, 562 | **4, 11** |
| Seconds stood, hivemind / regular cars | 12,243 / 7,420 | 4,203 / 1,334 | 112 / 82 |
| Hard brakes over 3 m/s², hivemind / regular cars | 3,091 / 3,353 | 1,560 / 2,847 | 1,502 / 2,878 |
| Distance, hivemind / regular cars | 234,305 / 241,635 km | 233,994 / 241,983 km | 235,171 / 242,125 km |
| Collisions, teleports | 0 | 0 | 0 |

v8 against v7: 3% of its full stops (x 0.032, 0.017 to 0.050 in 95% of seeds drawn again), and fewer in every one of
the thirty seeds (v7's least is 32, v8's most is 10). **Use thirty seeds.** What is left comes in jams, so a seed has
none or a dozen: ten seeds could not rank two builds that thirty told apart.

### Denser traffic

The sweep's own traffic (every car has goals), 80% share, 40 minutes with the last 20 measured, v7 and v8 on identical
traffic: ten seeds at 2,000 cars, three at 1,400 (tags `v8-dense-10`, `v8-1400` and `v8-own-1400`; cells made before
this release carry the arm's old name, `av-v8-own`). 0 collisions, 0 teleports, and `check --strict` finds no
problems. Means over the seeds; a range is the ratio of the two means with the seeds drawn again, 95% of the draws:

| | 2,000 cars (ten seeds): v7 | v8 | | 1,400 cars (three seeds): v7 | v8 | |
| --- | --- | --- | --- | --- | --- | --- |
| Distance, whole fleet | 27,779 km | 29,939 km | **+7.8%** (+6.2 to +9.1), every seed | 26,035 km | 30,374 km | **+16.7%** |
| Share of time standing | 25.3% | 21.9% | -13%, every seed | 17.2% | 11.4% | -34% |
| Fuel per 100 km | 9.85 l | 9.47 l | -3.8%, every seed | 8.67 l | 8.14 l | -6.1% |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.604 | 0.620 | +2.7% (-3.2 to +8.9) | 0.593 | 0.388 | -35% |
| Hard brakes over 4.5 m/s² per 1,000 km | 45.3 | 33.6 | -26% (-37 to -12) | 49.0 | 22.7 | -54% |
| Jerk over 10 m/s³ per 1,000 car-steps | 7.37 | 8.73 | **+18%**, every seed | 7.11 | 7.43 | +4.5% |
| Cars per hour through the I-10 eastbound lane drop | 1,737 | 1,782 | +2.6% (-3.5 to +8.3) | 1,693 | 1,810 | +6.9% |
| Missed splits per 100 scored legs, regular cars | 3.44 | 4.13 | x 1.20 (0.96 to 1.63) | 2.73 | 1.70 | -38% |
| the same per 100 legs of the measured window | 8.72 | 9.84 | x 1.13 (0.95 to 1.36) | | | |
| Missed splits per 100 legs of the whole run, hivemind cars | 2.92 | 2.34 | x 0.80 (0.74 to 0.87), every seed | | | |

At 2,000 cars v8 is ahead of v7 in every one of the ten seeds on distance, time standing and fuel, and the hardest
brakes are a quarter fewer per km. Jerk per car-step is higher in every seed (limit 8). Hard brakes over 3 m/s² and
the flow through the I-10 lane drop are not told apart from v7's. Regular cars' missed splits lean higher and hivemind
cars' are lower (limit 7). Plain automated cars and v3 on the same traffic, `av-v8-first` and the steps between it and
v8, and the per-kilometre figures, are in [moving-merge-v8.md](moving-merge-v8.md), sections 6 and 9.

**The same runs with real roads and return loops scored apart.** The model's return loops (four five-lane roads and
their joins, which close the map) carry 64% of the fleet's car-time and 70% of its distance at 2,000 cars, so the
table above is mostly traffic on them. All 26 runs were made again on the released code with every car-step booked to
the road the car is on; they repeat the measured runs car for car, and the sums by road equal each run's totals. v8
against v7:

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

On the real roads alone v8 is ahead of v7 in every seed on speed, time standing and fuel (distance cannot differ by
road: cars circulate). **Hard braking is two opposite results**: on the real roads a fifth fewer hard brakes and
nearly half as many of the hardest per km, on the return loops more of both, from a low level; the fleet-wide "not
told apart" is their sum. Jerk is higher on both. Missed splits are nearly all on real roads and do not differ. At
1,400 cars (three seeds) on the real roads: speed +10.9%, time standing 18.6% against 23.0%, fuel -8.0%, hard brakes
over 3 m/s² -30%, over 4.5 m/s² per km -65%, jerk +6.1%, missed splits per km -26%. The 1,400-car table, and where the
jerk comes from, are in [moving-merge-v8.md](moving-merge-v8.md), section 9. **Say which roads a figure covers**
(limit 14).

## How to run it

Setup, commands and output files are those of release v3.

**3D view** (`view-launcher.cmd`): the window runs v8; since December 31 it runs only the latest release, with no
list of layers. To see v7 in the same place, start the viewer from the command line with `--behaviour` and `av-v7`'s
layers ([handoff guide](handoff.md), section 7); the I-10 eastbound on-ramp before the Grand Ave exit is where v7
stops most. `av-v8-first`'s layers the same way show what the three corrections do (not a release).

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
car halted first. `--stack name=module:Class+module:Class` runs a stack of layers that is not a sweep arm beside
the arms. Compare builds on one machine: a run repeats car for car on the same machine, not always on another.

## Known limits (read before writing a claim)

Every limit in the v3 to v7 guides still applies. New in v8:

1. **Hivemind cars still come to a stop with the road ahead open**: 18 times in nine hours of the view's traffic (v7:
   503). Three places hold what is left: the end of the east five-lane loop, where a hivemind car that needs two lanes
   to the right is paced by a regular car (9 jams, 26 stops, most of them the queue behind it); the end of the I-10
   dead-end lane (4 jams, 11 stops; three begun by a hivemind car: twice a regular car was passing it as its lane ran
   out, once a line of four ramp cars met a line of five through cars); and the approach lanes of two zipper merges,
   where SUMO brakes a car hard for a lane change that finishes at the junction (5 jams, 6 stops). Half of the thirty
   seeds have no full stop at all.
2. **The stop counts come from the 3D view's traffic**, not the sweep's: regular cars there drive random routes
   without goals, at 600 cars and 50% share. Stops come in jams: report thirty seeds, and do not rank two builds
   on fewer.
3. **Most of v7's stops were at one place**, the I-10 eastbound on-ramp before the Grand Ave exit, where three lanes
   funnel into one within 260 m because the exit lane is a dead end in the looped model. Part of what v8 fixes is
   therefore a feature of this map.
4. **A car that does come to a stand is not helped**: beside traffic at 62 mph it needs about 235 m of clear road,
   and nobody is slowed to a crawl for it. v8's effect is that far fewer cars get that far.
5. **Regular cars behind a merging car cannot be asked**, so the rules do less at a low hivemind share. Shares
   under 50% were not measured.
6. **Nobody is sped up.** A ramp car merges at its own speed and the through cars slow for it.
7. **Regular cars' missed splits at 2,000 cars are not below v7's, and may be above**: over ten seeds 9.8 per 100 legs
   of the measured window against 8.7 (x 1.13, 0.95 to 1.36; higher in five seeds, lower in five), and no difference
   over every leg of the run (x 0.96, 0.89 to 1.03). Hivemind cars miss a fifth fewer than with v7 over the run, in
   every seed. At 1,400 cars regular cars miss fewer (1.7 against 2.7 per 100 scored legs, three seeds). **What a
   missed split is here:** a car that came to a stand in the last 100 m of a lane that does not lead where it is going
   (the counting rule of `traffic/goal_legs.py`; a car is not driven past its exit). In four further runs at 2,000
   cars (v7 and v8, two seeds each) every missed split of the measured window was logged with the cars around it, 505
   with v7 and 478 with v8: the lane the car needed was a queue standing or crawling beside it in 96% of v7's and 97%
   of v8's, and moving traffic, the case the pact acts on, in 3% and 2%; seven in ten are at two short exits (the ends
   of `w519326495` and `w969805084`). The pact acts on moving traffic and slows nobody under 7 mph, so it does nothing
   for a car beside a standing queue ([moving-merge-v8.md](moving-merge-v8.md), section 9).
8. **Jerk at 2,000 cars**: jerk over 10 m/s³ per car-step is 18% above v7's, in every one of ten seeds (+4.5% at 1,400
   cars, three seeds); +14% on the real roads and +21% on the return loops. It is the hivemind cars' count that rises
   (+20%; regular cars' does not), and it is made at speed by the commands themselves: the first step of a yield (2
   m/s² at once), a wish made in one step and not in the next, the link handing a car back to SUMO's driver, and the
   line that forms behind a car that has just merged. A link that ramps its commands took the rise away on one seed
   and brought full stops back (27 against 15 over ten seeds of the view's traffic); it is not in the release
   ([moving-merge-v8.md](moving-merge-v8.md), section 9). Hard brakes over 3 m/s² per car-step are not told apart from
   v7's over ten seeds fleet-wide (+2.7%, -3.2 to +8.9; three seeds had said +5%): there are fewer on the real roads
   and more on the return loops (limit 14). Those over 4.5 m/s² are a quarter fewer per km.
9. **The speed a car keeps to behind a merging car uses SUMO's braking figure for that car, and that figure is not
   the hivemind car type's.** SUMO 1.27.1 works 2 x sqrt(acceleration x braking) out once, when a driver type is
   made. A hivemind car is made with a regular driver's draw and given the type's values afterwards, which do not
   reach that figure. The pact reads the figure of the type each car was made with (`pact_own_k_found` counts the
   cars; `pact_own_k_unknown` should be 0).
10. **The same figure is in every release's car-following.** For the same reason every car of the uniform AV type,
    hivemind or plain (`av-off`), follows with the figure of the regular driver's draw it was made with (median
    2.94, 2.2 to 3.9 for nine cars in ten; the AV type's values give 3.46): the type is uniform in time gap,
    acceleration, smallest gap and speed, and not in how hard a car reacts to closing on the car ahead. A seed's
    cars carry the same draws in every arm, so differences between arms are not touched; the AV arms' own numbers
    are those of the type as it runs. True of every release since v2, and not changed in v8: it would move every
    arm's cells. A text that describes the AV type by its acceleration and braking should say so.
11. **Two zipper merges are not covered**: at n129 two pairs of lanes of the same road zip into one lane each
    (`w9000000013` and `w9000000014` into `w9000000012`); the slots only cover merges of two roads. Covering them
    was measured and added nothing.
12. **The pact also answers route wishes far before a lane ends.** It cost no distance where measured; it is not
    limited by distance to the lane's end.
13. **Six arms beside `av-v8` are in the tree and are not releases. Do not report them.** `av-v8-first` is the
    build as first checked; `av-v8-room` and `av-v8-ahead` are the steps from it to v8; `av-v8-pace`,
    `av-v8-own-pace` and `av-v8-next` are corrections that were measured and left out. They are there so that the
    tables of [moving-merge-v8.md](moving-merge-v8.md) can be run again.
14. **Fleet-wide figures are mostly traffic on the return loops.** The four five-lane return loops and their joins are
    half of the road that goals are drawn on, and carry 64% of the car-time and 70% of the distance at 2,000 cars (56%
    and 70% at 1,400). That is true of every release's figures; only v7 and v8 were scored by road. The sweep's
    columns are fleet-wide: the split in "Denser traffic" was made with a scorer that is not in the tree. v8's gains
    over v7 hold on the real roads alone, and two readings change with the roads: hard brakes (fewer on the real
    roads, more on the loops) and the size of the gain in speed (smaller on the real roads). A real-road figure still
    comes from traffic that the loops feed: runs with goals on real roads only were not made. Why v8 brakes hard more
    often on the loops was not traced.

## Checks for this release

On the released code (commit 08ead33, the 16-core PC): `sumo_sweep.py smoke` runs its 29 cells with 0 collisions and
0 teleports, and `check --strict` finds 0 problems and 0 flags (tag `smoke-v8-08ead33`). The tables of this page were
measured before the release, when the arm was named `av-v8-own`. On the released code `av-v8` repeats those cells
car for car: thirty seeds of the view's traffic (tag `v8-release-30`) are equal in every field of every seed (55 full
stops, 22 jams), and three seeds at 2,000 cars (tag `v8-release-dense`) give `legs.csv` and `cars.csv` identical
byte for byte.

The table by road is from the ten seeds at 2,000 cars and the three at 1,400, `av-v7` and `av-v8`, run again on the
released code (26 runs, 0 collisions, 0 teleports): `legs.csv` and `cars.csv` are identical byte for byte to the
measured cells, and each run's sums by road equal its own totals.

See the pull request for the test and smoke output of the released commit.
