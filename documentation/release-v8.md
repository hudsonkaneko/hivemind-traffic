# Release v8: hivemind cars merge while moving (December 18, 2026)

What this release is: release v7.1 ([release-v7.1.md](release-v7.1.md)) plus one new hivemind arm, **`av-v8`** =
`av-v7` with two merging rules ahead of the link and the link that sends their wishes. Every other arm, the junction
lane hold and repeatable runs are unchanged, so v7 cells and v8 cells of the same arm and seed are comparable;
`av-v8` itself is a new arm with new cells.

Start from the [handoff guide](handoff.md) and the v3 to v7 guides; this page only covers what is new. The
diagnosis, the measurements behind the rules and the versions that were tried are in
[moving-merge-v8.md](moving-merge-v8.md).

**The sweep to report has not been run for this release.** The numbers below were made while building. They tell
the analysis what to expect and are not results.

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
(`python experiments/merge_stops.py --arms av-v7 av-v8 --seeds 2`). A full stop is a car under 0.3 m/s that was over
4 m/s in the 30 s before.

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

## How to run it

Setup, commands and output files are those of release v3.

**3D view** (`view-launcher.cmd`): **Hivemind layers** now offers v8 and starts on it. Pick v7 in the same window
to see the difference; the I-10 eastbound on-ramp before the Grand Ave exit is where v7 stops most.

**Sweep launcher** (`sweep-launcher.cmd`): under "More options", tick **Moving merges (v8)**. The "Dense v8 test"
preset fills in 2,000 cars, 80% share, 3 seeds with v7 and v8 ticked: plain AVs, v3, v7 and v8 on identical traffic
(15 runs).

**Command line:**

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-v7 av-v8 av-tight-app --tag <tag>

`smoke` now also runs `av-v8`.

**Counting full stops.** The sweep reports time standing (`standing_share`), not how often a car that was driving
came to a halt. `experiments/merge_stops.py` counts that in the 3D view's traffic, without the view:

    python experiments/merge_stops.py --arms av-v7 av-v8 --seeds 2
    python experiments/merge_stops.py --arms av-off av-v7 av-v8 --cars 1400 --share 80 --minutes 30 --jobs 3

It prints full stops by where they happened (a lane change the car could not make, a zipper merge, other), cars
under 5 mph, seconds stood, hard brakes, distance and collisions, and writes one JSON a run under
`outputs/live-loop/merge-stops/<tag>/`.

## Known limits (read before writing a claim)

Every limit in the v3 to v7 guides still applies. New in v8:

1. **The stop counts come from the 3D view's traffic**, not the sweep's: regular cars there drive random routes
   without goals. Stops come in clusters, so one seed can be off by half; report several.
2. **Most of v7's stops were at one place**, the I-10 eastbound on-ramp before the Grand Ave exit, where three lanes
   funnel into one within 260 m because the exit lane is a dead end in the looped model. Part of what v8 fixes is
   therefore a feature of this map.
3. **A car that does come to a stand is not helped**: beside traffic at 62 mph it needs about 235 m of clear road,
   and nobody is slowed to a crawl for it. v8's effect is that far fewer cars get that far.
4. **Regular cars behind a merging car cannot be asked**, so the rules do less at a low hivemind share. Shares
   under 50% were not measured.
5. **Nobody is sped up.** A ramp car merges at its own speed and the through cars slow for it.
6. **The pact also answers route wishes far before a lane ends.** It cost no distance where measured; it is not
   limited by distance to the lane's end.
7. **Two zipper merges are not covered**: at n129 two pairs of lanes of the same road zip into one lane each
   (`w9000000013` and `w9000000014` into `w9000000012`); the slots only cover merges of two roads.

## Checks for this release

See the pull request for the test and smoke output of the released commit.
