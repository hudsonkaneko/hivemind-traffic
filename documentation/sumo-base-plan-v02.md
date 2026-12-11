# Hivemind on SUMO's driver: plan v02 (Dec 11, 2026, 3 PM PT; deadline Mon Dec 14)

Replaces `sumo-base-plan-v01.md`. What changed since v01: the baseline (baseline-v3), who owns which part, two new
layers Hudson queued (zipper merging, queue discharge), and the first results on the new baseline.

## What the build is

Every car is one of SUMO's own drivers. A hivemind car is a SUMO car with the uniform AV driver settings
(`traffic.driver_traits:UniformAV`) plus layers that only send SUMO commands. Layers stack with `+`:

```
python experiments/sumo_sweep.py run --drivers baseline-v3 --totals 1000 --shares 80 100 \
  --arms av-off av-hive \
  --arm-spec av-hive=traffic.driver_traits:UniformAV+traffic.sumo_hive:IntentAheadGuard+traffic.sumo_zipper:Zipper+traffic.sumo_queue:QueueDischarge \
  --seeds 3 --minutes 40 --measure-from 1200
```

The hivemind result is always **av-hive minus av-off** at the same seed (same cars, same goals, hivemind layers off).
Branch `claude/project-thread-wubp25`. Nothing is merged to main without Hudson.

## Layers and owners

| Layer | Class | Owner | State |
| --- | --- | --- | --- |
| Uniform AV driver, human traits, baseline-v3 | `traffic.driver_traits` | driver-variation thread | merged, default |
| Sweep and scoring | `experiments/sumo_sweep.py` | sweep thread | merged |
| Early lane change into a comfortable hole | `sumo_hive:IntentAheadSilent` | this thread | built; flat to slightly worse alone on baseline-v3 |
| Upstream helpers (intent sharing) | `sumo_hive:IntentAhead` | this thread | built; adds little over the early change |
| Per-manoeuvre guard (Hudson's idea) | `sumo_hive:IntentAheadGuard` | this thread | built; 0 collisions after two fixes |
| Zipper merging at the 10 junction merges | `sumo_zipper:Zipper` | this thread | built; small or no gain alone |
| Queue discharge (0.8 s gap between hivemind cars leaving a queue) | `sumo_queue:QueueDischarge` | this thread | built; the largest gain so far |
| Route-aware lane planning | `traffic/sumo_lanes.py` (PR 131) | lane-planning thread | draft, not in the stack |
| Live Isaac view | PR 128 | live-view thread | working, not merged here |
| Wave smoothing | PR 129 | parked by Hudson | not in the stack |
| Close following (chains) | not started | this thread | after Monday unless time allows |

The v01 gap-request layer (`IntentCoop`, `SumoHive`) is worse than plain SUMO and is not used.

## Results on baseline-v3 (1,000 cars, 100% hivemind, 20 minutes, read from minute 2)

Against av-off at the same seed. Goals = goal legs completed; time = mean goal travel time (unmatched mean);
fuel = L/100 km over all cars. All rows 0 collisions.

| Arm | Seed 1 goals / time / fuel | Seed 2 goals / time / fuel |
| --- | --- | --- |
| av-off | 1554 / 268.0 s / 7.84 | 1552 / 267.7 s / 7.88 |
| + guard | 1598 (+2.8%) / 271.0 (+1.1%) / 7.72 (-1.6%) | not run |
| + zipper | 1583 (+1.9%) / 269.1 (+0.4%) / 7.85 (0%) | 1654 (+6.6%) / 263.3 (-1.6%) / 7.73 (-1.9%) |
| + queue discharge | 1663 (+7.0%) / 263.0 (-1.9%) / 7.69 (-1.9%) | 1805 (+16.3%) / 252.4 (-5.7%) / 7.57 (-4.0%) |
| all stacked | 1718 (+10.6%) / 251.8 (-6.0%) / 7.54 (-3.9%) | 1816 (+17.0%) / 253.0 (-5.5%) / 7.40 (-6.1%) |

Limits of these numbers: two seeds at most, 100% share only, 20 minutes read from minute 2 while the scene keeps
settling until about minute 20, and the goal time is not yet the matched-trip figure. They decide what goes into the
PC sweep; they are not results.

## Known weaknesses to state in any report

1. **Queue discharge is a shorter time gap.** A reviewer can say the gain is "0.8 s instead of the AV's default gap",
   not cooperation. The defence is that the short gap is only taken behind another hivemind car, while leaving a
   queue, and that is only safe because both cars are coordinated. Control arms: `sumo_queue:ShortGapAlways` (the gap all the time) and
   `sumo_queue:QueueAnyLeader` (the gap behind any leader, for mixed shares); results pending.
2. **At 100% share the comparison flatters cooperation.** Every neighbour is a helper. 80% and 50% are the honest
   cases and have not been run on baseline-v3.
3. **Human acceleration is a calibrated parameter**, and queue discharge depends on it. The driver thread runs the
   sensitivity check (`baseline-v3-a10/-a15/-a20`).
4. **Zero collisions is mostly SUMO's doing** except inside the guard window, where the layer's own bound is in charge.

## Remaining work, in order

1. Junction n104: DONE (commit a2d1fac, network folder `la-sandbox-net-02`). Cause: a standing car changed lane
   inside the junction onto the through path that overlaps the exit path. No lane changes inside that junction now.
   1,400 plain cars, 30 minutes, seed 2: 18 collisions before, 0 after. Open: the I-10 eastbound lane drop at n15
   (a ramp lane yields and merges inside a junction, about 760 cars per lane per hour); alternatives under test,
   Hudson decides because it moves every baseline.
2. PC sweep on baseline-v3 after the n104 fix: av-off, each layer alone, all stacked; 50%, 80%, 100% share; 3+ seeds;
   40 minutes measured from minute 20; matched goal time and fuel; cars per hour through the two bottlenecks
   (I-10 EB lane drop, San Pedro connector).
3. Lane-change pin: the lane-planning thread measured more missed splits with the 40 s pin in congestion. Test pin
   off and a speed gate.
4. Merge PR 131 (lane planning) and PR 128 (live view) into the build branch when their owners mark them ready;
   draft PR from the build branch for Hudson.
5. Close following, only if 1 to 4 are done.

## If Monday is at risk, cut in this order

Close following; lane-change pin tuning; zipper (it adds little alone); upstream helpers. Never cut: the n104 fix,
the 80% share validation, zero collisions.
