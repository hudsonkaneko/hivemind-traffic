# Release v6: no lane changes inside junctions, and lines close up slowly (December 14, 2026)

What this release is: release v5 (`documentation/release-v5.md`) plus three changes:

1. **Junction lane hold (every arm).** Cars are held in their lane for the last 1.7 s + 5 m before the ten junctions
   whose connections already ban lane changes. This closes the one collision path seen on the frozen map.
2. **A new hivemind arm, `av-v6`** = `av-tight-brake-room` (v5) with the link's earlier braking replaced by
   `traffic.sumo_link:LinkBrakeSmooth`: the same earlier braking, plus a slow close-up on the hivemind leader.
3. **Repeatable runs.** The same arm, seed and settings now give the same run.

Read the v3, v4 and v5 guides first; this page only covers what is new.

**The sweep to report has not been run for this release.** The numbers below are three-seed runs made while
building. They tell the analysis what to expect and are not results.

## 1. The junction lane hold

Sweeps run with 3-second lane changes, and SUMO does not re-check a change once it has started. A change begun just
before one of the ten junctions with lane-change bans (n104, n128, n121, n59, n94, n92, n63, n14, n50, n102) could
still take effect inside the junction: about 160 to 210 times per 2,000-car run, and one side collision inside n92 in
about 75 dense runs. Now every car on the ten approach roads gets a lane-keep request once it is within
1.7 s of travel + 5 m of the junction (a change already under way is left to finish before the junction).

- **The map file is unchanged** (still `la-sandbox-net-04`). The hold is in `traffic/la_sandbox.py`.
- **It applies to every arm, plain AVs and all-human traffic included.** Cells from this release are therefore not
  directly comparable with cells from v5 and earlier. Re-run every arm you compare.
- **Switch:** `HIVEMIND_JUNCTION_HOLD=0` turns it off (only for checking against older runs). `run.json` has a
  `junction_hold` block (on/off, held car-steps, cars held).

Checked on the PC (51 runs: 2,000 cars x 4 arms, 1,400 cars at 25/50/80/100%, 3 seeds each): **0 lane changes take
effect inside the ten junctions, 0 collisions, 0 teleports**, no approach road more than 15% slower. Effect against
the same arms without the hold (2,000 cars, 80%): plain AVs +0.3% distance, v3 +4.6%, v4 +0.6%, **v5 -4.3% (two of
three seeds) with 17% more hard braking (all three seeds)**. At 1,400 cars, 80%, plain AVs lose 3.2% distance; at the
other shares they change by under 1%.

## 2. The v6 arm: a slow close-up

| Arm | Treated cars are | Use |
| --- | --- | --- |
| `av-v6` | v5 with `LinkBrakeSmooth` in place of `LinkBrake` | **the v6 hivemind arm** |
| `av-tight-brake-room` | v5, unchanged | what the close-up adds |

Why: a trace of every hard brake in v5 found that 83% are by hivemind cars and that the waves start in the middle of
a line, not at its head (a line's head keeps its normal 1.5 s gap behind a human car). The car that starts a wave is
still closing on its hivemind leader, about 2.5 m/s faster at about 10 m, when that leader brakes; copying the
leader's braking is then not enough, and each car behind copies the hard brake.

How it drives: as v5, plus a linked car may close on its hivemind leader only as fast as it could stop closing at a
gentle 1 m/s² before the 0.4 s gap (speed cap = v_leader + sqrt(2 x 1 x (gap - 0.4 s x v_leader))). Above that cap the
car is slowed gently (1.5 m/s²). **Like v5's link, it can only slow a car**: SUMO's driver and its checks stay on and
nothing is handed over.

Measured before release (PC, 80%, 3 seeds, with the junction hold, against v5 in the same batch; same layer code as
the release). On the release build itself (2,000 cars, 80%, 3 seeds) v6 against v5: hard brakes 0.706 against 0.813,
**-13% in every seed**, distance -0.6%, gap unchanged.

| | 2,000 cars | 1,400 cars |
| --- | --- | --- |
| Distance | -0.7% | +4.5% (two of three seeds) |
| Hard brakes over 3 m/s² per 1,000 car-steps | 0.675 against 0.801, -16% in every seed | 0.601 against 0.647, -7% (one seed of three) |
| Over 4.5 m/s² | -11% | +8.5% (small: 0.072 against 0.066) |
| Median gap between hivemind cars at speed | 0.58 s, unchanged | 0.56 s, unchanged |
| Collisions | 0 | 0 |

Report v6 against v5 as "same distance, less hard braking in dense traffic". The 1,400-car differences are inside the
run-to-run spread measured before this release (see 3).

## 3. Repeatable runs

The hivemind layers loop over sets of car ids, whose order changed with Python's per-process hash seed, so two runs
of the same hivemind arm, seed and settings differed (by up to 2.5% in distance and 28% in human missed splits on
three-seed means). Plain-AV and all-human runs were already repeatable. `sumo_sweep.py run` now starts every cell
with `PYTHONHASHSEED=0` (unless you set it yourself). Checked: two v5 runs now give identical samples.

**All runs from v5 and earlier carry that noise.** Differences of a few percent between hivemind arms in older runs
are not evidence.

## How to run it

Setup, commands and output files are those of release v3.

**Launcher** (`sweep-launcher.cmd`): under "More options", tick **Slow close-up (v6)**. The "Dense v6 test" preset
fills in 2,000 cars, 80% share, 3 seeds with v4, v5 and v6 ticked: plain AVs, v3, v4, v5 and v6 on identical
traffic (18 runs).

**Command line:**

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-tight-chain av-tight-brake-room av-v6 av-tight-app --tag <tag>

The no-link control at the tight gap is still `av-tight-app` (command line only). `smoke` now also runs `av-v6`.

## What is known so far (not results)

All with the junction hold, 80% share unless stated, 3 seeds on the PC, 40 minutes measured from minute 20.

- **v5 against v3:** distance +6.0% at 2,000 cars and +6.2% at 1,400; hard braking 2.7 and 2.4 times v3's. (Before
  the hold, v5 was +16% over v3 at 2,000: the hold helped v3 and cost v5. Quote the numbers with the hold.)
- **v6 against v3 and v5** (2,000 cars, same batch): distance +5.6% over v3 (two of three seeds) and -0.6% against v5;
  hard braking 2.3 times v3's and 13% below v5's (every seed). A repeated v6 run came out identical.
- **v5 against plain AVs at 1,400 cars, by share:** distance +11% / +31% / +47% / +75% at 25 / 50 / 80 / 100% (every
  seed), fuel per km -5% / -11% / -11% / -12%; hard braking grows with share (1.84 against 0.04 per 1,000 at 100%).
- **Light traffic** (cloud, one seed, 80%): free flow at 250 to 400 cars (fleet 53 to 55 mph; open 65-mph lanes
  reach about 61 mph), congestion sets in between 400 and 600. Hivemind gains +1 to 3% distance there and does not
  raise human missed exits; v5 costs about 2% fuel and 2 to 3 times the (small) hard braking. v5 is within about 1%
  of v3 below 1,400 cars.

## Known limits (read before writing a claim)

Every limit in the v3, v4 and v5 guides still applies. New or sharper in v6:

1. **Against the no-link control (`av-tight-app`, 2,000 cars, 80%, 3 seeds, 0 collisions):** v6 cuts hard braking
   85% (every seed) and standing time 19%, drives 4.5% further (two of three seeds) and uses 4.9% less fuel per km.
   But the control does not reach the same gap: its median gap at speed is 1.11 s against 0.57 s for v6, because
   lines do not form without the link. So it is not a pure "same gap, no link" comparison. Human cars miss more exits
   under v6 than under the control (+12% over all legs).
2. **Hard braking is still more than twice v3's**, and rises steeply with share.
3. **Human cars miss more exits at 2,000 cars.** Counted over the measured window: plain AVs 5.0, v3 8.0, v5 10.9 per
   100 human legs. At 1,400 cars there is no gap (4.8, 3.1, 3.4). Almost all of it is at two exits with standing
   queues (ends of w969805084 and w519326495). State the counting rule next to any missed-exit number: counting only
   arrived legs reverses the order and should not be used (a leg with a miss is less likely to finish in the window).
4. **The hold is a sim fix, not a driving feature.** Real drivers can change lanes late; the hold only stops SUMO
   finishing a change inside a junction where the map bans it. Lane changes still finish inside other junctions
   (about 180 to 340 per run), which have no ban.
5. **Seed 2 at 2,000 cars places 1,999 cars** in every arm (a placement limit). Comparisons are fair; totals for that
   seed are 0.05% short.
6. **Three seeds give a direction, not an interval.** Plan for 10 or more.
7. **In a fresh copy of the code, run one cell (or `smoke`) before a parallel sweep.** The first cells build the map;
   several starting at once can race on its `manifest.json` and one may fail (seen once on the PC; older releases
   have the same behaviour). Once built, parallel cells are fine.

## Checks for this release

See the pull request for the test and smoke output of the released commit.
