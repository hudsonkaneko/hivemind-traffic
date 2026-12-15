# Release v7: the link lets go of its braking gradually (December 15, 2026)

What this release is: release v6 (`documentation/release-v6.md`) plus one new hivemind arm, **`av-v7`** = `av-v6`
with the link's braking layer replaced by `traffic.sumo_link:LinkBrakeEase`. Every other arm, the junction lane hold
and repeatable runs are unchanged from v6, so v6 cells and v7 cells of the same arm and seed are comparable.

Read the v3 to v6 guides first; this page only covers what is new.

**The sweep to report has not been run for this release.** The numbers below are three-seed runs made while
building. They tell the analysis what to expect and are not results.

## 1. What changed: an eased let-off

| Arm | Treated cars are | Use |
| --- | --- | --- |
| `av-v7` | v6 with `LinkBrakeEase` in place of `LinkBrakeSmooth` | **the v7 hivemind arm** |
| `av-v6` | v6, unchanged | what the eased let-off adds |

Why: in v6 the link sends a linked car a lower speed while its hivemind leader brakes, and hands the car back to
SUMO's driver the step that stops. In merge queues (15 to 35 mph) a car could go from braking at about 3 m/s² to
SUMO's own acceleration in one 0.1 s step, then be braked again a moment later: a sawtooth that looks mechanical in
the 3D view and shows as high jerk.

How it drives: as v6, plus when the link stops braking a car, the car's braking is wound down at 4 m/s³ (for example
from 3 m/s² to 0 over 0.75 s) before SUMO takes over again. **Like v5 and v6, it can only slow a car**: it only ever
sends a speed lower than the car's current one, with SUMO's driver and safe-speed check on, and nothing is handed
over. run.json `layer_counts` gains `eased_steps` (car-steps spent winding down).

## 2. Measured while building

PC, 1,400 cars, 80% share, 3 seeds, 40 minutes measured from minute 20, with the junction hold, v3 / v6 / v6 with
the eased let-off in the same batch. 0 collisions in all 9 runs. Smoothness counts are for hivemind cars, per 1,000
hivemind car-steps.

| | v3 | v6 | v7 (eased) | v7 against v6 |
| --- | --- | --- | --- | --- |
| One-step let-offs (braking over 2 m/s² dropped in one step) | 0.12 | 1.28 | 0.15 | **-89%, every seed** |
| Sawtooth (brake over 2, ease, brake over 2 again within 1 s) | 0.10 | 0.60 | 0.16 | **-74%, every seed** |
| Jerk over 10 m/s³ | 3.7 | 12.8 | 8.0 | **-38%, every seed** |
| Hard brakes over 3 m/s² per car-hour (whole fleet) | 9.7 | 22.8 | 21.4 | -6% (not every seed) |
| Hard brakes over 4.5 m/s² | | | | +8% (not every seed) |
| Distance | 24,650 km | +4.1% over v3 | +5.6% over v3 | +1.4% (inside the seed spread) |

Fuel per km and time standing changed by 1.5% or less. Report v7 against v6 as "smoother braking (less jerk, no
sawtooth), same hard-braking count and distance".

## How to run it

Setup, commands and output files are those of release v3.

**Launcher** (`sweep-launcher.cmd`): under "More options", tick **Eased let-off (v7)**. The "Dense v7 test" preset
fills in 2,000 cars, 80% share, 3 seeds with v4, v5, v6 and v7 ticked: plain AVs, v3, v4, v5, v6 and v7 on identical
traffic (21 runs).

**Command line:**

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-tight-chain av-tight-brake-room av-v6 av-v7 av-tight-app --tag <tag>

The no-link control at the tight gap is still `av-tight-app` (command line only). `smoke` now also runs `av-v7`.

## Known limits (read before writing a claim)

Every limit in the v3 to v6 guides still applies. New in v7:

1. **It does not reduce how often cars brake hard.** The hard-braking count is within noise of v6's, so hard braking
   is still more than twice v3's. What it changes is how braking ends: fewer abrupt let-offs and sawtooth cycles.
2. **The smoothness counts (let-offs, sawtooth, jerk) come from a scratch probe** used while building, not from
   `sumo_sweep.py`'s columns. The sweep's own `jerk_over_10` and hard-brake columns cover the whole fleet.
3. **Measured at 1,400 cars only** (3 seeds). The 2,000-car check is in the pull request.
4. **In the 3D view, hard stops at the zipper merge n35 (8 to 9 m/s²) remain**; they are seen in every arm, v3
   included, and come from SUMO's own safe-speed check.

## Checks for this release

See the pull request for the test and smoke output of the released commit.
