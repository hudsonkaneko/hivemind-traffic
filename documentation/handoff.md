# Handoff guide: running the hivemind sweeps (releases v3, v4, v5)

Written December 13, 2026 for the person who runs the sweeps and writes the analysis. It is the one page to start
from. The release guides hold the detail and the measured tables: [v3](release-v3.md) (the simulation, every arm,
every output file), [v4](release-v4.md), [v5](release-v5.md). Where this page and a release guide disagree, this
page is newer.

The code is `main` (tag `v5`). Nothing here picks the experiment matrix (car counts, shares, seeds, primary
outcome): that is yours.

## 1. Install (checked on a fresh clone of tag v5)

    git clone https://github.com/hudsonkaneko/hivemind-traffic.git
    cd hivemind-traffic
    py -3.11 -m venv .venv-traffic
    .venv-traffic\Scripts\python.exe -m pip install -r requirements-ci.txt

On Linux or macOS: `python3.11 -m venv .venv-traffic`, then `.venv-traffic/bin/python -m pip install -r
requirements-ci.txt`. No `SUMO_HOME` is needed: the pip packages bring SUMO 1.27.1 with them.

- The environment **must be named `.venv-traffic` and sit in the project folder**, or the launcher will not find it.
- Python 3.11. SUMO must be 1.27.1 for cells to be comparable with ours; `requirements-ci.txt` pins it
  (`eclipse-sumo`, `libsumo`, `traci`, `sumolib`).
- The install downloads PyTorch (CPU build, from download.pytorch.org, about 200 MB). The sweep never trains
  anything, but the code imports it, so the sweep does not start without it. If that site is blocked on your
  network, `pip install torch==2.14.0` from PyPI works too (larger download).
- Every command below is run from the project folder with that Python (`.venv-traffic\Scripts\python.exe`, written
  as `python` from here on).
- `cell --out` must be a folder under the project's `outputs\`.

Not needed for sweeps and not in the repository: Isaac Sim (only for the live 3D view, section 7) and the car
models for it (local files, never pushed).

## 2. Check the machine (15 to 25 minutes)

    python experiments/sumo_sweep.py smoke

It runs 23 short cells (300 cars, 6 minutes, shares 0 / 50 / 100, every arm of section 4), two at a time, then
builds `outputs/sumo-sweep/smoke/cells.csv` and runs the strict check. A good run ends with
`23 cells, 0 problems, ... flags` and exit code 0. Flags that say "goal given with too little notice" are known and
harmless. A problem, a collision or a teleport is not: stop and report it.

Then, once per machine, the launcher's own test (about 5 minutes, prints PASS or FAIL):

    python tools/sweep_launcher/selftest.py

## 3. Run a sweep

**With the launcher (Windows).** Double-click `sweep-launcher.cmd`. Name the sweep, pick car counts, share and
seeds, press Start. The window shows the exact command it will run. Under "More options":

| Box | Adds arm | Release |
| --- | --- | --- |
| Compare hivemind ON vs OFF (ticked) | `av-off` and `av-hive` | v3 |
| Tight following (v4) | `av-tight-chain` | v4 |
| Link braking (v5) | `av-tight-brake-room` | v5 |
| Chain forming (old), Link outages, Each feature alone | side experiments | not a release arm |

The all-human run (share 0) is always added. Presets "Dense v4 test" and "Dense v5 test" fill in 2,000 cars, 80%,
3 seeds. **Set "Parallel jobs" to your core count minus 2** (the default 14 is for a 16-core PC, and the time
estimate assumes that PC). The launcher needs Edge or Chrome. It does **not** offer the no-link controls: add them
from the command line under the same name, then `collect` again (below).

**From the command line** (the same thing, any system; `^` continues a line in cmd, use `\` on Linux):

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 60 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-gap-app av-tight-chain av-tight-brake-room av-tight-app --tag my-sweep
    python experiments/sumo_sweep.py collect --tag my-sweep
    python experiments/sumo_sweep.py check --tag my-sweep --strict

- `--shares` must include `0` to get the all-human run. `--minutes` counts from the start; `--measure-from`
  (seconds) is the warm-up left out of every score. Dense cells need 60 minutes with `--measure-from 1200`.
- A stopped sweep resumes: the same command runs only the missing cells. Reusing a `--tag` adds to it.
- **Without `--arms`, `run` uses the v3 set only** (`av-off av-hive av-follow av-gap av-app av-gap-app`). The v4
  and v5 arms must be named.
- Price a sweep before starting it: `bench --arm av-hive --tag bench-mine`, then `plan ... --cost-from bench-mine`
  (table in the v3 guide). On the 16-core PC a 60-minute cell takes about 1.2 h at 1,400 cars and 2 h at 2,000,
  14 at a time.
- Results land in `outputs/sumo-sweep/<tag>/`. That folder is not in Git: back it up yourself.

### Recommended density (a recommendation: the matrix is your call)

Suggested levels for the atlas, from light to heavy:

| Level | Cars | What the traffic is like | Seeds |
| --- | --- | --- | --- |
| Light | 250 | free flow (250 to 400 cars): plain AVs average 53 to 55 mph, the open freeway about 61 mph | full |
| Onset | 500 | where queues start to form | full |
| Congested | 1,400 | standing queues; the main setting for hivemind claims | full |
| Stress | 2,000 | heavy queues; where the costs show | fewer |

What to expect at each level:

- **Light (250 to 400 cars; one seed, junction-fix build, 80% share, 0 collisions in 16 runs).** Hivemind neither
  helps nor hurts distance (+1 to 3%), and humans miss fewer exits. Its costs there: hard braking 2 to 3 times
  plain AVs' (small in absolute terms) and about +2% fuel for v5. Below 1,400 cars v5 is within about 1% of v3.
  This is the row that shows hivemind does no harm when there is nothing to fix. One seed only so far.
- **Congested (1,400 cars), with the full seed count.** Cheaper to run than 2,000, and the hivemind gain is about
  the same at both counts (v5 about +6% over v3 at 1,400 and at 2,000).
- **Stress (2,000 cars), with fewer seeds.** The human missed-exit gap appears only here, and hard braking is worst
  here. Human missed exits per 100 human trips in the measured window:

  | Cars | `av-off` | v3 `av-hive` | v5 `av-tight-brake-room` |
  | --- | --- | --- | --- |
  | 1,400 | 4.8 | 3.1 | 3.4 |
  | 2,000 | 5.0 | 8.0 | 10.9 |

- Why keep 2,000: dropping it would hide the weakest spot, and "what about heavier traffic?" is an obvious reviewer
  question. Several densities show how the gain changes with traffic, a stronger claim than any one count.

## 4. Which arm is which

All arms share one cohort per seed and car count (same places, goals and treated cars), so compare arms **within
a seed**. Share 0 is arm `none`.

| Arm | What the treated cars do | Role |
| --- | --- | --- |
| `none` (share 0) | every car is a human driver | all-human base |
| `av-off` | uniform automated driver, 1.5 s gap, no cooperation | **the baseline for every hivemind claim** |
| `av-hive` | `av-off` + 0.8 s gap behind a hivemind car + rerouting on shared road speeds | **v3 hivemind arm** |
| `av-gap-app` | `av-off` + 0.8 s behind anyone + a navigation app | no-link control of v3 (command line only) |
| `av-tight-chain` | `av-off` + 0.4 s setting behind a hivemind car + rerouting + lines forming | **v4 hivemind arm** |
| `av-tight-brake-room` | v4 + the link brakes a follower early + room for a merging human | **v5 hivemind arm** |
| `av-tight-app` | `av-off` + 0.4 s behind anyone + a navigation app | no-link control of v4 and v5 (command line only) |

Parts and side arms (`av-follow`, `av-reroute`, `av-app`, `av-gap`, `av-tight`, `av-tight-brake`, `av-tight-room`,
`hive-off`, and more) are listed in the v3, v4 and v5 guides.

Two rules:

- **Report a no-link control beside every hivemind arm.** Most of the gain needs no communication (short gaps and
  rerouting do it). What the link adds is measured as hivemind arm against its control.
- **`av-hive` has meant different things in older tags.** Never mix cells from before release v3 with new ones.
  `run.json` in each cell records the layer stack and the code commit.

A next release (v6) is being tested: it holds cars in their lane for the last stretch before ten junctions, to
remove the rare junction collision of section 6. If it ships it changes how **every** arm drives near those
junctions, so cells from v5 and v6 must not be mixed in one comparison.

## 5. What the output columns mean

Everything is per cell in `outputs/sumo-sweep/<tag>/n<cars>/seed-<NN>/p<share>/<arm>/`, and `cells.csv` per tag has
one row per cell. File-by-file list: v3 guide, "Output files". The seed is the statistical unit: pair within a seed
and car count, never pool cars across seeds.

**Use these (whole fleet, every car over the measured window, no selection):**

| Column in `cells.csv` | Meaning |
| --- | --- |
| `all_vkm_per_h` | vehicle-km driven per hour by the whole fleet. The main throughput measure |
| `all_mean_speed_m_s` | mean network speed. Cars never leave the loop, so this, vehicle-km and total delay are one measure |
| `all_l_per_100km` | fleet fuel per distance |
| `all_standing_share` | share of time standing (stop-and-go shows here) |
| `all_hard_brakes_3_per_1k` | brakes over 3 m/s² per 1,000 car-steps |
| `collisions` | collisions in the cell. Must be reported per run |
| `flow_<bottleneck>_per_h` | cars per hour through one of five bottlenecks (`_hm_` and `_reg_` split it). A capacity only while `flow_<bottleneck>_queued` is near 1 |

The same columns exist with `hm_` (hivemind cars only) and `reg_` (human cars only) in place of `all_`.

**Use with care (matched goal legs):** the `vsav_`, `vs0_` and `vsoff_` blocks pair leg k of the same car in two
runs (`..._leg_travel_s_mean`, `..._leg_l_per_100km`, each with a `_base` twin). `vsav_` pairs with `av-off` at the
same share and is the right pairing for a hivemind claim. **At 1,400 cars and above these are biased**: only about
a third of legs finish in both runs, and those are not a fair sample. In our dense runs they pointed the opposite
way from the whole-fleet measures. Below about 1,000 cars they are usable; state the car count and `legs_both`
with any figure.

**Missed exits:** `all_leg_missed_splits`, `hm_...`, `reg_...`. The release guides quote missed-split numbers
counted in different ways (all legs, counted legs, humans only), so they do not match each other. Compare this
column only between arms of one sweep, and for humans use a rate: `reg_leg_missed_splits` per 100
`reg_legs_counted`.

## 6. Known issues (state these with any result)

1. **Humans miss more exits under v4 and v5, at 2,000 cars only.** At 2,000 cars and 80% share, per 100 human goal
   legs (all legs of the run): 5.4 with `av-off`, 5.5 with v3, 7.2 with v4, 6.7 with v5. Counted per 100 human trips
   in the measured window only, the same comparison reads 5.0 / 8.0 / 10.9 for `av-off` / v3 / v5, and at 1,400
   cars there is no gap (4.8 / 3.1 / 3.4). The two countings give different numbers, so **always state which
   counting a missed-exit figure uses, next to the number.** Nearly all of the extra misses (92 of 93, v5 against v3) are at
   two short exit roads with a standing queue, which gets longer because more traffic arrives. Elsewhere human miss
   rates are flat or lower, and humans still drive more distance under v5 than under v3. This replaces the line in
   the v5 guide that blamed tight lines being hard to merge into. Report it openly, broken down by exit.
2. **Hard braking rises with the tighter arms.** Per 1,000 car-steps at 2,000 cars and 80%: `av-off` 0.05, v3
   0.29, v4 1.81, v5 0.69. So v5 is 2.4 times v3 and v4 is 6 times v3. The no-link controls are worse (0.50 and
   5.05). It grows with the share.
3. **A rare side collision inside a junction.** SUMO lane changes take about 3 s and can finish inside a junction.
   Seen once in about 75 dense runs, in an arm that was not released; the cause applies to every arm. Count
   collisions per run (`collisions` in `cells.csv`, ids in `run.json`), always run `check --strict`, and report any
   collision as a finding next to `av-off` of the same seed. The fix is the v6 candidate of section 4.
4. **Few conditions are measured.** The release guides give v5 at 2,000 cars, 80% share, 3 seeds, and v4 against
   `av-off` also at 1,000 and 1,400 cars for shares 25 / 50 / 100; the density figures in section 3 add 1,400 cars
   at 80%. Anything else is new ground.
5. **v5 is "same distance as v4, much smoother", not faster.** Its +3.6% distance over v4 is inside the seed spread.
6. **Hivemind arms were not bit-repeatable before the v6 fix.** The same arm and seed run twice could differ by up
   to 2.5% in distance. Until v6, treat differences of a few percent between arms as noise, trust means over seeds,
   not one cell, and plan for 10 or more seeds (three give a direction).
7. **Safety of the short gap is not shown by the loop.** SUMO cars are collision-free at these gaps with or
   without the link. The safety claim rests on the separate braking model (`experiments/shared_brake_test.py`).
8. **The v5 against no-link control comparison needs a re-run on v6.** The figures in the v5 guide (`av-tight-app`:
   v5 +11% distance, -86% hard braking) were run before the junction fix, which changes how every arm drives near
   ten junctions. Re-run both arms on the same release before quoting that comparison.
9. **Absolute flows are not realistic.** The I-10 eastbound lane drop passes about 720 cars per lane per hour, a
   property of how SUMO merges there. Quote changes between arms, not absolute capacity.

The full lists are "Known limits" in each release guide.

## 7. Live 3D view

Needs Isaac Sim on a Windows PC with a GPU; the command is in the v3 guide. It shows the v3 arm, is for looking
only, and writes no data.

## 8. What the clean-install test covered (December 13, 2026)

A fresh clone of tag `v5` on Linux (Python 3.11, 4 cores), following the release guides only. Two gaps stopped
every run and are fixed in this guide and in `requirements-ci.txt`: `libsumo` was not installed, and PyTorch was
not mentioned. After that:

- `smoke`: 23 cells, 0 problems, 0 collisions, 15 minutes at 2 jobs.
- A small sweep (300 cars, shares 0 and 80, 2 seeds, 6 minutes, arms `av-off av-hive av-tight-chain
  av-tight-brake-room av-tight-app`), then `collect` and `check --strict`: 12 cells, 0 problems.
- `tools/sweep_launcher/selftest.py`: PASS.
- Every `cells.csv` column named in section 5 exists.

Not covered: Windows itself (the `.cmd` launcher and its window were last checked on the 16-core PC for releases
v3 to v5), and the Isaac view.
