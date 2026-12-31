# Handoff guide: running the hivemind sweeps (releases v3 to v8)

The one page to start from, for the person who runs the sweeps and writes the analysis. Updated December 29, 2026
for release v8. The release guides hold the detail and the measured tables: [v3](release-v3.md) (the simulation,
every arm, every output file), [v4](release-v4.md), [v5](release-v5.md), [v6](release-v6.md),
[v7](release-v7.md), [v7.1](release-v7.1.md) and [v7.2](release-v7.2.md) (both the 3D view only: no arm or cell
changed), [v8](release-v8.md) (a new hivemind arm, `av-v8`: merging while moving; no other arm or cell changed).
Where this page and a release guide disagree, this page is newer.

The code is release v8: the tag `v8` and its GitHub Release, or `main`, which can be newer (the
[change log](CHANGELOG.md) lists what changed since). v8's driving code is commit `6858a02`; the tag also holds the
3D view and install fixes made after it (December 29 to 31). Nothing here picks the experiment matrix (car counts,
shares, seeds, primary outcome): that is yours.

## 1. Install

    git clone https://github.com/hudsonkaneko/hivemind-traffic.git
    cd hivemind-traffic
    py -3.11 -m venv .venv-traffic
    .venv-traffic\Scripts\python.exe -m pip install -r requirements-ci.txt

On Linux or macOS: `python3.11 -m venv .venv-traffic`, then `.venv-traffic/bin/python -m pip install -r
requirements-ci.txt`. No `SUMO_HOME` is needed: the pip packages bring SUMO 1.27.1 with them.

- The environment **must be named `.venv-traffic` and sit in the project folder**, or the launcher will not find it.
- Python 3.11. SUMO must be 1.27.1 for cells to be comparable with ours; `requirements-ci.txt` pins it
  (`eclipse-sumo`, `libsumo`, `sumo-data`, `traci`, `sumolib`).
- The install downloads PyTorch (CPU build, from download.pytorch.org, about 200 MB). The sweep never trains
  anything, but the code imports it, so the sweep does not start without it. If that site is blocked on your
  network, `pip install torch==2.14.0` from PyPI works too (larger download).
- Every command below is run from the project folder with that Python (`.venv-traffic\Scripts\python.exe`, written
  as `python` from here on).
- `cell --out` must be a folder under the project's `outputs\`.

Not needed for sweeps and not in the repository: Isaac Sim (only for the live 3D view, section 7) and the car
models for it (local files, never pushed).

## 2. Check the machine (a few minutes on a 16-core PC, about 20 on 4 cores)

    python experiments/sumo_sweep.py smoke

Run this first in every fresh copy: it also builds the map. Every `run` (and so `smoke`, `bench` and the launcher)
builds the map's shared files once before it starts any cell; before December 30 each cell built them, and the
first `smoke` on a fresh clone with 30 cells at a time failed 15 of 29 cells reading half-written files. Two sweeps
started at the same moment on an unbuilt map can still collide: start the second once the first is running cells.

It runs 29 short cells (300 cars, 6 minutes, shares 0 / 50 / 100; every release arm of section 4, the no-link
controls and the v3 parts), as many at once as the machine has logical processors minus two (`--jobs`; 30 on a
16-core PC with 32 threads, 2 on 4 cores), then builds `outputs/sumo-sweep/smoke/cells.csv` and runs the strict
check. A good run ends with `29 cells, 0 problems, ... flags` and exit code 0. Flags that say "goal given with too
little notice" are known and harmless. A problem, a collision or a teleport is not: stop and report it.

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
| Slow close-up (v6) | `av-v6` | v6 |
| Eased let-off (v7) | `av-v7` | v7 |
| Moving merges (v8) | `av-v8` | v8 |
| Chain forming (old), Link outages, Each feature alone | side experiments | not a release arm |

The all-human run (share 0) is always added. The "Dense v7 test" preset fills in 2,000 cars, 80%, 3 seeds with
v4 to v7 ticked: plain AVs, v3, v4, v5, v6 and v7 on identical traffic (21 runs); "Dense v8 test" does the same
with v7 and v8 ticked (15 runs). **Set "Parallel jobs" to your
core count minus 2** (the default 14 is for a 16-core PC, and the time estimate assumes that PC). The launcher
needs Edge or Chrome. It does **not** offer the no-link controls: add them from the command line under the same
name, then `collect` again (below).

**From the command line** (the same thing, any system; `^` continues a line in cmd, use `\` on Linux):

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-tight-chain av-tight-brake-room av-v6 av-v7 av-v8 av-tight-app --tag my-sweep
    python experiments/sumo_sweep.py collect --tag my-sweep
    python experiments/sumo_sweep.py check --tag my-sweep --strict

- `--shares` must include `0` to get the all-human run. `--minutes` counts from the start of the run;
  `--measure-from` (seconds) is the warm-up left out of every score. Congestion builds for 10 to 20 minutes, so
  dense cells need `--measure-from 1200`. The release checks used `--minutes 40 --measure-from 1200` (the
  launcher's default); longer runs give more measured time per cell.
- A stopped sweep resumes: the same command runs only the missing cells. Reusing a `--tag` adds to it.
- **Without `--arms`, `run` uses the v3 set only** (`av-off av-hive av-follow av-gap av-app av-gap-app`). The v4
  to v8 arms must be named.
- Repeat runs are identical from v6 on (`run` starts every cell with `PYTHONHASHSEED=0`): re-running a cell gives
  the same numbers, so more seeds, not repeats, give more information.
- Price a sweep before starting it: `bench --arm av-hive --tag bench-mine`, then `plan ... --cost-from bench-mine`
  (table in the v3 guide). On the 16-core PC one simulated minute takes about 1.2 wall minutes at 1,400 cars and
  1.9 at 2,000, 14 cells at a time.
- Results land in `outputs/sumo-sweep/<tag>/`. That folder is not in Git: back it up yourself.

### Recommended density (a recommendation: the matrix is your call)

Suggested levels for the atlas, from light to heavy:

| Level | Cars | What the traffic is like | Seeds |
| --- | --- | --- | --- |
| Light | 250 | free flow (250 to 400 cars): plain AVs average 53 to 55 mph, the open freeway about 61 mph | full |
| Onset | 500 | queues start to form (congestion sets in between 400 and 600) | full |
| Congested | 1,400 | standing queues; the main setting for hivemind claims | full |
| Stress | 2,000 | heavy queues; where the costs show | fewer |

What to expect at each level:

- **Light (250 to 400 cars; one seed, 80% share, with the junction hold, 0 collisions in 16 runs).** Hivemind
  neither helps nor hurts distance (+1 to 3%), and humans do not miss more exits. Its costs there: hard braking 2
  to 3 times plain AVs' (small in absolute terms) and about +2% fuel for v5. Below 1,400 cars v5 is within about 1%
  of v3. This is the row that shows hivemind does no harm when there is nothing to fix. One seed only so far.
- **Congested (1,400 cars), with the full seed count.** Cheaper to run than 2,000, and the hivemind gain over v3 is
  about the same at both counts (v5 +6.2% at 1,400, +6.0% at 2,000, with the junction hold).
- **Stress (2,000 cars), with fewer seeds.** The human missed-exit gap appears only here, and hard braking is worst
  here. Human missed exits per 100 human legs, counted over the measured window (all legs, arrived or not):

  | Cars | `av-off` | v3 `av-hive` | v5 `av-tight-brake-room` |
  | --- | --- | --- | --- |
  | 1,400 | 4.8 | 3.1 | 3.4 |
  | 2,000 | 5.0 | 8.0 | 10.9 |

- Why keep 2,000: dropping it would hide the weakest spot, and "what about heavier traffic?" is an obvious reviewer
  question. Several densities show how the gain changes with traffic, a stronger claim than any one count.

## 4. Which arm is which

All arms share one cohort per seed and car count (same places, goals and treated cars), so compare arms **within
a seed**. Share 0 is arm `none`. Each hivemind arm from v5 on is the one before it plus one layer, so neighbouring
arms show what each layer adds.

| Arm | What the treated cars do | Role |
| --- | --- | --- |
| `none` (share 0) | every car is a human driver | all-human base |
| `av-off` | uniform automated driver, 1.5 s gap, no cooperation | **the baseline for every hivemind claim** |
| `av-hive` | `av-off` + 0.8 s gap behind a hivemind car + rerouting on shared road speeds | v3 hivemind arm |
| `av-gap-app` | `av-off` + 0.8 s behind anyone + a navigation app | no-link control of v3 (command line only) |
| `av-tight-chain` | `av-off` + 0.4 s setting behind a hivemind car + rerouting + lines forming | v4 hivemind arm |
| `av-tight-brake-room` | v4 + the link brakes a follower early + room for a merging human | v5 hivemind arm |
| `av-v6` | v5 + a linked car closes on its hivemind leader slowly | v6 hivemind arm |
| `av-v7` | v6 + when the link stops braking a car, the braking is eased off instead of dropped at once | v7 hivemind arm |
| `av-v8` | v7 + hivemind cars behind a car that needs their lane make room at speed (a regular car is given more room, a car asks ahead of time before a lane that ends, and the speed is worked out with SUMO's braking figure for each car), and a line opens a slot before a zipper merge | **v8 hivemind arm (latest)** |
| `av-v8-first`, `av-v8-room`, `av-v8-ahead` | `av-v8` as it was first checked, without those three corrections, and the two steps from it to v8 | **not release arms**: in the tree so that the tables of [moving-merge-v8.md](moving-merge-v8.md) can be run again. Over thirty seeds of the view's traffic 618, 205 and 67 full stops (v8 55, v7 1,705) |
| `av-v8-pace`, `av-v8-own-pace`, `av-v8-next` | corrections that were measured and left out of v8 | **not release arms** ([moving-merge-v8.md](moving-merge-v8.md), sections 8 and 9) |
| `av-tight-app` | `av-off` + 0.4 s behind anyone + a navigation app | no-link control of v4 to v8 (command line only) |

Parts and side arms (`av-follow`, `av-reroute`, `av-app`, `av-gap`, `av-tight`, `av-tight-brake`, `av-tight-room`,
`hive-off`, and more) are listed in the release guides.

Three rules:

- **Report a no-link control beside every hivemind arm.** Most of the gain needs no communication (short gaps and
  rerouting do it). What the link adds is measured as hivemind arm against its control.
- **Do not mix cells from before v6 with cells from v6 on.** v6 added a junction lane hold that changes how every
  arm drives, plain AVs and all-human traffic included (section 6). v6, v7 and v8 cells of the same arm and seed
  are comparable.
- **`av-hive` has meant different things in tags before v3.** `run.json` in each cell records the layer stack, the
  code commit and the `junction_hold` block, so a cell's build can always be checked.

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
counted in different ways (all legs of the run, legs in the measured window, humans only), so they do not match
each other. Compare this column only between arms of one sweep, and for humans use a rate: `reg_leg_missed_splits`
per 100 `reg_legs_counted`. Do not count only arrived legs: that reverses the order of the arms, because a leg with
a miss is less likely to finish inside the window.

**Smoothness:** the sweep's own columns are `jerk_over_10` and the hard-brake counts, for the whole fleet. The
let-off and sawtooth counts in the v7 guide came from a separate probe used while building and are not columns.

## 6. Known issues (state these with any result)

1. **Humans miss more exits at 2,000 cars.** Per 100 human legs over the measured window: `av-off` 5.0, v3 8.0,
   v5 10.9; at 1,400 cars there is no gap (4.8, 3.1, 3.4). Over all legs of the run at 2,000 cars: v3 6.02, v6
   7.13, v7 6.40. Almost all of the extra misses are at two short exit roads with a standing queue (the ends of
   `w969805084` and `w519326495`), which is longer because more traffic arrives; elsewhere human miss rates are flat
   or lower. With v8 over ten seeds: 9.8 against v7's 8.7 per 100 human legs of the measured window, not told apart
   (x 1.13, 0.95 to 1.36). A missed exit is a car that came to a stand in the last 100 m of a lane that does not
   lead where it is going; in logged runs of v7 and v8 the lane it needed was a standing or crawling queue beside
   it in 96% and 97% of the cases ([moving-merge-v8.md](moving-merge-v8.md), section 9). **State the counting
   next to every missed-exit number**, and report the two exits separately.
2. **Hard braking is about twice v3's.** Over 3 m/s², per 1,000 car-steps, 2,000 cars, 80%, with the junction hold:
   v3 0.30, v5 0.81, v6 0.71, v7 0.61. The hardest brakes (over 4.5 m/s²) stay about 3.6 times v3's (v7 0.050
   against 0.014). Hard braking rises steeply with the share (v5 at 1,400 cars, 100%: 1.84 against 0.04 for plain AVs).
3. **The junction lane hold (v6 on) is a sim fix, not a driving feature.** SUMO lane changes take 3 s and are not
   re-checked once started, so before v6 a change could finish inside a junction where the map bans it (one side
   collision in about 75 dense runs). From v6, cars keep their lane for the last 1.7 s + 5 m before those ten
   junctions: 0 such lane changes and 0 collisions in 51 PC runs. Lane changes still finish inside other junctions,
   which have no ban. Count collisions per run anyway (`collisions` in `cells.csv`, ids in `run.json`), always run
   `check --strict`, and report any collision as a finding next to `av-off` of the same seed.
4. **Runs from v5 and earlier carry noise.** Before v6, two runs of the same hivemind arm and seed differed by up to
   2.5% in distance. Differences of a few percent between hivemind arms in older runs are not evidence.
5. **The no-link control does not reach the same gap.** Against `av-tight-app` (2,000 cars, 80%, 3 seeds, with the
   hold) v6 cuts hard braking 85% in every seed and drives 4.5% further, but the control's median gap at speed is
   1.11 s against 0.57 s, because lines do not form without the link. It is not a pure "same gap, no link"
   comparison, and humans miss 12% more exits under v6 than under the control.
6. **Few conditions are measured.** v6 and v7 at 80% share, 1,400 and 2,000 cars, 3 seeds; v8 at 80% share, 2,000
   cars (ten seeds) and 1,400 cars (three seeds), and in the 3D view's traffic (600 cars, 50%, thirty seeds); v5
   also at 1,400 cars for shares 25 / 50 / 80 / 100; light traffic at one seed. Anything else is new ground. Three
   seeds give a direction, not an interval: plan for 10 or more.
7. **Safety of the short gap is not shown by the loop.** SUMO cars are collision-free at these gaps with or
   without the link. The safety claim rests on the separate braking model (`experiments/shared_brake_test.py`,
   `documentation/shared-brake-test-v01.md`).
8. **Absolute flows are not realistic.** The I-10 eastbound lane drop passes about 720 cars per lane per hour, a
   property of how SUMO merges there. Quote changes between arms, not absolute capacity.
9. **Seed 2 at 2,000 cars places 1,999 cars** in every arm (a placement limit). Comparisons are fair; that seed's
   totals are 0.05% short.
10. **Most of the fleet's traffic is on the return loops.** The four five-lane return loops and their joins close the
    map. They are half of the road that goals are drawn on and carry 64% of the car-time and 70% of the distance at
    2,000 cars (56% and 70% at 1,400). Every column of the sweep is fleet-wide. v7 and v8 were scored by road once
    (ten seeds at 2,000 cars, three at 1,400; [release-v8.md](release-v8.md), "Denser traffic"): v8's gains over v7
    hold on the real roads alone, hard brakes are fewer on the real roads and more on the loops, and missed exits are
    nearly all on real roads. The scorer is not in the tree. **Say which roads a figure covers.**

The full lists are "Known limits" in each release guide.

## 7. Live 3D view

Needs Isaac Sim on a Windows PC with a GPU, and `.venv-traffic` from section 1.

**Installing Isaac Sim.** The view has only been run with Isaac Sim 6.0.1 (release candidate 7, on the PC that
checks each release); 6.1 to 6.3 have not been tried. NVIDIA's steps for 6.0.1: download the Windows standalone zip,
extract it to `C:\isaacsim` and run `post_install.bat` there
([quick install](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/quick-install.html)). The launcher
looks for `C:\isaacsim\python.bat`. Installed elsewhere, type the path into its "Isaac Sim Python" box (it shows only
when Isaac Sim is not found there), or, to keep it, copy `hivemind.example.json` to `hivemind.local.json` and set
`isaac_root` to the Isaac Sim folder.

Open `view-launcher.cmd` (separate
from the sweep launcher). It always runs the latest release's hivemind layers on SUMO's own driver (`LATEST_ARM` in
`experiments/sumo_sweep.py`, now `av-v8`; its title shows at the top of the window): choose the cars, the hivemind
share and the map, then press Start. **City model**, ticked by default, draws the textured city
(`highway_usd/la_10_110_city/`: the same roads and lanes as the model SUMO runs on); unticked, the standard model.
**Copy command** copies the exact command, and `python tools/view_launcher/launcher.py --print` prints it. An older
release, another scene or another starting camera is a command-line option of the viewer: `--behaviour` takes an
arm's layers from `ARMS` in `experiments/sumo_sweep.py` without `traffic.driver_traits:UniformAV+`, and without
`--behaviour` the viewer runs the v3 layers. A hivemind car with no link drawn carries a small green dot over
its roof, which fades out while one of its links is drawn; the panel's **Lone-car dots** button switches the dots
([v7.2 guide](release-v7.2.md)). It is a kinematic replay of SUMO, not physics, for looking only, and writes no
data. Hard stops at the zipper merge n35 (8 to 9 m/s²) show in every
arm, v3 included; they come from SUMO's own safe-speed check.

**On a new PC the cars are blocks.** The detailed car models are local files, never in the repository, so the
launcher greys out "Detailed car models (not prepared on this PC: blocks)": hivemind cars are yellow blocks with a
white node on the roof, human cars white blocks, and the links between hivemind cars coloured lines. The city comes
up first with empty roads; the cars appear once the traffic side has placed them, about 45 seconds after Start on
the 16-core PC (Isaac Sim ready in 15 s, traffic in 29 s; Isaac's caches were already warm there, so a first start
of a new Isaac Sim install may take longer).

## 8. What was checked on a clean install

- **December 13, tag v5** (Linux, Python 3.11, 4 cores), following the release guides only. Two gaps stopped every
  run and are fixed in `requirements-ci.txt` and this guide: `libsumo` was not installed, and PyTorch was not
  mentioned. After that: `smoke` 23 cells, 0 problems; a small sweep of the v3 to v5 arms with `collect` and
  `check --strict`, 12 cells, 0 problems; `tools/sweep_launcher/selftest.py` PASS; every `cells.csv` column named
  in section 5 exists. On Windows, `libsumo` from pip also failed to load its DLLs; `traffic/__init__.py` now points
  it at the eclipse-sumo wheel's, and the Windows CI job runs the libsumo tests.
- **December 15, v7 with this guide** (same machine, fresh clone): `smoke` 27 cells (every arm through `av-v7`), 0 problems, 0 flags, 0 collisions, 20 minutes at 2 jobs.
- **December 29 and 30, v8 on Windows 11** (the 16-core PC, 32 threads; a fresh clone of `main` at `6858a02` in a
  folder of its own, a new `.venv-traffic`, the PC's own SUMO install hidden). The install took 2 minutes with no
  error. The first `smoke` failed 15 of its 29 cells: 30 cells at a time each built the map and read each other's
  half-written files. A second run passed (29 cells, 0 problems, 0 flags, 3 minutes). With the map now built before
  the cells start (section 2), `smoke` on a fresh copy passed first time (29 cells, 0 problems, 0 flags, 6 minutes,
  every result column the same as before). `selftest.py` PASS in 2.5 minutes; `python -m pytest -q` 266 passed,
  16 skipped; `tools/repo_audit.py` clean. The 3D view, with the launcher's default command: block cars as section 7
  says, 600 cars, 300 of them hivemind, about 30 frames per second, 0 collisions and 0 teleports in 97 simulated
  seconds. Opened with `view-launcher.cmd` (the window as it was before December 31), it greyed out "Detailed car models (not prepared on this PC:
  blocks)" and showed `--vehicle proxy` in its command; Start opened the view, with cars on the road 42 seconds
  later, about 25 frames per second, 0 collisions and 0 teleports in 306 simulated seconds. The viewer had fallen
  back to the maintainer's checkout for the car models; it now uses only the checkout's own, or for a git worktree
  its main checkout's.

Not covered here: a first start of a newly installed Isaac Sim.
