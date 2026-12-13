# Release v2: the hivemind sim on SUMO's own driver (December 11, 2026)

What this release is: the LA sandbox with **every car one of SUMO's own drivers**, human-like drivers for regular
cars, one uniform automated driver for hivemind cars, close following as the hivemind behaviour, and the sweep and
scoring runner that measures it. It replaces release v1 (the Python rule driver, `documentation/release-v1.md`),
which stays in the repository and is not used by anything below.

**No sweep has been run for this release.** The numbers quoted under "What is known so far" are three-seed runs
made while building; they are there to tell the analysis what to expect, not as results.

Built from `sumo-base-hivemind` at fe623a0 (formerly `claude/project-thread-wubp25`), plus the live Isaac view
(`sumo-isaac-live-view`, PR 141) and early lane planning (`sumo-early-lane-planning`, PR 139).

## The simulation, end to end

One cell is one SUMO run of the whole LA I-10/I-110 model (`traffic/la_sandbox.py`, network folder
`la-sandbox-net-04`, with posted speed limits: `documentation/posted-limits-v01.md`), stepped at 0.1 s.

1. **Cohort.** `--total` cars are placed from the seed at random places kept clear of lane ends. Places, start
   speeds and goals depend on the seed and the car count only, never on the share or the arm.
2. **Goals.** Every car, regular or hivemind, drives to goal after goal for the whole run. A new goal is 2 to 8 km
   away by its route and gives at least 1,000 m, plus 500 m per lane to cross, before the first split that needs a
   lane change (`GoalRule` in `experiments/sumo_sweep.py`).
3. **Regular cars: humans in optimal condition** (`--drivers baseline-v4`, the default; `traffic/driver_traits.py`).
   SUMO's IDM with traits drawn per car (time gap, acceleration, braking, desired speed, lane-change traits), plus
   human-like perception errors on the gap and speed difference. Attentive, not aggressive and not distracted.
   Reaction time is 0.1 s for everyone (see the limits).
4. **Share p.** The hivemind cars are a nested random draw: the seed's one ranking of all places, the first
   k = floor(pN + .5) treated. Every car treated at 25% is treated at 50%.
5. **Hivemind cars: one uniform automated driver** (`traffic.driver_traits:UniformAV`): exact sensing, the same
   traits for every car, 1.5 s time gap.
6. **Hivemind behaviour: close following** (`traffic.sumo_follow:CloseFollow`): a hivemind car keeps a 0.8 s time
   gap **only behind another hivemind car**, and its own 1.5 s gap behind anyone else. SUMO's car-following, safe
   speed and lane-change checks stay on throughout.
7. **Scoring.** Every goal leg of every car (travel time, delay, fuel, hard braking, jerk, missed exits), cars per
   hour through five bottlenecks, collisions with ids, and the atlas's fixed-window burden J.

## Arms

Share 0 (arm `none`: every car human) is run once per seed and car count and is the base of every pair.

| Arm | Treated cars are | Use |
| --- | --- | --- |
| `none` (share 0) | nobody treated | the all-human base |
| `av-off` | the uniform automated driver, no cooperation | what automation alone does |
| `av-hive` | `av-off` + close following (0.8 s only behind a hivemind car) + rerouting on the travel times hivemind cars share (`traffic.sumo_reroute:RerouteSolo`) | **the hivemind arm** (since Dec 12) |
| `av-follow` | `av-off` + close following only | the first part alone (this was `av-hive` in release v2 as first merged) |
| `av-reroute` | `av-off` + rerouting only | the second part alone, optional |
| `av-app` | `av-off` + the automated cars reroute alone with a navigation app, humans keep their routes (`RerouteAppAV`) | control: rerouting with no hivemind |
| `av-nav` | as `av-app`, and every human uses the app too (`RerouteNavApp`) | option, not in the default arms (the user, December 12: humans mostly drive their daily route without a map) |
| `av-gap` | `av-off` + 0.8 s behind anyone, all the time (`traffic.sumo_queue:ShortGapAlways`) | control: a short gap with no cooperation |
| `av-gap-app` | `av-gap` + `av-app` together | control for `av-hive` as a whole; required next to any combined figure |
| `av-gap-nav` | `av-gap` + `av-nav` together | option: the same with humans on the app |
| `av-gap-queue` | `av-off` + 0.8 s behind anyone, only when leaving a queue (`traffic.sumo_queue:QueueAnyLeader`) | second control, optional |
| `hive-off` | plain human cars, nothing touched | the A/A arm: must drive exactly as share 0 (`check` proves it) |

`run` uses `av-off av-hive av-follow av-gap av-app av-gap-app` unless `--arms` says otherwise.

**What may be claimed (Hudson agreed the wording, Dec 12).** The hivemind arm's capacity and trip-time gains come from
the short gap and from rerouting. Neither needs communication to produce the gain: `av-gap` (a short gap behind
anyone) and `av-nav` (everyone reroutes alone) did as well in 3-seed runs, so both controls go in every reported
sweep. The cooperation claim is about safety: the link keeps a 0.8 s gap safe for a car that reacts slowly (about
1 s) or brakes weaker than the car ahead (`documentation/shared-brake-test-v01.md`). Its limits: with fast sensors
and equal brakes the gap is safe without the link, and that test is a separate small model, not the SUMO loop.
Never write that communication produces the speed-up.

Dec 12 note: `av-hive` = close following + `RerouteSolo` has not itself been run on 3 seeds; the measured
combination was close following + the coordinated split (`RerouteSplit`): goals +29%, matched trip time -11.4% at
80% share. Solo and split were level on their own, so the same is expected, not shown. The rerouting code is probe
quality (no tests; it sets a leg's route directly).

**The headline comparison is `av-hive` against `av-off` at the same seed and share** (`vsav_` columns in
cells.csv). Comparing either against share 0 mixes in the difference between the automated driver and the human
model, which is a modelling choice (see the limits).

`av-hive` changed meaning in this release. On the build branch it was the v01 gap-request layer
(`traffic.sumo_hive:SumoHive`), which measured worse than no layer; that stack is now `av-hive-v01`. The build
branch's ad-hoc names map as: `av-follow` is now `av-hive`, the batches' `av-gap` is `av-gap`. Do not mix cells
from tags run before this release with cells run after it under the name `av-hive`; `run.json` records the layer
stack (`layers`) for every cell.

Optional arms, not part of the default set, added with `--arm-spec NAME=module:Class[+module:Class]`:

- **Early lane planning** (`documentation/early-lane-planning-sumo-v01.md`):
  `--arm-spec av-lanes=traffic.driver_traits:UniformAV+traffic.sumo_lanes:EarlyChangeNoPin`. About a sixth fewer
  missed exits for hivemind cars, no gain in time per goal, and at 1,000 cars regular cars miss more. Not tested
  stacked with close following.
- **Queue discharge, zipper merge, the guard** (`traffic/sumo_queue.py`, `traffic/sumo_zipper.py`,
  `traffic/sumo_hive.py`): built and tested, kept as code. Close following already includes queue discharge (do not
  stack the two). The zipper measured flat. The guard (`IntentAheadGuard`) had one untraced rear-end collision at
  80% share and is **not** recommended.

Sensitivity variants of the human model, by `--drivers`: `baseline-v3` (no perception errors, old start places),
`baseline-v3h` (slower human reflexes; gives an untrusted missed-exit artefact in mixed traffic, do not quote),
`baseline-v3-a10/-a15/-a20` (human acceleration). The split-reflex variants (PR 138) are not in this release.

## How to run it

Setup (Windows workstation, Python 3.11 or later; the PC's `.venv-traffic` already has this):

    py -3.11 -m venv .venv-traffic
    .venv-traffic\Scripts\python.exe -m pip install -r requirements-ci.txt

SUMO must be 1.27.1 (`eclipse-sumo`, `libsumo`, `traci`, `sumolib`); on Linux set `SUMO_HOME` to the `sumo` package
folder. Other SUMO versions draw differently, so cells are not comparable across versions.

| Step | Command | What it does |
| --- | --- | --- |
| Smoke check | `python experiments/sumo_sweep.py smoke` | 1 seed, 300 cars, 6 min, shares 0/50/100, every arm above; then `collect` and `check --strict` (records add up, `hive-off` drives as share 0, 0 collisions, 0 teleports) |
| Step time | `python experiments/sumo_sweep.py bench --arm av-hive --tag bench-pc` | short cells at 600/1,000/1,400 cars on this machine |
| Cost first | `python experiments/sumo_sweep.py plan --totals 1000 --shares 0 50 80 --seeds 10 --minutes 60 --cost-from bench-pc` | prints cells and CPU hours, runs nothing |
| Sweep | `python experiments/sumo_sweep.py run --totals 1000 --shares 0 50 80 --seeds 10 --minutes 60 --measure-from 1200 --jobs 14 --tag <tag>` | runs the missing cells of the grid, then `check`; a stopped sweep resumes |
| Table | `python experiments/sumo_sweep.py collect --tag <tag>` | `cells.csv`: one row per cell with its pairs |
| Checks | `python experiments/sumo_sweep.py check --tag <tag> --strict` | `checks.csv`; `--strict` fails on collisions and teleports too |
| One cell | `python experiments/sumo_sweep.py cell --seed 1 --total 1000 --share 80 --arm av-hive --minutes 20 --out outputs/sumo-sweep/x` | a single run, for debugging |

Which car counts, shares, seeds and primary outcome to run is the analyst's choice; the runner does not pick.
Three things to know when choosing:

- **Warm-up.** Congestion builds for 10 to 20 minutes from the start. Dense cells (1,000 cars and more) need
  `--measure-from 1200` and 60 minutes; the runs under "What is known so far" measured 40 minutes after a
  20-minute warm-up.
- **Density.** On this baseline 1,000 cars is busy (about 35 mph average, standing queues at the I-10 eastbound
  lane drop); 600 cars is light and shows little.
- **Cost.** Measured on the 16-core PC: 16 / 33 / 48 ms per step at 600 / 1,000 / 1,400 cars on the old drivers;
  baseline-v4's perception device is about 1.5 times slower (49 to about 75 ms at 1,000 cars in the cloud). Run
  `bench` before pricing a sweep.

### Live view in Isaac Sim

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sumo-hive --launch-server --view free --vehicle proxy --out outputs/live-loop/sumo-hive

The same drivers and the same hivemind layer as the sweep (baseline-v4, uniform automated cars, close following),
with the share changeable in the running scene. `--total 1000` for 1,000 cars; `--behaviour module:Class` for
another layer. Details and the share-replay mode: `documentation/live-sumo-hive-v01.md`. The live view is for
looking, not for data: it has no ledger.

## Output files (for the analysis scripts)

The seed is the statistical unit: compare arms and shares within a seed and car count, never pool cars across
seeds. Full column lists: `documentation/sumo-sweep-v01.md`.

Per cell, `outputs/sumo-sweep/<tag>/n<cars>/seed-<NN>/p<share>/<arm>/`:

| File | One row / object per | What matters |
| --- | --- | --- |
| `leg_ledger.csv` | goal leg of every car (the travel-time source of truth) | `slot` (the car's place: the same car at every share and arm), `leg`, `treated`, `status`, `counted` (started after the warm-up and could finish before the end), `travel_s`, `delay_s`, `route_m`, `fuel_mg`, `l_per_100km`, `hard_brakes_3`, `hard_brakes_4_5`, `jerk_over_10`, `missed_splits` |
| `car_ledger.csv` | car | whole-window `distance_m`, `fuel_mg`, `mean_speed_m_s`, `hard_brakes_3`, `hard_brakes_4_5`, `jerk_over_10`, `standing_steps` |
| `bottlenecks.json` | bottleneck | `cars_per_hour`, `hivemind_per_hour`, `regular_per_hour`, `queued_share` (a flow is a capacity only while this is near 1), 5-minute blocks |
| `run.json` | cell | `arm`, `share`, `layers`, `layer_counts`, `safety` (collisions with ids; hivemind / regular / all fleets), `missed_splits`, `code` (commit, dirty), `sumo_version`, `ms_per_step` |
| `burden.json`, `trips.csv` | cell / car | the atlas's fixed-window J on each car's first goal, with `inputs_sha` (what a pair must share) |
| `assignment.json`, `treated.json` | cell | the nested ranking and the treated places |
| `samples.csv.gz` | 5 s sample of every car | positions and speeds |

Per tag: `cells.csv`, `checks.csv`.

`cells.csv` has one row per finished cell: its own figures (`hm_`, `reg_`, `all_` fleets; counted legs;
`flow_<bottleneck>_per_h`), then three pairings on the same seed and car count, base and cell side by side:

| Prefix | Paired with | Answers |
| --- | --- | --- |
| `vsav_` | `av-off` at the same share | **what the hivemind layer adds to the same automated cars** |
| `vs0_` | share 0 | the whole change against all-human traffic (automation and layer together) |
| `vsoff_` | `hive-off` at the same share | only present if `hive-off` was run |

In each pairing, for `treated`, `untreated` and `all` places: `legs_both` (leg k of a place, counted and arrived
in both runs), `leg_travel_s_mean`, `leg_delay_s_mean`, `leg_l_per_100km`, `leg_hard_brakes_3_per_1k`,
`leg_jerk_over_10_per_1k`, each with a `_base` twin. Matched legs are the travel-time and fuel score.

The four target metrics map to: trip time per goal = `<pair>_all_leg_travel_s_mean` against its `_base`; cars per
hour through bottlenecks = `flow_<name>_per_h`; missed exits = `all_leg_missed_splits` (also `hm_`, `reg_`); fuel
per km = `<pair>_all_leg_l_per_100km` against its `_base`. Counted legs (`all_legs_counted`) rise when traffic flows
better, so matched legs understate a gain: report both.

## What is known so far (not results)

Three seeds, 1,000 cars, 40 minutes measured after a 20-minute warm-up, baseline-v4, on the build branch at fe623a0 (run on
the PC by the driver thread; 0 collisions in every cell). Time per goal on matched legs against all-human, all
cars:

| Share | `av-off` | `av-hive` (close following) | `av-gap` (control) |
| --- | --- | --- | --- |
| 50% | -1.6% (+0.8 / -1.8 / -3.7) | -5.2% (-3.1 / -4.2 / -8.2) | not run |
| 80% | -2.6% (+0.5 / -0.4 / -7.6) | -10.2% (-10.0 / -11.5 / -9.1) | -12.0% (-9.7 / -14.3 / -12.1) |

At 80%: counted legs +21% (`av-hive`) and +23% (`av-gap`); I-10 eastbound lane drop 1,345 to 1,703 and 1,735 cars
per hour; fuel 8.56 to 8.31 (`av-off`), 8.21 (`av-hive`), 8.26 (`av-gap`) L/100 km. Regular cars gain about as
much as hivemind cars.

## Known limits (read before writing a claim)

1. **The control matches the hivemind arm.** A 0.8 s gap behind anyone (`av-gap`) does as well as, or slightly
   better than, 0.8 s behind hivemind cars only. So the measured gain is the short gap, not cooperation as such.
   The honest claim is "the short gap gives the capacity; the link is what would make that gap safe to hold", and
   the second half is argued, not measured (next point).
2. **The safety of the 0.8 s gap is asserted, not tested.** SUMO's safe-speed check keeps every car collision-free
   at 0.8 s with or without a link, because SUMO cars know their leader's speed exactly and react in 0.1 s. There
   is no model of sensing delay, message loss or a leader braking harder than expected, so the sim cannot show
   that 0.8 s is unsafe without the link or safe with it. A shared-braking safety test is being built in the
   thread "Build hivemind on SUMO base driver" and is not in this release.
3. **Automated car against human depends on the human model.** `av-off` against share 0 moves with the humans'
   acceleration, reflexes and car-following model (it was 0% on baseline-v3, -1.6 to -2.6% on baseline-v4, and
   negative for the AV on the Extended IDM variant). Build claims on `av-hive` against `av-off`.
4. **Human reaction time is not modelled.** Everyone decides every 0.1 s. Slower human reflexes
   (`baseline-v3h`) double humans' missed exits beside automated cars, which may be a SUMO lane-change artefact;
   those cells are not quotable.
5. **Seed spread is wide.** A single seed's change in time per goal ranges over 5 to 8 points at one share. Three
   seeds give a direction, not an interval. Pair within a seed and plan for 10 or more.
6. **Humans brake hard slightly more near close-following cars.** Hard braking (below -3 m/s2) per 1,000
   car-steps at 80% share: regular cars 0.21 (`av-off`), 0.42 (`av-hive`), 0.55 (`av-gap`), against 0.38 all-human;
   automated cars 0.04 / 0.19 / 0.36. Low in absolute terms, cause untraced.
7. **Start-up artefact.** About 80 automated cars brake hard in the first step when `UniformAV` widens their gap.
   No collisions; the warm-up excludes it from every score.
8. **The network limits flow, not the lanes.** The I-10 eastbound lane drop passes about 760 cars per lane per
   hour, well under a freeway lane's capacity; bottleneck gains are gains through this junction chain.
9. **Collisions are flags, not failures, in `check`** unless `--strict` is given. None were seen on baseline-v4 in
   the runs above; compare any that appear against `av-off` of the same seed.
10. **The live view with close following has not been looked at in Isaac.** The scene's default layer changed to
    close following in this release; the server side is tested, but on screen the "asking" and "helping" pins of
    the earlier layer will not appear. The 2,000-car share replay has not been built either.
11. **Not in this release:** wave smoothing (parked, PR 140), the split-reflex variants (PR 138), CACC beyond the
    0.8 s gap, the Americano car asset (local only, never pushed), statistics and figures (the analyst's).

## Checks for this release

See the pull request for the test and smoke output of the released commit.
