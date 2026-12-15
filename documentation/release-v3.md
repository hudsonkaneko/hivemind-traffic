# Release v3: frozen map, rerouting in the hivemind arm, launcher, car models (December 12, 2026)

What this release is: release v2 (the LA sandbox with every car one of SUMO's own drivers,
`documentation/release-v2.md`) plus what was built and measured on December 12:

- **A frozen map**, network folder `la-sandbox-net-04`: no lane changes inside the junctions where one lane feeds
  two ways (the cause of every collision seen at 1,000 cars and more: junctions n104 and n128), and posted speed
  limits (55 mph on CA 110 and the I-10 express lanes, curve-based limits on 31 ramps:
  `documentation/posted-limits-v01.md`). Cells run on this map are not comparable with cells from an older one.
- **The hivemind arm is close following + rerouting** on the road speeds hivemind cars share (`av-hive`), with
  its no-link controls kept in the runner.
- **A desktop launcher** for sweeps (`tools/sweep_launcher/`), so a sweep can be started without the command line.
- **The live Isaac view** runs the same hivemind arm as the sweep, draws the links between hivemind cars as
  glowing lines, and can draw human cars with varied models and paints (code only; the models are local files).

Not in it: link-based tight following (gaps under 0.8 s, chains, opening a gap for a merging car). That is
release v4, built separately, and nothing here depends on it.

**The sweep to report has not been run for this release.** The numbers under "What is known so far" are
three-seed runs made while building; they tell the analysis what to expect and are not results.

Built from the build branch `sumo-base-hivemind` (since deleted; the commit is in `main`) at b7f56df (the frozen commit of the final-v1 runs; the driving code is unchanged),
plus the launcher and the viewer's link lines and car models.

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
| `av-follow` | `av-off` + close following only | the first part alone (this was `av-hive` in release v2) |
| `av-reroute` | `av-off` + rerouting only | the second part alone, optional |
| `av-app` | `av-off` + the automated cars reroute alone with a navigation app, humans keep their routes (`RerouteAppAV`) | control: rerouting with no hivemind |
| `av-nav` | as `av-app`, and every human uses the app too (`RerouteNavApp`) | option, not in the default arms (the user, December 12: humans mostly drive their daily route without a map) |
| `av-gap` | `av-off` + 0.8 s behind anyone, all the time (`traffic.sumo_queue:ShortGapAlways`) | control: a short gap with no cooperation |
| `av-gap-app` | `av-gap` + `av-app` together | control for `av-hive` as a whole; required next to any combined figure |
| `av-gap-nav` | `av-gap` + `av-nav` together | option: the same with humans on the app |
| `av-gap-queue` | `av-off` + 0.8 s behind anyone, only when leaving a queue (`traffic.sumo_queue:QueueAnyLeader`) | second control, optional |
| `hive-off` | plain human cars, nothing touched | the A/A arm: must drive exactly as share 0 (`check` proves it) |

`run` uses `av-off av-hive av-follow av-gap av-app av-gap-app` unless `--arms` says otherwise.

**What may be claimed (Hudson agreed the wording, Dec 12).** The hivemind arm's capacity and trip-time gains come
from the short gap and from rerouting. Neither needs communication to produce most of the gain: the no-link
control `av-gap-app` (a short gap behind anyone, plus an ordinary navigation app) reaches about four fifths of it
(see "What is known so far"). So `av-gap-app` belongs next to `av-hive` in every reported sweep. It is in the
default arms of `run`; it is **not** in the launcher, which offers human, `av-off` and `av-hive` only, so run it
from the command line. The cooperation claim is about safety: the link keeps a 0.8 s gap safe for a car that
reacts slowly (about 1 s) or brakes weaker than the car ahead (`documentation/shared-brake-test-v01.md`). Its
limits: with fast sensors and equal brakes the gap is safe without the link, and that test is a separate small
model, not the SUMO loop. Never write that communication produces the speed-up.

The rerouting code is probe quality (no unit tests of its own; it sets a leg's route directly).

**The headline comparison is `av-hive` against `av-off` at the same seed and share** (`vsav_` columns in
cells.csv). Comparing either against share 0 mixes in the difference between the automated driver and the human
model, which is a modelling choice (see the limits).

`av-hive` has meant three things. Before release v2 it was the v01 gap-request layer (now `av-hive-v01`, worse
than no layer). In release v2 it was close following alone (now `av-follow`). From this release it is close
following + rerouting. Do not mix cells from older tags with new ones under the name `av-hive`; `run.json` records
the layer stack (`layers`) and the code commit for every cell. `network_sha` in `run.json` is **not** a map
identity across machines: the network is built on each machine and its header carries the build time, so the hash
differs per build even when the roads are the same. Compare maps by the network folder name (`la-sandbox-net-04`)
and the code commit, and only pair cells built on the same machine.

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

SUMO must be 1.27.1 (`eclipse-sumo`, `libsumo`, `traci`, `sumolib`); `requirements-ci.txt` installs all four, and
no `SUMO_HOME` is needed. Other SUMO versions draw differently, so cells are not comparable across versions. The
install also downloads PyTorch (CPU build): the sweep trains nothing, but the code imports it and does not start
without it. On Linux or macOS the same two steps are `python3.11 -m venv .venv-traffic` and
`.venv-traffic/bin/python -m pip install -r requirements-ci.txt`. Run every command below with that environment's
Python, from the project folder. A fresh-clone walk-through and a short start page: `documentation/handoff.md`.

| Step | Command | What it does |
| --- | --- | --- |
| Smoke check | `python experiments/sumo_sweep.py smoke` | 1 seed, 300 cars, 6 min, shares 0/50/100, the default arms plus `hive-off` and `av-gap-queue`; then `collect` and `check --strict` (records add up, `hive-off` drives as share 0, 0 collisions, 0 teleports) |
| Step time | `python experiments/sumo_sweep.py bench --arm av-hive --tag bench-pc` | short cells at 600/1,000/1,400 cars on this machine |
| Cost first | `python experiments/sumo_sweep.py plan --totals 1000 --shares 0 50 80 --seeds 10 --minutes 60 --cost-from bench-pc` | prints cells and CPU hours, runs nothing |
| Sweep | `python experiments/sumo_sweep.py run --totals 1000 --shares 0 50 80 --seeds 10 --minutes 60 --measure-from 1200 --jobs 14 --tag <tag>` | runs the missing cells of the grid, then `check`; a stopped sweep resumes, and reusing a tag adds to it |
| Table | `python experiments/sumo_sweep.py collect --tag <tag>` | `cells.csv`: one row per cell with its pairs |
| Checks | `python experiments/sumo_sweep.py check --tag <tag> --strict` | `checks.csv`; `--strict` fails on collisions and teleports too |
| One cell | `python experiments/sumo_sweep.py cell --seed 1 --total 1000 --share 80 --arm av-hive --minutes 20 --out outputs/sumo-sweep/x` | a single run, for debugging |

Share 0 (all-human) is only run if `0` is in `--shares`. `--minutes` counts from the start of the run, and
`--measure-from` (seconds) is the warm-up left out of every score. `cell --out` writes straight into the folder
given, so two cells must never share one `--out`.

Which car counts, shares, seeds and primary outcome to run is the analyst's choice; the runner does not pick.
Things to know when choosing:

- **Warm-up.** Congestion builds for 10 to 20 minutes from the start. Dense cells (1,000 cars and more) need
  `--measure-from 1200` and 60 minutes; the runs under "What is known so far" measured 40 minutes after a
  20-minute warm-up.
- **Density.** 600 cars is light and shows little. 1,000 cars is busy (standing queues at the I-10 eastbound lane
  drop). The loop congests at about 1,400 cars, and 2,000 is heavily queued. Measure dense cells with the whole-fleet
  columns, not matched goal legs (see "What is known so far").
- **Cost.** Measured on the 16-core PC with baseline-v4, per step: about 115 to 125 ms at 1,400 cars and 180 to
  200 ms at 2,000 (with another sweep sharing the machine). A 60-minute cell is 36,000 steps, so roughly 1.2 h at
  1,400 cars and 2 h at 2,000 per cell, 14 cells at a time. Run `bench` and `plan` before pricing a sweep.

### The launcher

Double-click `sweep-launcher.cmd` in the project folder (it uses `.venv-traffic`). A window opens: name the sweep,
pick car counts, hivemind share and seeds, press Start. "More options" holds the minutes, warm-up, driver set and
the single features.

- Start runs `sumo_sweep.py run` with the choices, then `collect`, so the sweep ends with `cells.csv` in
  `outputs/sumo-sweep/<name>/`. The window shows the exact command before it starts.
- The bar shows runs done, failed and time left. Stop ends every run; Start under the same name runs only what is
  missing. The window can be closed while a sweep runs. One sweep at a time.
- The all-human run (share 0) is always added.
- The launcher offers human, `av-off` and `av-hive` (and its parts). The no-link control `av-gap-app` is **not**
  in it: add it from the command line under the same `--tag`, and `collect` again.
- The time estimate comes from the PC's finished 40-minute sweeps (68 / 121 / 186 ms per step at 1,000 / 1,400 /
  2,000 cars on the 16-core PC); once runs finish, the time left follows that sweep's own pace. The "Atlas pilot"
  preset is about 25 hours at 14 jobs.
- It only knows about sweeps started from the launcher in the same folder: it will not notice a command-line sweep
  already using the cores.
- Needs Microsoft Edge or Chrome for the window; Python standard library only. The log is
  `outputs/sumo-sweep/<name>/launcher-sweep.log`.
- `python tools/sweep_launcher/selftest.py` runs a tiny real sweep through the launcher (about 5 minutes) and
  prints PASS or FAIL: run it once on a new machine.

Checked on Windows 11 (Python 3.11.9 in `.venv-traffic`, Edge): the launcher tests, the self-test (start, a second
sweep refused, stop with nothing left running, resume, `cells.csv` written) and the window all passed.

### Live view in Isaac Sim

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sumo-hive --launch-server --view free --vehicle proxy --out outputs/live-loop/sumo-hive

The same drivers and the same hivemind arm as the sweep's `av-hive` (baseline-v4, uniform automated cars, close
following + rerouting), with the share changeable in the running scene. `--total 1000` for 1,000 cars;
`--behaviour module:Class[+module:Class]` for another layer or stack. Details and the share-replay mode:
`documentation/live-sumo-hive-v01.md`. The live view is for looking, not for data: it has no ledger.

**Links between hivemind cars** are drawn as glowing lines (`--links on|tight|off`, `--link-style lines|beads`,
`--light day|dusk`; dusk shows them best). Cyan: a pair holding the short gap. Violet: allowed the short gap, not
that close yet. Red: the leader of a tight pair is braking. Pink: a car changed route on shared road speeds (rare:
a few at a time). The lines show the relation the layer acts on; they are not logged messages, and they change
nothing in the driving (`tests/test_hive_links.py`). Links within 7 m of the camera are not drawn, so a chased
car's own links vanish.

**Car models.** With `--vehicle full`, human cars are drawn as one of five traffic models in a paint fixed by the
car's id, and hivemind cars stay the one policy car. The models are local files under
`vehicles/sim_ready/traffic-pack/v01/` (written from the vehicle pack by `scripts/prepare_traffic_models.py`), are
git-ignored and are **not in the repository**, because the pack's licence is unknown. On a machine without them
the viewer draws every human car as the one plain car, as before (the same as `--human-models single`), and
`--vehicle proxy` draws blocks and needs no local file at all. SUMO simulates every car 4.8 m long whatever is
drawn.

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

Whole-fleet columns count every car over the measured window, finished trip or not: `<fleet>_vkm_per_h`,
`<fleet>_car_hours`, `<fleet>_mean_speed_m_s`, `<fleet>_l_per_100km`, `<fleet>_standing_share`, for `all_`, `hm_`
and `reg_`. Prefer them to goal-leg times when queues stand.

## What is known so far (not results)

**Final-v1 runs** (PC, this release's frozen commit b7f56df and map, baseline-v4): 1,000 cars, 80% share plus
share 0, 3 seeds, 40 minutes measured after a 20-minute warm-up. 12 cells, 0 collisions, 0 teleports. Means over
seeds against `av-off`:

| | `av-hive` (hivemind) | `av-gap-app` (no-link control) |
| --- | --- | --- |
| Goals completed | +48.5% (+41 / +52 / +52) | +38.3% (+33 / +47 / +36) |
| Trip time per goal, matched legs | -12.8% | -12.0% |
| Missed exits (57 with `av-off`) | 17 | 10 |
| Fuel per km | -3.4% | -2.6% |
| Hard braking per 1,000 car-steps (0.107 with `av-off`) | 0.107 | 0.205 |

Reading: about four fifths of the gain needs no link. The hivemind arm's own edge over the control is about 7%
more goals (3 of 3 seeds), level trip time, and half the hard braking. Three seeds give a direction, not an
interval.

**Dense traffic** (PC, tag dense-v1, this release's frozen commit b7f56df and map): 1,400 and 2,000 cars, 80%
share plus share 0, 3 seeds, 40 minutes measured after a 20-minute warm-up. 24 cells, **0 collisions, 0
teleports**, none at n128 or the other junctions closed to lane changes.

**Whole-network measures** (every car counted over the measured window, finished trip or not; final-v1 and
dense-v1; means of 3 seeds, percentages against `av-off`, same sign in every seed):

| Cars | Arm | Vehicle-km per hour | Mean speed (mph) | Fuel, L/100 km | Share of time standing |
| --- | --- | --- | --- | --- | --- |
| 1,000 | all human | 51,024 | 31.7 | 8.64 | 18.4% |
| 1,000 | `av-off` | 53,045 | 33.0 | 8.42 | 12.1% |
| 1,000 | `av-hive` | 72,448, +36.6% | 45.0 | 7.52, -10.7% | 5.2% |
| 1,000 | `av-gap-app` | 69,208, +30.5% | 43.0 | 7.73, -8.2% | 9.4% |
| 1,400 | all human | 52,997 | 23.5 | 10.01 | 25.1% |
| 1,400 | `av-off` | 55,062 | 24.4 | 9.53 | 11.3% |
| 1,400 | `av-hive` | 74,089, +34.6% | 32.9 | 8.55, -10.3% | 15.1% |
| 1,400 | `av-gap-app` | 66,769, +21.3% | 29.6 | 9.17, -3.7% | 23.2% |
| 2,000 | all human | 53,249 | 16.5 | 12.29 | 32.8% |
| 2,000 | `av-off` | 56,157 | 17.4 | 11.52 | 16.3% |
| 2,000 | `av-hive` | 73,817, +31.4% | 22.9 | 10.20, -11.4% | 25.7% |
| 2,000 | `av-gap-app` | 68,938, +22.8% | 21.4 | 10.88, -5.6% | 32.3% |

No car leaves the loop, so car-hours are fixed by the car count: vehicle-km per hour, mean network speed and total
delay are one measure seen three ways. Goals completed (legs started after the warm-up and arrived) agree in
direction: `av-hive` +45% at 1,400 cars and +39% at 2,000, `av-gap-app` +28% and +23%; the I-10 eastbound lane drop
passes 1,502 to 1,700 cars per hour at 1,400 and 1,516 to 1,679 at 2,000, the hivemind arm highest in every seed.

**Use these, not matched goal legs, when queues stand.** On matched legs the same dense runs read the other way
(`av-hive` trip time +2.8 s at 1,400 cars and +29.9 s at 2,000; fuel per km 3 to 6% worse). Only 37 to 40% of
`av-off`'s counted legs have a match at 1,400 cars and 28 to 34% at 2,000 (55 to 61% at 1,000), and the legs that
finish in both arms are not a fair sample of the traffic. The two readings disagree, the whole-network one has no
selection in it, and the analysis should show why it prefers one.

Costs that remain at 1,400 and 2,000 cars: both short-gap arms spend more time standing than `av-off` (stop-and-go
instead of slow rolling), and hard braking is about three times `av-off`'s (0.08 to about 0.3 per 1,000 car-steps
for `av-hive`, 0.4 to 0.6 for the control).

## Known limits (read before writing a claim)

1. **The no-link control reaches most of the gain.** A 0.8 s gap behind anyone plus an ordinary navigation app
   (`av-gap-app`) gets about four fifths of the hivemind arm's gain in goals and all of its trip-time gain. The
   honest claim is "short gaps and rerouting give the capacity; the link makes the short gap safe and the driving
   smoother", and only the smoother half is measured in the loop (next point).
2. **The safety of the 0.8 s gap is not shown in the loop.** SUMO's safe-speed check keeps every car
   collision-free at 0.8 s with or without a link, because SUMO cars know their leader's speed exactly and react
   in 0.1 s. A separate small braking model (`experiments/shared_brake_test.py`,
   `documentation/shared-brake-test-v01.md`) shows the link is needed only with slow sensing (about 1 s) or a
   follower that brakes weaker than its leader.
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
8. **The network limits flow, not the lanes.** The I-10 eastbound lane drop passes about 720 cars per lane per
   hour, well under a real freeway lane's capacity. That is how SUMO merges at this junction chain, not a property
   of the road, so bottleneck gains are gains through this junction chain and absolute flows are not realistic.
9. **Collisions are flags, not failures, in `check`** unless `--strict` is given. None were seen in the final-v1 and
   dense-v1 runs (1,000, 1,400 and 2,000 cars); compare any that appear against `av-off` of the same seed.
10. **Matched goal legs mislead in standing queues.** Above about 1,000 cars the matched-leg trip time and fuel
    point the opposite way from the whole-network measures (see "What is known so far"), because few legs match
    and the ones that do are a biased sample. Use the whole-fleet columns of cells.csv there (`all_vkm_per_h`,
    `all_mean_speed_m_s`, `all_l_per_100km`, `all_standing_share`), report goals beside them, and state the car
    count with every claim. Standing time and hard braking do get worse with the short gap at these densities.
11. **Hivemind cars look far apart in the live view.** The 0.8 s gap only binds in slow or queued traffic; at
    free speed SUMO's car-following keeps a longer gap, so on open road hivemind cars look like any other car.
    The gain is real in the ledger and mostly invisible on screen. Tight following is release v4.
12. **Not in this release:** link-based tight following and chains (v4), wave smoothing (parked), the split-reflex variants, every local car asset (never pushed),
    statistics and figures (the analyst's).

## Checks for this release

See the pull request for the test and smoke output of the released commit.
