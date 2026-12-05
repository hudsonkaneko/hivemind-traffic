# Hive-mind: the per-car spread background (`idm-spread-v1`)

Written December 4, 2026. The user: "Yes, build it", in answer to "Build the per-car spread background here?". That
followed the user's request: "also communicate with the main branch and ask it what it thinks about making the sumop
vehicles behave more like humans with random variations in speed and acceleration values and braking multipliers
etc. then ask for pros and cons then weigh them in terms of how long itll take vs other options". Then "Yes, run it",
in answer to "Run a short SUMO check of the spread background (about 10–20 s)?".

**Built, checked offline, and run in SUMO once as an uncharged code check on three rows.** It is not a benchmark
result. It is a separate, named background, off unless a row asks for it. The benchmark's own background is
unchanged.

## The short version

- **What it does:** each of SUMO's background cars keeps its driver type (cautious, balanced or attentive) and gets
  its own desired speed, acceleration, braking and reaction time, drawn around its type's values.
- **The same car at every share:** a car's values come from the road, the row's seed and the car's place in the
  traffic, so a background car drives the same way whichever cars are ours. Checked on the 600 cars seen at more
  than one share: none differs.
- **Inside the start check:** no reaction time over 2.0 s and no braking under 4.5 m/s². The demand writer spaces
  the starting cars on those two limits.
- **The SUMO code check found a fault, now fixed.** On the first LA row it tried, SUMO refused a background car at
  the first step: the car's start speed was above what its drawn speed factor allows on its lane. A car's speed factor
  is now raised just enough to cover its own start speed; starts are unchanged. This touches 63 of 800 cars.
- **In SUMO, after the fix:** three rows, one per road, ran to the end with v05. Every background car's values read
  back from SUMO exactly as written (28 cars). No collision, emergency braking or stop. Two rows pass the gates as
  they do without the spread; I-110 row 40 fails merge quality, probably through a neighbour braking harder (see
  below).
- **The offline check passes:** 330 development rows, 800 distinct background cars, no problems, 30.3 s, no SUMO.
- **What the 60 mph cap does to the speeds:** on the LA roads the main lanes' limit in an episode is 60 mph (the
  map's 65 mph, capped by the row's ceiling), and 60 mph is also every car's top speed. There a speed factor over 1
  cannot make a car faster, so the spread mostly slows cars: their mean top speed falls by 0.07 to 0.67 m/s (0.2 to
  1.5 mph), depending on type. On I-110 (40 mph ceiling) and on the ramps the spread goes both ways.
- **Found and fixed while checking offline:** the development sets use the same 25 seeds on each of their three
  roads. My first version drew each car from the seed and its place only, so a car drew the same values on all
  three roads. The road is now part of the draw.
- **How to use it:** the twin row sets `hivemind-p1+idm-spread-v1` and `hivemind-train+idm-spread-v1`.
- **Not done:** no benchmark-scale run, lane-change behaviour not varied, no moment-to-moment imperfection.

## Why it was built

- **The main session's view** (Hivemind version check): worth adding, as a separate, named background for the
  paper's sweep over the share of cars we control and for the live LA scene. Never as the benchmark's background,
  because every total quoted so far depends on today's background.
- **Its pros:** more realistic traffic, so a reviewer cannot say the gains rest on perfectly predictable cars; a check
  that a driver is not tuned to one kind of traffic; more variety in the gaps at merges; better-looking films.
- **Its cons:** noisier results per row; nothing measured under it compares with today's numbers; more swing in the
  merge gate's pass or fail.
- **What my checks changed:**
  - SUMO's `sigma` setting would do nothing here. SUMO 1.27.1's IDM, the model the background cars use, has no random
    term (checked in its source).
  - The demand writer's start spacing assumes no background driver reacts more slowly than 2.0 s or brakes more softly
    than 4.5 m/s² (`traffic/highway_v05_demand.py`, `_ramp_insertion_speed`). A braking spread of ±10% would have
    broken that, so braking only gets firmer here.
  - Our drivers cost 1.2 to 1.7 s per episode on the ledger, not 0.5 s, so a sweep costs 2 to 3 times what the main
    session estimated.
- **What I recommended, and the user approved:** the per-car spread only, with no moment-to-moment noise, drawn from
  the row and each car's place, built in this track without touching the main session's files.

## Today's background cars

The demand writer gives each background car one of three IDM driver types. Inside a type there is no randomness.

| Type | Reaction time (s) | Acceleration (m/s²) | Braking (m/s²) | Speed factor |
|---|---|---|---|---|
| cautious | 2.0 | 1.6 | 4.5 | 0.94 |
| balanced | 1.75 | 2.0 | 4.5 | 0.97 |
| attentive | 1.5 | 2.2 | 4.5 | 1.0 |

Every type also has length 4.8 m, minimum gap 2.5 m, emergency braking 9 m/s², top speed 26.82 m/s (60 mph), and
SUMO's `speedDev` and `sigma` at 0.

## The rule

Each background car gets its type's value times its own draw:

| What | SUMO setting | What SUMO's IDM does with it | The car's value | Limit |
|---|---|---|---|---|
| Desired speed | `speedFactor` | Top speed on a lane: the lower of the car's top speed and the lane's limit times this | type's × f, f normal with mean 1 and deviation 0.08, cut to 0.84 to 1.16 (which leaves a deviation of 0.070) | 60 mph top speed, as before; raised if needed for the car's own start speed |
| Acceleration | `accel` | Its maximum acceleration | type's × a, a uniform in 0.85 to 1.15 | none |
| Braking | `decel` | Its comfortable deceleration, in the gap it keeps | type's × b, b uniform in 1.00 to 1.15 | never under 4.5 m/s² |
| Reaction time | `tau` | Its desired time gap to the car ahead | type's × t, t uniform in 0.85 to 1.15 | never over 2.0 s |

- **The start-speed raise.** The demand writer starts main-road cars at up to 0.92 of their lane's limit. SUMO refuses
  a car whose given start speed is above its start lane's limit times its speed factor, when its type has no speed
  deviation (`MSEdge::validateDepartSpeed`, SUMO 1.27.1). The types' factors (0.94 and up) never met that; a drawn
  factor (from 0.79) can. So where the drawn factor falls short, it is raised to just cover the car's own start speed
  on its start lane, with the lane's limit as the episode sets it. The start is never changed, and since a car's start
  is the same at every share, so is the raise. The record keeps the drawn factor beside the written one.
- Everything else of the type is kept, including IDM, `speedDev` and `sigma` at 0, and the 60 mph top speed.
- Cautious drivers are at 2.0 s already, so their reaction times can only get shorter: about half of them stay at
  2.0 s.
- Our own cars are untouched.
- What IDM does with each setting is read from SUMO 1.27.1's source (`MSCFModel_IDM.cpp`, `MSLane.h`).

## The draws

- **The seed:** each car's four draws come from numpy's generator, seeded with this background's salt, a draw number
  (0), the road, the row's seed and the car's place in the traffic.
  - The place is the car's `research.population_slot`, fixed before any car is made ours. So a background car gets
    the same values whichever cars are ours, and the share sweep compares like with like.
  - The road is the row's network, by the checksum its case pins (`network_sha256`). So the same seed on another
    road draws other values.
  - The same row always gives the same values.
- **SUMO draws nothing.** The values are written into the routes file, one vType per background car, named
  `<type>.<vehicle id>`. libsumo and TraCI read the same numbers.
- **The three plain types are taken out of the file,** since no car uses them any more. A later rewrite that expects
  them, such as the pool's `krauss` background, stops with an error instead of changing types no car uses (tested).
- **A file with no background car is left byte for byte.** That is every row where all 16 cars are ours.
- **Read back from SUMO:** when each episode starts, the environment reads each car's four values from SUMO and stops
  the episode on any difference from the file.

## The offline check

`experiments/hivemind_spread_check.py` writes every twin row's traffic file without the spread, with it, and with it
again, the way the pool builds the row's environment. No SUMO runs: the demand writer and the rewrite are plain
Python. Run on the committed code (`6862b49`):

| Check | Result |
|---|---|
| Rows checked | 330: 90 of `hivemind-p1`, 240 of `hivemind-train` |
| Every value inside its type's bounds and the start check's limits | yes |
| Every car's start (lane, place, speed, time) as the plain file has it; our cars untouched | yes |
| Every background car can start at its own start speed | yes |
| Cars whose speed factor was raised for their start speed | 63 of 800: 11 attentive, 18 balanced, 34 cautious |
| Rows with every car ours, left byte for byte | 75 of 75 |
| Rows written twice, same bytes | 330 of 330 |
| Background cars | 2,040 in all, 800 distinct |
| Cars seen at more than one share / with different values | 600 / 0 |
| Seed-and-place pairs on more than one road / with one speed draw on two roads | 300 / 0 |
| Attributes SUMO's installed route schema does not declare | none |
| Problems | none |
| Time | 30.3 s, no SUMO |

**The values written,** over the 800 distinct cars:

| Type | Cars | Speed factor: least, mean, most | Acceleration (m/s²) | Braking (m/s²) | Reaction time (s) | At 2.0 s | Speed factor raised |
|---|---|---|---|---|---|---|---|
| attentive | 245 | 0.84, 1.006, 1.16 | 1.87, 2.20, 2.52 | 4.50, 4.84, 5.17 | 1.28, 1.50, 1.72 | 0 | 11 |
| balanced | 272 | 0.83, 0.974, 1.12 | 1.70, 2.00, 2.30 | 4.50, 4.83, 5.17 | 1.49, 1.75, 2.00 | 2 | 18 |
| cautious | 283 | 0.80, 0.941, 1.09 | 1.36, 1.59, 1.84 | 4.50, 4.85, 5.17 | 1.70, 1.93, 2.00 | 144 | 34 |

The speed draw f itself, before any raise, has mean 1.0004 and deviation 0.0695 over the 800 cars, against 0.0704
expected for the cut normal.

## Top speeds: what the 60 mph cap leaves of the speed spread

SUMO gives a car on a lane a top speed equal to the lower of its own top speed (26.82 m/s, 60 mph, for every car)
and the lane's limit times its speed factor. The check works this out for each distinct car on each lane limit along
its route, with its type's factor and with its own (after any raise). The lane limits are the episode's: the map's,
capped by the row's speed ceiling (I confirmed both from saved episode reports).

| Road | Lane limit | Type | Cars | Top speed with the type's factor (m/s) | With its own: mean, least to most (m/s) | Held at 60 mph | Slower / faster | Mean change (m/s) |
|---|---|---|---|---|---|---|---|---|
| LA northbound, main lanes | 26.82 (60 mph) | attentive | 90 | 26.82 | 26.17, 22.65 to 26.82 | 49 (all 90 before) | 41 / 0 | −0.65 |
| | | balanced | 108 | 26.02 | 25.76, 22.17 to 26.82 | 33 | 48 / 60 | −0.26 |
| | | cautious | 102 | 25.21 | 25.06, 22.07 to 26.82 | 14 | 55 / 47 | −0.15 |
| LA southbound, main lanes | 26.82 (60 mph) | attentive | 90 | 26.82 | 26.15, 23.06 to 26.82 | 47 (all 90 before) | 43 / 0 | −0.67 |
| | | balanced | 108 | 26.02 | 25.85, 22.68 to 26.82 | 41 | 52 / 56 | −0.17 |
| | | cautious | 102 | 25.21 | 25.14, 21.36 to 26.82 | 16 | 52 / 50 | −0.07 |
| I-110, main lanes | 18.0 (the row's ceiling) | attentive | 65 | 18.00 | 18.08, 15.48 to 20.51 | 0 | 33 / 32 | +0.08 |
| | | balanced | 56 | 17.46 | 17.23, 15.05 to 19.99 | 0 | 31 / 25 | −0.23 |
| | | cautious | 79 | 16.92 | 16.95, 14.68 to 19.53 | 0 | 42 / 37 | +0.03 |

- **On the LA main lanes the cap trims the fast side.** A car whose own factor would take it over 60 mph stays at
  60 mph. So the background gets slower on average, by 0.07 to 0.67 m/s, and no attentive car gets faster.
- **On I-110 and on the ramps no car reaches 60 mph,** so the spread goes both ways. The ramps' cars (8 to 10 per
  type and road: 20.1 m/s on the LA ramps, 13.41 m/s on I-110's) change by −0.67 to +0.84 m/s on average.
- **Letting background cars drive faster than 60 mph** would mean raising their top speed, a rule of the benchmark.
  I have not changed it. If the paper wants drivers over the limit, that is a decision for you.

## The SUMO code check

After "Yes, run it": `experiments/hivemind_check.py`, the track's uncharged code-check runner (at most two rows and
two workers, below-normal priority, never held-out rows), with libsumo and the driver `rule:hivemind-v05`. Three rows
of `hivemind-p1+idm-spread-v1`, one per road, each with background cars: row 10 (Pasadena, 4 of 16 ours), row 30
(Adams, 8 of 16) and row 40 (I-110, 8 of 16), all seed 7,400,001. The same rows of plain `hivemind-p1` ran for
comparison.

- **First try, on the built code (`f0e52bd`): row 10 stopped at the first step.** SUMO: "Departure speed for vehicle
  'main_10' is too high for the departure edge 'sb1'". That is the start-speed fault above. Row 40 ran in a separate
  run.
- **After the fix (`6862b49`), all three rows ran to the end.** Row 40 under the spread gave the same trace before and
  after the fix (none of its 8 background cars needed a raise), so the fix changes nothing where no car is raised.

| Row | Background cars | Raised for start | Read back from SUMO | Gates, spread | Gates, plain | Merging car, spread / plain |
|---|---|---|---|---|---|---|
| 10, Pasadena | 12 | 2 | 12 checked, largest difference 0.0 | pass | pass | merged 22.3 s / 22.1 s; below 5 m/s for 17.6 s / 17.3 s |
| 30, Adams | 8 | 0 | 8 checked, largest difference 0.0 | pass | pass | merged 23.0 s / 23.3 s; below 5 m/s for 15.9 s / 16.2 s |
| 40, I-110 | 8 | 0 | 8 checked, largest difference 0.0 | fails merge quality | pass | merged 23.0 s in both, lowest 7.99 m/s in both |

- **No collision, emergency braking, stop, cut-in or override** in any run, with or without the spread.
- **The spread changes the runs:** every row's trace differs from the plain row's.
- **Why row 40 fails merge quality.** The merge-quality rule tests the merging car's stops, its speed match, its
  jerk, the share of overridden decisions, and that no car next to it brakes harder than 3 m/s² in the 8 s before the
  merge completes. Everything logged for the merging car is the same in both runs and inside the rule: no stop, a
  100% speed match, jerk at most 3.0 m/s³, no override. The neighbours' accelerations are not logged. So by
  elimination a car next to it braked harder than 3 m/s² under the spread. That is inferred, not observed.
- **Cost:** seven finished episodes in five runs, 64.3 s on the clock, plus a few seconds for the run that stopped. Not
  charged. My "about 10–20 s" was in the ledger's cost per episode, which assumes the benchmark's many workers; this
  check ran one or two at a time, ran row 40 twice, and also ran the plain rows for comparison.

## How to use it

- **The rows:** `hivemind-p1+idm-spread-v1` (90 rows) and `hivemind-train+idm-spread-v1` (240 rows) are the
  development rows, in the same order, each carrying `background = dict(name='idm-spread-v1', draw=0)`. The pool runs
  them as any other row set, and their results are kept apart from the plain sets'.
- **The road:** the pool adds the road from the row's case (`network_sha256`), and a row with a background but no
  pinned network stops with an error.
- **Another draw:** `draw` 1, 2, and so on gives an independent draw of the same rows, for a repeat under other
  human drivers. It would need twin row sets of its own, so that its results are kept apart; none is defined yet.
- **The episode's report** carries `hive_background`: the name, draw, road and seed, each background car's type,
  place, drawn speed factor and four values, a summary by type (with the raised count), and `in_sumo` (cars checked,
  cars not in the simulation, largest difference).
- **Do not combine it with the pool's `krauss` background.** It stops with an error.
- **Only the development sets have twins.** The held-out, fresh and confirmation sets run once and are never driven
  again, and `hivemind-val` is seen once per learned policy. The share sweep's own rows will be set in its plan.
- **The main branch's `idm-overtake-right` background is not in this branch.** It is a SUMO start option in the main
  branch's pool, adopted there for later merge runs (decision v17-12). This branch's twins run with SUMO's usual
  lane-change rules. Since one is a start option and the other rewrites the routes file, the two look compatible, but
  that has not been checked.

## What this does not do

- **Only a code check in SUMO:** three rows and one driver. There is no benchmark-scale result under it.
- **Lane changes are not varied.** Every background car keeps SUMO's lane-change settings.
- **No moment-to-moment imperfection.** Each car drives its own values exactly, every time. Random braking or
  perception errors would need SUMO's driver-state device or another car model, and SUMO's documentation warns that
  those may not repeat exactly across platforms.
- **Not the benchmark's background.** No total quoted so far depends on it.
- **Not in the live LA scene.** That scene's types are in the main session's file.

## What was built

| File | What it is |
|---|---|
| `traffic/hivemind_spread.py` | The rule, the draws, the start-speed raise, the routes-file rewrite and the read-back |
| `environments/hivemind_env.py` | Applies it after the traffic file is written, with the episode's lane limits; reads it back from SUMO; reports it |
| `experiments/hivemind_pool.py` | Takes the background from the row, with the road from the case |
| `traffic/hivemind_scenarios.py` | The two twin row sets |
| `experiments/hivemind_spread_check.py` | The offline check and the top-speed measure |
| `tests/test_hivemind_spread.py` | 14 tests, none running SUMO |

Commits: `f0e52bd` (the background), `6862b49` (the start-speed fix). Three existing test files were adjusted for the
new names, and all 379 track tests pass. No file of the main session's was changed.

## The next step

The spread is ready for the paper's share sweep, whose plan would set its rows, its drivers and its SUMO budget. Row
40's merge-quality failure is the kind of row-level change both sessions expected: results under the spread should be
read beside the plain rows', never against totals quoted under today's background. If the neighbour braking matters,
logging neighbours' accelerations in the episode report would turn the inference into a measurement.

## Where the numbers come from

- The offline check's record: `documentation/evidence/hivemind-spread/offline-check-v01.json` (code `6862b49`). The
  written files are under `outputs/hivemind-mappo/spread-01/offline-check/`, not in Git.
- The SUMO code check's record: `documentation/evidence/hivemind-spread/sumo-code-check-v01.json`. The episodes are
  under `outputs/hivemind-mappo/spread-01/code-check-*`, not in Git.
- SUMO's rules: SUMO 1.27.1's source, `src/microsim/MSLane.h` (`getVehicleMaxSpeed`), `src/microsim/MSEdge.cpp`
  (`validateDepartSpeed`) and `src/microsim/cfmodels/MSCFModel_IDM.cpp`.
- The lane limits in episodes: saved episode reports of ledger step d2-01 (`speed_curriculum`), one LA row and one
  I-110 row.
- The merge-quality rule: `quality_merge_eligible` in `traffic/highway_flow_rl_v04_rewards.py`.
