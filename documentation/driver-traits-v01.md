# Driver traits on the SUMO base, v01

December 11, 2026. Thread "Add realistic driver variation to SUMO cars", branch `claude/project-thread-vzd8p3`
(off the SUMO-base branch `claude/project-thread-wubp25` with the sweep runner). Status: **built; `baseline-v3` is the
default of the SUMO build** (experiments/sumo_sweep.py, experiments/goal_legs_run.py --driver sumo) since the user
approved it on December 11 ("yes" to realistic drivers, a uniform AV, random starts and 65 mph limits, reaction
times off). `--drivers v2` is the scene of every earlier run; those numbers are not comparable with new ones.

The user's asks, in order: drivers that differ from one another, as real drivers do ("some accelerate faster, brake sooner or
later, average higher or lower speeds"); whether waves should not form at higher densities; hivemind cars as one
uniform base driver ("realistically they would be autonomous and probably use the same policy"); drivers that "react
at different speeds"; and cars that do not "spawn in so uniformly".

## What exists

| Piece | Where | What it does |
|---|---|---|
| Human trait sets | `traffic/driver_traits.py` (`SETS`, `draw`) | Each car's IDM settings drawn from (set, seed, place slot, trait name). Independent of share, arm, car id. |
| Uniform AV type | `traffic/driver_traits.py` (`AV`, `UniformAV`) | A behaviour layer that gives every treated car one fixed parameter set, once. |
| Random start places | `traffic/la_sandbox.place(start=...)`, `driver_traits.START_RANDOM` | Seeded uniform places along each lane, 8 m smallest gap, SUMO's fastest safe start speed. |
| Switch | `experiments/sumo_sweep.py --drivers NAME`, `experiments/goal_legs_run.py --drivers NAME` | `baseline-v3` (default: fitted drivers + random starts + network limits), `baseline-v3-a10` / `-a15` / `-a20` (acceleration sensitivity), `v2` (every run before December 11), parts alone: `human-v3`, `human-v3r`, `v2+random`, `v2+limits`, `krauss`, `eidm`. |
| Speed limits | `la_sandbox.SandboxEnv._apply_episode_speed_limit`, `limits='network'` | The network file's limits (65 mph mainline on 93 lane-km, 45 mph ramps and connectors on 19 lane-km, OpenStreetMap's tags) instead of the merge benchmark's 60 mph ceiling on every lane. Read back in a run: 184 lanes at 65, 157 at 45; fastest car 77.6 mph. |
| Arms | `experiments/sumo_sweep.py` | `av-off` = UniformAV alone; `av-hive` = UniformAV + the hivemind stack. `hive-off` and `hive` are unchanged. Default arms of `run`: hive-off, av-off, av-hive. |
| Input hash | `inputs` in burden.json | `drivers`, `drivers_sha` (the set), `traits_sha` (every car's settings as SUMO reports them, by slot, before any layer). Start places were already hashed (`starts_sha`). |
| Wave probe | `experiments/wave_probe.py` | Slow patches on the long roads, standing or travelling; stop-and-go cycles; a time-space picture. |
| Tests | `tests/test_driver_traits.py` | Same slot, same traits; adding a trait moves no other draw; ranges; old set untouched; AV layer treats every car alike. |

How the arms separate the effects, within one seed, car count and share:

- `none` (share 0): every car a human driver.
- `hive-off`: the same as share 0 (the A/A arm, unchanged).
- `av-off` minus share 0: what replacing human drivers with a uniform AV does, with no cooperation.
- `av-hive` minus `av-off`: what cooperation adds. **This is the hivemind result.** `av-hive` minus share 0 mixes both.

A cooperation layer must read a car's tau, accel, decel and speed from SUMO, not assume a type's values, and may
change one only deliberately inside its own code (the sweep counts changed settings in `driver_settings_changed`;
under `av-off` every treated car is counted, as intended).

## The human trait set `human-v3` and its sources

**What these numbers are.** `human-v3` is a set of IDM parameters calibrated to trajectory data. It is not a
measurement of average human behaviour, and it is not proven to be one (the user asked: "is that acceleration proven
to be like human average?"). In particular `accel` 1.2 m/s² is the IDM's parameter *a*: the acceleration the model
uses from standstill on an empty road, which falls towards zero as the car nears its desired speed. Fitting it to
followed drivers gave 0.96 to 1.58 m/s² in the main source, over three drivers, each with a different value by the
error measure used. It says how briskly the fitted model pulls away, not what a car can do (a passenger car manages
3 m/s² and more) nor the mean of what drivers do. Because the queue results depend on this number, the baseline has
variants with the median at 1.0, 1.5 and 2.0 m/s² (`--drivers baseline-v3-a10`, `-a15`, `-a20`: the same draw per car,
scaled; every other trait, the start places and the limits identical), to show whether a hivemind result hinges on it.

The old set (`sandbox-drivers-v2`) already varied speed, gap, acceleration, braking and lcSpeedGain per car, around
three driver types with acceleration 2.2 to 3.0 m/s² and braking 4.5 m/s². Those two are far from fitted values.

| Trait (SUMO attribute) | Draw | Source |
|---|---|---|
| Time gap `tau` | lognormal, median 1.2 s, within 0.7 to 2.2 | Kesting & Treiber 2008: 1.03 to 1.51 s over three followed drivers. Treiber & Kesting, *Traffic Flow Dynamics*, table 11.2: 1.0 s. |
| Acceleration `accel` | lognormal, median 1.2 m/s², within 0.7 to 2.0 | Kesting & Treiber 2008: 0.96 to 1.58. Book: 1.0. |
| Comfortable braking `decel` | lognormal, median 1.8 m/s², within 1.0 to 3.5 | Kesting & Treiber 2008: 0.61 to 3.73. Book: 1.5, "below 2". |
| Standstill gap `minGap` | lognormal, median 2.5 m, within 1.5 to 4.0 | Kesting & Treiber 2008: 1.04 to 3.40 m. Book: 2 m. |
| Desired speed `speedFactor` | normal, mean 1, deviation 0.10, within 0.8 to 1.2 | SUMO's default for passenger cars (unchanged from v2). |
| `lcSpeedGain` | uniform 0 to 1 | A choice (unchanged from v2). No calibration found. |
| `lcAssertive` | uniform 0.8 to 1.3 | A choice. No calibration found. |
| Decision interval `actionStepLength` (`human-v3r` only) | uniform 0.3 to 1.0 s | A choice of mechanism; see below. |

- Kesting & Treiber 2008, "Calibrating car-following models by using trajectory data", https://arxiv.org/pdf/0803.4063
- Treiber & Kesting, *Traffic Flow Dynamics*, chapter 11, https://www.traffic-flow-dynamics.org/res/SampleChapter11.pdf
- IDM review 2025 ("Twenty-five years of the Intelligent Driver Model"), https://arxiv.org/pdf/2506.05909: larger
  acceleration and braking make the model more stable; above about 1.5 m/s² it is stable in nearly every plausible
  combination.
- Gunter et al. 2020, "Are commercially implemented adaptive cruise control systems string stable?",
  https://arxiv.org/pdf/1905.02108: seven vehicles, effective time gap 0.54 to 1.13 s at the shortest setting and
  1.73 to 2.05 s at the longest; all string-unstable.

What is weak here, plainly:

- The medians rest on a handful of drivers (three in the main source). The **widths** of the lognormals are a choice:
  no population spread that could be read in full was found. The NGSIM fits (Kurtc & Treiber 2016) give only pictures.
- SUMO's `decel` is also what its lane-change model takes as a car's braking when it judges a gap. A low `decel`
  therefore makes lane changes more cautious as well as braking gentler. Not separated here.
- Reaction time. SUMO's IDM has no reaction delay. `actionStepLength` makes a driver decide only every so often,
  which is a decision interval (the mean delay is about half of it), not a perception delay, and between decisions
  the car is blind: in the 1,400-car run it gave 95 emergency-braking warnings against 27 without it. Measured brake
  reaction times are right-skewed, roughly lognormal; the often-quoted medians around 0.7 s were not re-checked for
  this note. SUMO's driver-state device (perception errors) was not tried.
- Krauss with random slow-downs (`krauss`) was run for comparison and is not recommended: its noise is white
  acceleration noise, which gave ten times the jerk count and no travelling waves. SUMO's EIDM (`eidm`) was not run:
  its documentation says results can differ between machines and it allows smaller gaps in lane changes, which does
  not fit runs that are hashed and repeated on two machines.

## The uniform AV type `hive-av-v1`

tau 1.5 s, accel 1.5 m/s², decel 2.0 m/s², minGap 2.5 m, speed exactly the limit, decides every 0.1 s, no
randomness, lcSpeedGain 0.5, lcAssertive 1.0. A conservative design choice, not a measured vehicle: 1.5 s is the
middle of what commercial ACC keeps (Gunter et al. 2020); 1.5 m/s² is where the IDM stops amplifying disturbances.
It is the same IDM as the human cars with other numbers, so nothing about SUMO's commands changes for the layers.

## Results

All runs: cloud container (4 cores), all-SUMO (share 0), seed 1, every car goal-routed (`sumo_sweep.py cell`), SUMO
1.27.1. **One seed**: seed-to-seed spread on this scene is about 25%, so these show direction, not size. Outputs
under `outputs/driver-traits/` (not committed).

### Old scene against the new baseline, 30 minutes, measured from minute 10

`v2` = the scene every earlier run used. `baseline-v3` = fitted drivers + random starts + network speed limits.

| | 1,000 cars, v2 | 1,000, baseline-v3 | 1,400, v2 | 1,400, baseline-v3 |
|---|---|---|---|---|
| Mean speed (mph) | 40.5 | 35.2 | 31.6 | 27.0 |
| Fuel (L/100 km) | 7.35 | 8.34 | 8.21 | 9.40 |
| Hard-braking steps per 1,000 car-steps, -3 m/s² | 4.15 | 0.13 | 4.77 | 0.17 |
| ... at -4.5 m/s² | 0.78 | 0.016 | 0.61 | 0.016 |
| Jerk steps per 1,000 | 4.51 | 2.94 | 4.96 | 2.57 |
| Share of car-time standing | 5.8% | 15.0% | 11.8% | 23.0% |
| Share of car-time under 30 mph | 23% | 40% | 42% | 55% |
| Goal legs finished | 1,947 | 1,677 | 2,024 | 1,671 |
| Missed splits | 61 | 78 | 125 | 71 |
| Collision events | 5 | 2 | 6 | 2 |
| Emergency-braking warnings | 31 | 42 | 28 | 63 |
| Mean speed by 2 minutes, from 0 (mph) | 48 46 43 42 41 42 43 43 42 40 39 39 39 39 40 39 | 50 44 43 40 38 38 36 35 34 34 35 35 33 36 36 34 | 45 42 40 37 36 34 33 32 32 32 31 30 30 31 30 31 | 45 36 36 34 34 31 29 28 28 26 26 26 26 26 25 26 |

- **Every collision, in both scenes, is at one junction (node n104, internal lanes `:n104_0`/`:n104_1`), between cars
  at 0 to 2.9 m/s** in a standing queue: SUMO's lane-change model in a junction, not a driving-speed crash. It is a
  property of the map there, not of the drivers; told to the main build thread.
- The new baseline at 1,000 cars is about as congested as the old scene at 1,400. Raising the limit does not offset
  the fitted drivers: the queues at the junctions discharge more slowly with acceleration 1.2 m/s² than with 2.2 to
  3.0. The car counts that mean "free", "busy" and "congested" (memory: congestion from about 1,400) have to be
  re-chosen on the new baseline; from these runs busy is somewhere between 600 and 1,000.
- Speed settles after about 14 minutes at 1,000 cars and after about 18 to 20 minutes at 1,400 (both scenes). A
  10-minute warm-up is not enough at 1,400.
- Fuel per 100 km is higher on the new baseline mostly because more of the time is spent in queues.

### The parts one at a time, 20 minutes, measured from minute 2

| 1,400 cars | v2 | v2 + random start | human-v3 | human-v3 + random start | human-v3r (reaction) | Krauss sigma |
|---|---|---|---|---|---|---|
| Cars SUMO accepted | 1,400 | 1,400 | 1,397 | 1,400 | 1,398 | 1,297 |
| Mean speed (mph) | 35.5 | 35.5 | 30.7 | 30.6 | 28.0 | 35.0 |
| Fuel (L/100 km) | 7.67 | 7.70 | 8.21 | 8.24 | 8.75 | 7.74 |
| Hard braking per 1,000 (-3) | 4.68 | 4.73 | 0.10 | 0.11 | 0.41 | 0.10 |
| Jerk per 1,000 | 5.5 | 5.2 | 3.2 | 3.2 | 4.8 | 58.6 |
| Collisions (SUMO's count) | 0 | 2 | 2 | 0 | 0 | 0 |
| Emergency-braking warnings | 24 | - | 27 | - | 95 | 2 |
| Stop-and-go cycles per car-hour | 7.7 | 7.4 | 7.7 | 8.1 | 8.1 | 6.3 |

600 cars, 20 minutes: v2 48.1 mph, 6.88 L/100 km, hard braking 3.45; human-v3 47.1 mph, 7.00, 0.08; no collisions;
missed splits 0 against 14.

- **Random start places change no aggregate.** They remove the lattice look, and with SUMO's safe start speed every
  car asked for is accepted (the lattice at 12 m/s loses up to 3 cars with the fitted drivers and 103 with Krauss).
  The slow build-up of the first 15 minutes is the junction queues filling, not the start pattern.
- **Hard braking nearly disappears with fitted drivers** (comfortable braking 1.8 m/s² instead of 4.5: the IDM then
  brakes early and gently). On this baseline hard braking leaves almost no room for hivemind to improve; a gain has
  to show in speed, delay, fuel and queue length.

### Waves

Time-space pictures (`wave_probe.py --png`; copies of two in project files `driver-traits/`): in every variant the
long roads run free at 50 mph and more, and all slow traffic is a queue standing back from the junction at a road's
end, with stop-and-go stripes travelling upstream inside the queue. No slow patch starts in open road and grows.
The probe's "moving" patches (0 to 7 a run, 1% to 13% of slow cells, about -6 to -9 km/h) are the upstream edges of
those queues growing, not free-standing waves, which travel at -15 to -20 km/h. Neither fitted drivers, nor
decision intervals of 0.3 to 1.0 s, nor Krauss noise changed this, which agrees with the wave smoothing thread's
four runs. Reason: the junctions meter the flow, so the open stretches carry about 10 cars per lane-km at 1,400
cars, far below the density where a wave can grow. Waves in open road would need a bottleneck inside a long stretch
(a lane drop or a busy on-ramp), which is a map change.

### The uniform AV arms

600 cars, 50% share, 2 minutes, `baseline` drivers with random starts: `none`, `hive-off`, `av-off` and `av-hive`
have the same `inputs_sha`, `traits_sha` and `starts_sha`; `hive-off` changes no setting; `av-off` changes the
settings of exactly the 300 treated cars and of no other; `av-hive` adds the stack's own two (`lane_change_mode`,
`lcStrategic`). No effect size was measured: that is the sweep's job.

### Not done

- More than one seed, and runs longer than 30 minutes (60-minute runs at 1,000 and 1,400 on the user's PC: asked).
- Posted limits were not checked against Caltrans: the 55 mph downtown stretches, if any, are 65 here (OSM's tags).
- The AV type's numbers are a design choice; no sweep of them.


## Human-like perception and reflexes (variants `baseline-v3p`, `baseline-v3h`), December 11

The user: "wait we should have perception and reflexes also be human-like", then "let's just assume they're human but
in optimal condition so aren't distracted aggressive etc". Until now every SUMO car, human or AV, read its leader's gap
and speed exactly and decided every 0.1 s. The variants model an attentive, undistracted human; not the baseline until
the user approves.

| Set | What changes on the human cars | AV cars (UniformAV) |
|---|---|---|
| `baseline-v3p` | SUMO's driver-state device: gap and speed difference to the leader read with a drifting error, changes noticed past a threshold | device errors off |
| `baseline-v3h` | the same, and a decision every 0.3 to 0.7 s (lognormal, median 0.6 s, never above the car's time gap) | errors off, decision every 0.1 s |
| `baseline-v3r` (older) | a decision every 0.3 to 1.0 s, exact perception | 0.1 s |
| `baseline-v3e` | SUMO's Extended IDM with its default errors: a cross-check at share 0 only | cannot be switched off |

Every other trait, the start places and the limits are the baseline's, car by car (tested).

Sizes and sources. Perception follows the Human Driver Model (Treiber, Kesting & Helbing 2006, Physica A 360,
arxiv.org/abs/cond-mat/0404736, table 1): gap error 5% of the gap, speed-difference error 0.01/s times the gap, error
correlation time 20 s. In SUMO's device (sumo.dlr.de/docs/Driver_State.html) that is `initialAwareness` 0.667 and
`errorTimeScaleCoefficient` 30 with the other coefficients at their defaults; the error's deviation read back from a
run is 0.064 (intended 0.067). Reaction is a choice, not a fit. Brake reaction is about 0.7 s to an expected signal
and 1.25 s to a lead car braking (Green 2000, Transportation Human Factors 2(3), 195-216). Two limits keep it shorter
here, so the humans are still on the quick side:

- SUMO 1.27.1's device wraps intervals of 0.8 s and more (`MSDriverState.cpp`, `updateReactionTime` keeps three bits
  of `remquo`'s quotient: 0.9 s becomes 0.1 s, 1.1 s becomes 0.3 s; seen in a run). The interval is capped at 0.7 s.
- An interval is a decision every so often on current information, so the mean delay is half of it (about 0.3 s), and
  SUMO's IDM has no anticipation. The 2006 paper's point is that real drivers stay safe with reaction times above
  their time gap only by looking several cars ahead; delay without anticipation gives crashes people avoid.

Any action step above 0.1 s also makes SUMO switch the whole run to ballistic integration (its own warning), so
`-v3h` and `-v3r` differ from the baseline in that too.

All-human, 1,000 cars, seed 1, 30 minutes, measured from minute 20 (cloud, 8e889b3 + this change; one seed, a
10-minute window: directions, not sizes):

| | baseline-v3 | -v3p perception | -v3h perception + reaction | -v3e Extended IDM |
|---|---|---|---|---|
| Mean speed, mph | 36.3 | 35.2 | 33.3 | 34.1 |
| Fuel, L/100 km | 8.19 | 8.38 | 8.69 | 8.77 |
| Hard-brake steps under -3 m/s^2 per 1,000 | 0.14 | 0.41 | 0.95 | 0.59 |
| Hard-brake steps under -4.5 per 1,000 | 0.018 | 0.019 | 0.052 | 0.013 |
| Goals reached in 30 min | 5,140 | 5,038 | 4,639 | 5,336 |
| I-10 EB lane drop, cars/h (share of time queued) | 1,578 (53%) | 1,224 (86%) | 1,260 (77%) | 1,536 (56%) |
| Emergency-braking warnings | 45 | 39 | 90 | 11 |
| Collisions | 0 | 0 | 0 | 0 |

Reading: human-like sensing and reflexes cost about 3 mph, 6% fuel and 10% of goals, raise hard braking sevenfold
(still under 1 step in 1,000) and give no collisions. The independent Extended IDM lands in the same place on speed
and fuel, so the size is not an artefact of one mechanism. Step time rises from 49 to 73-82 ms with the device.

## Start-up collision in seed 3 and the start variant `+start2`, December 11

Found by the 3-seed PC runs and the lane-planning thread: on seed 3, in every arm, `sumo_348` runs into `sumo_344` on
`w9000000007_3` about 2 s after the start. Cause: the random start placed `sumo_344` 40 m before its lane's end at
75 mph, and its first goal leads off another lane; SUMO stops such a car dead at the lane's end and the next car hits
it. Seed 1 has three such emergency stops without a collision. `baseline-v3+start2` and `baseline-v3h+start2` use the
same place draws without the last 150 m of a lane. First minute, 1,000 cars, all-human, seeds 1/2/3: emergency stops
3/0/1 to 0/0/0, emergency-braking warnings 7/5/8 to 0/0/0, collisions 0/0/2 to 0/0/0. Not a default: it moves the
start places of every seed, so it belongs with the next baseline change.

## Missed splits in mixed traffic, and the baseline `baseline-v4`, December 11 evening

50% share, 1,000 cars, 40 minutes, 3 seeds on the user's PC (tags `h50` on `-v3h`, `h50-base` on `baseline-v3`;
commit e9f1220). Missed splits per 100 legs, all legs:

| Drivers | Arm | Cars that become AV | Cars that stay human |
|---|---|---|---|
| baseline-v3 | all human / av-off / av-follow | 5.9 / 5.1 / 4.6 | 5.8 / 5.4 / 5.1 |
| baseline-v3h | all human / av-off / av-follow | 6.3 / 3.9 / 4.1 | 6.5 / 13.1 / 10.9 |

Isolation (cloud, seed 1, 15 minutes, human cars, all human against 50% av-off): perception only (`-v3p`) 3.8 against
3.8; reaction only (`-v3r`) 5.7 against 13.7. A human deciding every 0.3 to 1.0 s among cars deciding every 0.1 s
misses twice the splits; among its own kind it does not. Whether that is behaviour or an artefact of SUMO's
lane-change model with mixed action steps is not known, so mixed-share results on `-v3h` and `-v3r` are not to be
quoted (same legs against all-human, all cars, on `-v3h`: av-follow -5.5%, av-off -2.6%; on baseline-v3: -2.2%, 0%).

The user's "yes" (6:35 PM): the baseline is **`baseline-v4`** = baseline-v3's drivers with the perception errors,
from the start places clear of lane ends, without slower reflexes. It is the default of `sumo_sweep.py` and
`goal_legs_run.py --driver sumo`; `--drivers baseline-v3` gives the earlier scene. Results before it are on
baseline-v3 (other start places): not comparable cell by cell.

## Reflexes on braking and accelerating only (`baseline-v4e05/-e10/-e15`), December 11 night

Asked: human reflexes of 1 to 1.5 s to the car ahead without slowing lane-change decisions. SUMO's action step
cannot split the two. Its Extended IDM can in part: the acceleration is renewed at action points `treaction` apart
(`MSCFModel_EIDM.cpp`), lane changes stay every step. Two limits: a wanted braking more than `epsilonacc` (1 m/s^2)
harder than at the last action point is acted on in the next step, so it is not a delay to a hard-braking leader; and
the model is not the calibrated IDM (Improved IDM base, its own errors with SUMO's defaults, smaller lane-change gaps,
randomness that differs between platforms). AV cars move to a type of their own (`hive_av`, IDM).

Seed 1, 1,000 cars, 15 minutes from the start (cloud; one seed, short):

| | Human cars missed splits per 100 legs, all-human / beside 50% av-off | Goals reached, all-human / 50% av-off | Collisions |
|---|---|---|---|
| `-v3r` action step 0.3-1.0 s | 5.7 / 13.7 | | 0 |
| `-v3p` perception only (the baseline's drivers) | 3.8 / 3.8 | 2,500 / 2,569 | 0 |
| `-v4e10` Extended IDM, 1.0 s | 2.0 / 2.6 | 2,758 / 2,645 | 0 |
| `-v4e15` Extended IDM, 1.5 s | 2.1 / 2.7 | 2,790 / 2,603 | 0 |

The missed-split artefact is gone. But the Extended IDM humans reach about 10% more goals than the IDM humans and miss
half as many splits, and replacing half of them by the plain AV lowers goals by 4 to 7%: on this model the plain AV is
the worse driver. Variants, not the baseline.

## Commands

    python experiments/sumo_sweep.py cell --seed 1 --share 0 --total 1400 --minutes 20 --sample-s 2 --drivers human-v3 --out outputs/driver-traits/n1400-human-v3
    python experiments/wave_probe.py outputs/driver-traits/n1400-human-v3 --png outputs/driver-traits/n1400-human-v3.png
    python experiments/sumo_sweep.py run --totals 600 1000 --shares 0 50 100 --arms hive-off av-off av-hive --seeds 3 --tag traits-v01

## 60-minute runs on the user's PC, December 11

Commit 34b9b6b, all-SUMO, measured from minute 20, seeds 1 and 2, 8 runs at once, about 34 minutes wall. Outputs on the
PC: `outputs\worktrees\driver-traits-60min\outputs\driver-traits-60min\` (`report.json` has every figure).

| Mean of two seeds (seed 1 / seed 2) | 1,000 cars, v2 | 1,000, baseline-v3 | 1,400, v2 | 1,400, baseline-v3 |
|---|---|---|---|---|
| Mean speed (mph) | 37.5 (37.9 / 37.1) | 32.9 (33.2 / 32.5) | 28.2 (28.0 / 28.4) | 25.1 (25.7 / 24.5) |
| Fuel (L/100 km) | 7.62 | 8.65 | 8.68 | 9.74 |
| Hard braking per 1,000 car-steps, -3 m/s² | 4.54 | 0.14 | 3.95 | 0.13 |
| Jerk steps per 1,000 | 4.76 | 2.79 | 4.30 | 2.32 |
| Share of car-time standing | 10.2% | 18.9% | 15.8% | 23.6% |
| Delay (s/km) | 17.9 | 26.8 | 32.9 | 41.4 |
| Missed splits | 191 / 243 | 305 / 249 | 260 / 306 | 240 / 234 |
| Collisions | 12 / 1 | 6 / 8 | 10 / 5 | 10 / 16 |
| Emergency-braking warnings | 66 / 55 | 89 / 79 | 40 / 46 | 102 / 113 |
| Travelling slow patches (probe) | 0 / 0 | 0 / 4 | 1 / 1 | 7 / 5 |

Mean speed by 5-minute block (mph), seed 1: 1,000 v2 46 42 42 41 39 40 39 38 37 37 39 36; 1,000 baseline-v3 47 40 37 35
34 35 34 32 32 33 33 33; 1,400 v2 43 37 34 32 31 30 30 28 26 26 26 27; 1,400 baseline-v3 40 35 30 27 26 25 26 25 27 26
26 25.

- **Queues stop growing.** The new baseline is level after 15 to 20 minutes (32 to 33 mph at 1,000 cars, 24 to 26 at
  1,400). The old scene drifts down for about 45 minutes. This corrects the 20- and 30-minute reading above that 1,400
  cars "never settles": it does, later. A warm-up of 20 minutes is right for the new baseline.
- Sizes hold across both seeds: speed -12% and -11%, fuel +14% and +12%, hard braking down about 30 times.
- **Every collision in all eight runs is inside junction n104**, nearly all at 0 to 0.3 m/s; the fastest is 5.3 m/s
  (old scene). The count varies from 1 to 16 a run with no clear difference between the scenes.
- No free-standing waves in an hour either.
- One launch failed and was rerun clean: eight cells building the shared reference network at the same time in a fresh
  worktree (netconvert error from `la_sandbox.priority_reference`; cause likely, not confirmed). Build one cell first.
