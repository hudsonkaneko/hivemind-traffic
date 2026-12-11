# Driver traits on the SUMO base, v01

December 11, 2026. Thread "Add realistic driver variation to SUMO cars", branch `claude/project-thread-vzd8p3`
(off the SUMO-base branch `claude/project-thread-wubp25` with the sweep runner). Status: **built, switch-gated, off by
default.** Nothing measured before this note changes unless `--drivers` is given.

The user's asks, in order: drivers that differ the way real drivers do ("some accelerate faster, brake sooner or
later, average higher or lower speeds"); whether waves should not form at higher densities; hivemind cars as one
uniform base driver ("realistically they would be autonomous and probably use the same policy"); drivers that "react
at different speeds"; and cars that do not "spawn in so uniformly".

## What exists

| Piece | Where | What it does |
|---|---|---|
| Human trait sets | `traffic/driver_traits.py` (`SETS`, `draw`) | Each car's IDM settings drawn from (set, seed, place slot, trait name). Independent of share, arm, car id. |
| Uniform AV type | `traffic/driver_traits.py` (`AV`, `UniformAV`) | A behaviour layer that gives every treated car one fixed parameter set, once. |
| Random start places | `traffic/la_sandbox.place(start=...)`, `driver_traits.START_RANDOM` | Seeded uniform places along each lane, 8 m smallest gap, SUMO's fastest safe start speed. |
| Switch | `experiments/sumo_sweep.py --drivers NAME` | `v2` (default: what every run so far used), `human-v3`, `human-v3r`, `krauss`, `eidm`, and each with `+random`. |
| Arms | `experiments/sumo_sweep.py` | `av-off` = UniformAV alone; `av-hive` = UniformAV + the hivemind stack. `hive-off` and `hive` are unchanged. |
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

RESULTS_PLACEHOLDER

## Commands

    python experiments/sumo_sweep.py cell --seed 1 --share 0 --total 1400 --minutes 20 --sample-s 2 --drivers human-v3 --out outputs/driver-traits/n1400-human-v3
    python experiments/wave_probe.py outputs/driver-traits/n1400-human-v3 --png outputs/driver-traits/n1400-human-v3.png
    python experiments/sumo_sweep.py run --drivers human-v3+random --totals 600 1000 --shares 0 50 100 --arms hive-off av-off av-hive --seeds 3 --tag traits-v01
