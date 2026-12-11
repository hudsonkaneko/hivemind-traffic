# Learned close following, v02: emergency stops, spacing, shield, tuned CACC

Date: 2026-12-11. Follows `learned-close-following-v01.md`. Requested next step: retrain with emergency stops up to
8 m/s², add a Krauss safety shield, tune CACC fairly, rerun the held-out evaluation, validate in SUMO.
Pass bar (set in the project chat): RL no worse than tuned CACC on emergency-stop collisions, while keeping its
string-stability and packet-loss advantage.

## What changed
- **Emergency stops in training:** 25% of braking shocks are 5–8 m/s² for 2–5 s.
- **Spacing policy** (`target_gap`): the target gap is the larger of 2.5 m + h·v and the gap from which this car,
  braking at its own limit after its own lag plus a 0.2 s radio budget, stops 1 m behind a car ahead braking at *its*
  limit, plus 1 m. Cars with strong brakes and quick response follow at h; weak or slow cars keep more room. Braking
  limits are assumed to be shared over the radio.
- **Shield** (`shield_bound`): three designs were tried. Acting from 0 m/s over the worst-case safe speed (smoothly or
  hard) intervened in ordinary transients, cut tuned CACC's string-stable share from 96% to 72–77% on validation, and
  made a shield-in-the-loop RL run jerky (RMS jerk ~5) or, with a soft version, collide (3.7%). The final version is
  a backstop that acts only 1 m/s over the safe speed. It is **off by default**: on the held-out sets it never
  prevented a collision, and at 80% packet loss it made both RL and CACC jerky and string-unstable.
- **CACC re-tuned** on validation seeds 777–780 for the final spacing: kp 0.7, kd 6 (grid in
  `outputs/platoon-rl/cacc_tuning_v02.json`, extended in kd where the grid edge won). v01's CACC used kd 0.7.
- **Plug-in interface** `traffic/close_follow.py`: gap, speeds, packets in; acceleration out; NumPy; checked against
  the simulator in `tests/test_close_follow.py`. `CloseFollower.load(npz)` or `CloseFollower.cacc()`.

## Run 05 (the one that counts)
4096 lines, no shield in the loop, 44 min / 592M car-steps. Validation got worse each 9-minute chunk after the first
(string-stable 95% → 90% → 92% → 88.5%), so training stopped at 44 min and the 9-minute snapshot was selected.
Runs 02–04 were stopped early because their shield design was wrong (above).

## Held-out results (2048 lines per set, seed 20261210; RL selected vs tuned CACC, both without shield)
| set | collisions | min gap m | RMS gap error m | string-stable lines | RMS jerk |
|---|---|---|---|---|---|
| main (25% emergency) | 0 / 0 | 1.91 / 1.82 | 0.88 / 1.89 | 93.3% / 100% | 1.01 / 0.87 |
| emergency stop 5–8 m/s² | 0 / 0 | 1.60 / 0.93 | 1.50 / 3.36 | 100% / 100% | 1.55 / 1.38 |
| braking, loss 0.5 | 0 / 0 | 2.82 / 2.59 | 0.72 / 1.46 | 91.1% / 99.5% | 1.03 / 0.90 |
| braking, loss 0.8 (unseen) | 0 / 0 | 2.60 / 1.21 | 0.85 / 1.59 | 90.8% / 98.9% | 1.25 / 1.09 |
The rule following law collides in 50% of emergency stops (it never brakes past 4.5 m/s²). Full table: `eval.md`.

SUMO (60 cases, 30 of them emergency stops, SUMO moving the cars, `experiments/platoon_sumo_check.py`): no
collisions and 100% string-stable for both; RL min gap 1.7 m vs 2.6 m, RL jerk 4.0 vs 2.6 m/s³.

## Verdict
- Emergency-stop collisions: **met** (0 for both, in JAX and SUMO). The safety came from the spacing policy, not from
  RL or the shield: tuned CACC with the same spacing is also collision-free.
- String stability and packet loss: **not met.** Tuned CACC is more string-stable in every set (99–100% vs 91–100%)
  and stays collision-free at 80% loss too. v01's advantage was against an untuned CACC.
- RL's real advantage: it holds the target gap about twice as tightly (RMS 0.7–0.9 m vs 1.5–1.9 m) and keeps a larger
  worst-case gap in emergency stops. It is jerkier, and in the demo it briefly accelerates when the broadcast starts.

Recommendation: use tuned CACC with the spacing policy as the close-following controller for chain formation now;
keep the RL policy as an option where gap tracking matters more than smoothness.
