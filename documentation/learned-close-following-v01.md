# Learned close following (RL-trained CACC), v01

Date: 2026-12-10. Requested by the user: thousands of parallel lines of our cars, one car brakes or accelerates and
broadcasts it, and the followers are rewarded for matching speed and holding a close gap. Trained for one hour.

## What was built
- `traffic/platoon_jax.py`: a vectorised one-lane simulator in JAX. Lines of 8 cars, 50 ms steps, 20 s episodes.
  Per episode it randomises the time gap h (0.3–0.6 s, plus 2.5 m standstill), the radio delay (50/100 ms), packet
  loss (0–60%, per packet), each car's actuator lag (0.15–0.4 s) and brake/drive limits (5.5–8 / 1.5–3 m/s²), and the
  shock: which car broadcasts, when, how hard (braking 1–6 m/s², or head-car acceleration 0.5–2 m/s²) and for how long.
  It is longitudinal arithmetic, **not SUMO or PhysX**.
- Baselines on the same view: a textbook predecessor-following CACC (Ploeg PD form, kp 0.2, kd 0.7, ACC fallback on
  stale packets) and the project's rule following law (`hivemind_gaps.cacc` + `following_bound` + `reopen`, ported
  to 50 ms steps, its own -4.5/+2 limits).
- `experiments/platoon_rl_train.py`: PPO, one 64x64 policy shared by every follower; the broadcaster's overridden
  samples are masked. Reward: ±1 m band around the target gap, gap error, speed difference to the car ahead and to
  the broadcaster, jerk, braking harder than 4 m/s², amplifying the car ahead's acceleration, closing speed; a
  collision ends the episode with -50.
- `experiments/platoon_rl_eval.py`: ten held-out scenario sets (seed 20261210), 2048 lines each, same scenarios and
  packet draws for every controller; tables, plots and a side-by-side video.

## Run 01
4096 lines, 56.5 min on 4 CPU cores in a cloud container, 587M car-steps, 1280 PPO iterations. Training reward
plateaued after about 5 minutes. Snapshots were compared on a separate validation seed (777); the 28-minute one was
selected (no validation collisions, largest worst-case gap). The final 57-minute policy was slightly less safe.
Outputs: `outputs/platoon-rl/run01/` (not committed): `eval.md`, `eval.json`, plots, `demo_braking.mp4`.

## Results (selected policy vs CACC vs rule law, held-out)
| set | collisions RL / CACC / rule | RMS gap error m | string-stable lines |
|---|---|---|---|
| randomised like training | 0% / 0% / 0.59% | 1.10 / 1.91 / 1.95 | 96.7% / 64.2% / 46.2% |
| braking, loss 0.5 | 0% / 0.15% / 1.22% | 1.14 / 2.08 / 2.41 | 93.5% / 58.4% / 38.7% |
| braking, loss 0.8 (unseen) | 0% / 7.47% / 0.83% | 1.47 / 2.47 / 4.80 | 78.7% / 48.4% / 55.5% |
| h 0.3 s, braking | 0% / 0.15% / 1.51% | 1.53 / 2.42 / 3.27 | 92.4% / 46.3% / 45.3% |
| emergency stop 5–8 m/s² (unseen) | **34.7%** / 21.9% / 79.3% | 2.09 / 3.82 / 2.27 | 97.7% / 77.3% / 46.3% |

- RL beats CACC on string stability, gap error, hard braking and heavy packet loss. It uses the broadcast: the
  followers start braking together (broadcast-off ablation: 59.7% string-stable vs 84.0% with it).
- RL is **worse than CACC on emergency stops harder than it was trained on** (34.7% vs 21.9% collisions), has rare
  collisions (0.05%) in two in-distribution sets where CACC has none, and has higher jerk (1.15 vs 0.76 m/s³).
- CACC keeps more car-steps within ±1 m (94% vs 91%); its RMS error is larger because of large excursions after shocks.
- The rule law collides in about 1% of ordinary cases because it never brakes harder than 4.5 m/s² while shocks reach
  6, and it was tuned for SUMO's instant response, not for actuator lag.
- d10-wide was not evaluated: it is not pushed, and its input is the environment's 121-value observation with history
  and scene slots. Filling those from a one-lane line would test the adapter, not the driver.

## Next
Train with emergency stops up to 8 m/s² and add a safety shield (the Krauss bound) before any SUMO/PhysX test; then
validate the selected policy in SUMO on the close-line checks of `experiments/hivemind_line.py`.
