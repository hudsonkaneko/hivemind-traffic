# RL picker test, Stage 0: is there headroom in the rule driver's choices? (v01)

December 10, 2026, branch `2026-12-10-rl-hivemind-picker`. The user: "ok test it. create a new branch for this run"
(an RL picker choosing among the rule driver's decisions while the rule controller drives). Stage 0 trains nothing:
it asks whether any different choice beats the rule's, before paying for Stage 1 (PPO).

Everything here is SUMO, kinematic, run in a cloud container (4 cores), with `experiments/picker_probe.py`: the live
LA corridor of `traffic/la_live.LaPolicyLoop` without its background run (which never exchanges cars with the
corridor), driver `rule:hivemind-v20-ramp`, 24 of 38 corridor cars ours, 180 s, Pasadena on-ramp, seeds 930 to 937.
Two rule runs of seed 930 are identical, so a trial differs from the rule run only through the forced choice.
A "slow trip" is a pass through the merge area losing 10 mph or more (`experiments/live_slowdowns.py`), counted after
the 30 s warm-up.

## Rule baseline (8 seeds)

49 slow trips in 257 passes, no collision. **47 of the 49 are main-road cars; 2 are ramp cars.** The loss at Pasadena
is paid by the cars the ramp traffic merges in front of, not by the merging cars.

## 0a. Gap choice (one ramp car forced to another gap for its whole pass)

32 ramp passes of ours, sampled at random from the 8 seeds, each forced one gap later and one gap earlier.

- **One gap later never existed:** in all 32 the rule had already chosen the open gap behind the last car it sees.
- **One gap earlier (32 trials):** 4 clean wins (fewer slow trips, passes not reduced), 21 worse, 7 no clear change,
  no collision. Summed over trials: +37 slow trips. Evidence: `evidence/rl-picker-stage0/gap-choice-trials.json`.

## 0b. Headway between our cars (scene-wide, the hive-mind gap table)

| Headway behind a car of ours | Slow trips | Passes | Collisions |
| --- | ---: | ---: | ---: |
| 1.5 s (rule, table off) | 49 | 257 | 0 |
| 1.2 s | 38 | 251 | 0 |
| 0.9 s | 40 | 244 | 0 |
| 0.6 s | 50 | 238 | 0 |

The seed-to-seed spread is large (1.2 s against 1.5 s: per-seed changes -7 to +5), so on 8 seeds the 1.2 s gain is
not distinguishable from noise. Fewer passes at shorter headway is a throughput cost that is not explained here.
Evidence: `evidence/rl-picker-stage0/headway-variants.json`.

## Reading

- The gap-choice decision has almost no alternative to pick from, and the one there is loses two times in three.
  A learned picker over it would most likely copy the rules, as the hive-mind MAPPO did
  (`hivemind-mappo-analysis-v01.md`).
- Headway is the more promising lever, but as a setting it is untested beyond noise, and its benefit, if real, may
  not need a learned picker.
- Stage 1 (PPO) was not started. The user decides the next step.
