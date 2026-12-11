# Policy speed parity with SUMO, v01 (stopped, December 11, 2026)

Status: **stopped by Hudson's decision to build the hivemind stack on SUMO's own driver.** Kept as a record. Both
code changes below are behind settings that are **off by default**, so driving is unchanged.

## Question
The loop video (600 cars, 50%, seed 1) showed hivemind cars at about 42 mph and SUMO cars at about 51. Is that real?

## Method
Share-sweep cells (`experiments/share_sweep.run_cell`), seed 1, 600 cars, 50% share, 3 simulated minutes. Every car
is logged every 0.5 s (`scripts/speed_parity/speed_probe.py`). The main comparison is **the same 300 place slots**
driven by SUMO (share-0 run) against the same slots driven by the policy. Places, goals and SUMO drivers are fixed
by the seed, so this is a matched-trip comparison. Fuel comes from SUMO's own model (getFuelConsumption, default
class), measured from t = 60 s on. Accel work is the integral of positive a times v, per km.

## Results (same 300 slots; SUMO-driven: 51.5 mph, 6.55 L/100 km, 51 m2/s2 per km)

| arm / change | mph | L/100 km | accel work/km | hard brakes /1k car-steps | collisions |
|---|---|---|---|---|---|
| plain rule driver (integration 4p1z0m) | 43.9 | - | - | 0.89 | 0 |
| + route layer | 42.8 | - | - | 0.83 | 0 |
| + hive calls / close following | 41.6 | - | - | 1.22 | 0 |
| + intent cooperation (video config) | 41.6 | - | - | 1.17 | 0 |
| video config on 6eedbc7 (far-merge fix) | 45.3 | 6.86 | 190 | 1.27 | 0 |
| + distance-based pace, 0.5 m/s2 | 47.2 | 7.17 | 232 | 1.30 | 0 |
| + distance-based pace, 0.3 m/s2 | 47.0 | 7.12 | 231 | 1.60 | 0 |
| + v14_open_road_free | 45.3 | 6.86 | 187 | 1.36 | 0 |
| + v14_open_road_free, pace floor off | 46.7 | 7.15 | 240 | 1.32 | 0 |
| + v14_open_road_free, pace off | 47.3 | 7.37 | 258 | 1.65 | 0 (1 car stood > 60 s) |

The other (untreated) SUMO cars also lose 1 to 2 mph when policy cars are present (51.6 mph down to 49.6-50.8).

## Findings
- The gap is real and comes from the base driver. The cooperation layer costs almost nothing.
- Cause 1, fixed in the readiness branch (6eedbc7): a merge kilometres ahead capped the target at 45 mph. That fix
  is worth +3.7 mph.
- Cause 2: the RAMP_V20 pace rule caps each car at the slowest car within 420 m, policy cars included, with a
  45.9 mph floor cap. It was the lowest term in 44% of decisions. Loosening it buys 1 to 2 mph, but costs 4 to 12%
  fuel and more hard braking.
- Underneath: policy cars do about 4x SUMO's acceleration work per km even with the training-era v14 target removed
  on open road. The route/braking thread traced this to the following law overshooting. It suspects the curve cap
  (2.5 m/s2 lateral, binding on about 20% of the network; SUMO cars ignore curves).
- No variant reached parity without extra fuel. A speed fix on this driver needs the oscillation fixed first.

## Code (off by default)
- `traffic/ramp_driver.py`: RAMP `pace_approach_m_s2`, `pace_gap_s` (distance-based pace bound). Tests:
  `tests/test_pace_approach.py`.
- `traffic/v15_rule_expert.py`: SETTINGS `v14_open_road_free` (the free-road target where the v14 target has only
  open-road bounds).
