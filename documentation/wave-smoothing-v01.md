# Wave smoothing v01: built, not measured

December 11, 2026. Design: the Claude Doc "Hivemind wave smoothing: design plan v01" (project thread "Design wave
smoothing with fuel efficiency"). **Built only.** On the user's decision, no performance comparison is run until
the base rule driver matches SUMO's cars on speed, braking and fuel; then the settings are re-tuned and measured.
Do not merge ahead of that parity work.

## What it is

Hivemind cars share where traffic ahead is slow and ease off early instead of braking into it. It is one more term
in the rule driver's Level 1 minimum (`compose`'s extra terms), `free_term(speed, cap)` and never below -1 m/s^2,
so every safety term still wins, the lane command is untouched, and the driver's own target (MOBIL's passing test)
is unchanged. Off by default (`HIVE['smooth'] = None`): with it off no code path changes.

- `traffic/wave_smooth.py`: the arithmetic, no SUMO. The cap (meet a slow zone's **mean** speed at 0.5 m/s^2,
  1.0 within 150 m; a moving wave is met earlier), PI with saturation for the radio-off mode, a 0.5 m/s per second
  rate limit, a gap ceiling (cap lifted above max(3 s, 60 m) until the gap is under 2 s, against cut-ins), a stale
  horizon released at the rate limit. `Horizon`: 100 m bins per edge and lane, newest row wins, 10 s age limit,
  zones classed as a moving wave or a fixed bottleneck (a ramp merge).
- `traffic/wave_layer.py`: in the driver. Road reports (kind `road_report`) every 0.5 s on the driver's call
  channel, so loss, silence and the radio-off settings act on them; each car reports its own speed and the speed of
  the car its sensors see ahead (often a SUMO car). A car following a talking hivemind car by the gap table does not
  smooth (its line leader does); a car in an intent-cooperation job does not, unless the zone is within 150 m.
- `experiments/share_sweep.py`: arms `hive-smooth` (horizon) and `hive-smooth-local` (PI with saturation, no road
  reports). Not in `ARMS`, so existing plans and presets are unchanged: name them with `--arms` / `--arm`. The
  driver's `wave` counts are in each cell's `radio` log.
- `traffic/sweep_safety.py`: fuel (L/100 km), CO2 (g/km) and firm braking (at or below -3 m/s^2) for every car,
  hivemind and regular, from SUMO's emission model. No vehicle type sets an emission class, so every car uses
  SUMO's default HBEFA3/PC_G_EU4; the groups compare, the absolute numbers describe an older petrol car.

## Checked

- Unit tests: `tests/test_wave_smooth.py` (9), and two new tests in `tests/test_share_sweep.py` (fuel and firm
  braking by group; the smooth arms' settings). 165 tests of the driver, close following, calls, order, v02,
  intent cooperation and the share sweep pass.
- SUMO smoke, 600 cars, 25%, 1 minute, seed 1, both arms: they run, 0 collisions, road reports flow (179,702 copies
  sent, 102,370 delivered; the rest out of reach). Step cost about as the `hive` arm. These are not results.

## Wave check (share 0, before building)

At 600 cars, all SUMO, 30 minutes, seeds 1 and 2: no moving stop-and-go waves. Slowdowns occur at a few fixed spots,
mostly right lanes where ramps merge (about 4.5% of 50 m stretches ever slow, none always slow, no consistent
upstream travel). So on the full loop at this density the fixed-bottleneck mode is what can act. Moving waves need a
denser loop (after the vectorization work) or a scheduled-braking pulse scene.
