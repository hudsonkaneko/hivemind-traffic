# Cars put back at the top of the ramp: wait for room

December 8, 2026. Live SUMO scene only (kinematic; nothing here is physics). Development runs outside the study
ledger. No benchmark row, held-out row, gate, grade, environment rule or training is touched.

## What the user asked

"fix the cars put back at the top of the ramp" (December 8). The ramp note of December 7
(`documentation/ramp-stall-driver-v01.md`, section 5) had reported that cars put back at the top of the ramp
sometimes start at a standstill.

## In short

- **Cause.** The live scene loops: a car of ours that reaches the end of the road is taken off and put back at
  the start, on the main road or (12% of the time) on the ramp. Its start speed on the ramp is the fastest the
  driver's own following rule accepts behind the ramp's last car. When that car had itself just been put back
  and was still within a few metres of the top, the answer was zero, and the car started at a standstill right
  behind it. The next car put back met a car crawling at the top and started at a standstill too.
- **Fix.** A car of ours going back on the ramp now waits off the road until it can start at three quarters of
  the ramp's clear-road start speed or more (`rejoin_ramp_share=0.75`), for at most 6 s (`rejoin_wait_s`), and
  while another car of ours sent to the ramp has not been placed by SUMO yet. It still counts toward the
  scene's total. Main-road put-backs are unchanged: none started under 30 mph in either set of runs.
- **Checked on 16 seeds no setting was chosen on (73 to 88), 1,500 cars, run once:** ramp put-backs that start
  under 18 mph went from 14 of 199 (on 7 of the 16 seeds) to 0 of 202; the slowest start is now 34 mph. The
  waits add up to 13.5 s over the 16 runs (about 0.07 s a put-back), and no wait ran out.
- **It does not change how the merge itself goes.** Over the same 16 seeds the merge measures move both ways and
  are level as a whole (table below). The slowdowns at the merge are a separate matter
  (`documentation/merge-slowdowns-v01.md`).

## Measurements

`experiments/live_merge_check.py run`, driver v16-ramp, 24 cars ours, 1,500 cars, 180 s a seed, with the wait
(the default) and without (`--loop '{"rejoin_ramp_share": null}'`). A put-back is a car's first logged step
after an absence; counted from each run's `policy-cars.jsonl.gz`.

| | Seeds 41 to 56 (found on) | | Seeds 73 to 88 (check) | |
|---|---|---|---|---|
| | no wait | wait | no wait | wait |
| Ramp put-backs | 220 | 215 | 199 | 202 |
| starting under 4.5 mph | 7 | 0 | 12 | 0 |
| starting under 18 mph | 8 | 0 | 14 | 0 |
| Slowest ramp start, mph | 0 | 34 | 0 | 34 |
| Ticks waited (0.1 s each), 16 runs | 0 | 139 | 0 | 135 |
| Waits that ran out (6 s) | 0 | 0 | 0 | 0 |
| Ramp passes | 189 | 186 | 170 | 172 |
| Ramp passes under 20 mph | 8 | 11 | 18 | 18 |
| Ramp passes under 11 mph | 1 | 1 | 4 | 9 |
| Our hard-braking steps (4.5 m/s² or more) | 157 | 159 | 140 | 145 |
| Our steps at 3 m/s² or more | 1,213 | 1,271 | 1,110 | 1,075 |
| SUMO hard-braking steps | 604 | 600 | 623 | 600 |
| Collisions | 0 | 0 | 0 | 0 |

Without the wait the runs on seeds 41 to 56 are the same, number for number, as the v16-ramp runs of December 7.
Runs: `outputs/live-loop/put-back/` (`off`, `wait` on 41 to 56; `coff`, `cwait` on 73 to 88).

## Not solved

- The merge measures are not better: on seeds 73 to 88 two seeds improve (75, 77) and two get worse (87, 88),
  and ramp passes under 11 mph go from 4 to 9. A run changes as a whole when one car starts a second later, so
  these differences are the runs' own spread, not an effect of the wait that was traced.
- A ramp queued back to its top would still take a car at a standstill after the 6 s (`rejoin_slow` counts
  them). It did not happen in 32 runs: the ramp holds at most 8 cars, about 60 m of its 193 m.

## Files

`traffic/live_loop.py` (`SETTINGS['rejoin_ramp_share']`, `['rejoin_wait_s']`, `_ramp_start`, `_ramp_hold`,
`loop_tick`); `tests/test_live_loop.py` (two tests); `experiments/live_merge_check.py` (`--loop`, and
`put_back` counts in `totals.json`).
