# LA loop at 2,000 policy cars of 2,000: speed and throughput, v01 (December 10, 2026)

**Short answer.** High-share runs are headless data collection for the paper (the user: "we don't need live for
those high volume ones we can run headless we just need it for data collection for our paper"). The fastest way
measured to collect that data on this machine is **16 runs side by side, each with the exact speed options and no
helper processes**: about 16 minutes of machine time for each 180 s run, against 3.4 hours for the one run made
earlier the same day. Every figure is SUMO (kinematic), seed 873, the network `d10-wide` driving every car.

## Where a step's time goes (profile at 1,600 policy cars, shares)

One Python process does 80 to 86% of a step, one policy car after another. SUMO's own step and reading the cars
are under 2%, the network's arithmetic about 4%, the per-car log 1.4%. The environment's message delivery tested
every pair of policy cars (16 to 19% of a step). The 3D viewer is not a limit and is not used for these runs.

## Speed options that change no decision (`--fast exact`, off by default, commit b54d5fe)

`traffic/la_sandbox_fast.py`: message delivery from one array of distances, the cars within 600 m of every policy car
from one query, and two repeated lookups kept for the step. Proved by a builder and an independent checker with two
comparison tools: with the option off and on, every row of the per-car log, every car's trace and final position,
the message counters and the inboxes are equal (160,000 rows at 400 policy cars for 40 s; 80,000 rows at 2,000 for
4 s; the rule driver alone at 400 for 20 s). Side by side at 2,000 of 2,000 a step went from 5.6 s to 4.1 s
(1.36 times). Not exercised by runs: message loss above zero (unit tests only), a step after a contact, other seeds.

## Throughput, measured (2,000 of 2,000, `--fast exact`, 40 steps at the start of a run, machine otherwise idle)

| Runs at once | Helpers each (`--helpers`) | One step, each run | A 180 s run takes | Machine time for each 180 s run |
| --- | --- | --- | --- | --- |
| 1 | 12 (the default) | 3.5 s | 1.8 h | 1.8 h |
| 1 | 0 | 6.0 s | 3.0 h | 3.0 h |
| 8 | 12 | 6.3 s | 3.2 h | 24 min |
| 12 | 2 | 7.5 s | 3.7 h | 19 min |
| **16** | **0** | **8.8 s** | **4.4 h** | **16.5 min** |
| 24 | 0 | 12.6 s | 6.3 h | 15.7 min |

All 62 of these runs, whatever the helpers and the load, wrote the same per-car log as the reference run without the
speed options (one digest). Twenty-four at once gains 5% over sixteen and left 20 GB of memory free; sixteen is the
practical choice. A run slows when others run beside it even with a core each (6.0 s alone, 8.8 s with fifteen
others).

**Limits of these figures.** They are from the first 4 simulated seconds of a run; in the 180 s runs a step's time
changed by minute, and a car's inbox of messages is never emptied, so a long run may slow. Lower shares cost less,
roughly in step with the number of policy cars (inferred from earlier runs, not measured with the options on). The
rule driver alone was not timed in this test.

## What drives at 100% (one seed, 180 s, made before the speed options)

| | Rule driver | Network d10-wide |
| --- | --- | --- |
| Collisions | 0 | 3, between network cars, all at junction n129 |
| Mean speed | 29.3 mph (31.5, 28.3, 25.6 by minute) | 35.5 mph |
| Cars standing over 30 s, minute 3 | 5 | 12 |
| Longest stand | 51.8 s | 90.4 s |

The network was fitted on traffic with 80 policy cars in 2,000. It is not safe for paper data at this share.

## Not built

- The second speed part (the hook's gathering for all cars at once, one network pass): started, stopped unfinished;
  the partial code is kept as `outputs/learned-driver/speed/unfinished-hook-rows.patch`, not in the tree. In the
  16-at-once mode it would touch about a tenth of a step.
- The largest remaining part without helpers is each car's flow context, gap plan and lane neighbours (benchmark
  functions, about 2.5 s of a 6.0 s step alone). Doing those for all cars at once with the same numbers is a large
  rewrite and was not started.
- No live view and no replay at high share: not needed.
