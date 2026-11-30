# Hive-mind MAPPO plan v01, Phase 0: counting the room

Label: offline reading of saved SUMO records (plan v16 benchmark steps held-out-7, study-01, study-02, dev-06); nothing simulated; post hoc.

"Ours" is a car the benchmark controls. A "background car" is one SUMO drives: the benchmark's stand-in for a human driver. A "mainline car of ours" started on the mainline, so it could open a gap; a "ramp car of ours" started on a ramp, so it is a partner in the queue.

## What was read

| Step | Driver | Rows read | Rows its own grading failed |
|---|---|---|---|
| dev-06 | expert-v11 | 70 | 5 |
| held-out-7 | expert-v12 | 210 | 21 |
| study-01 | expert-v11 | 420 | 35 |
| study-02 | expert-v12 | 60 | 8 |

Expert v12 runs v11's decisions on every task but passing, so merges, following and cruise are read from all three of held-out-7, study-01 and dev-06 (700 episodes), and passing from v12's own two.

## A. Merging cars: held-out-7, study-01 and dev-06 together (50 rows a case)

| Case | Ramp cars | Waited 1 s or more | of those, a mainline car of ours among the cars waited for | only a ramp car of ours | Waiting decisions with a mainline car of ours | Failing ramp cars | of those, with a mainline car of ours | Failing rows where every failing car had one |
|---|---|---|---|---|---|---|---|---|
| I-110 merge | 68 in 50 rows | 65 | 49 (75%) | 5 | 8,482 of 15,102 (56%) | 14 | 9 | 9 of 14 |
| Pasadena merge | 68 in 50 rows | 50 | 46 (92%) | 0 | 3,973 of 6,406 (62%) | 17 | 16 | 14 of 15 |
| Adams merge | 68 in 50 rows | 58 | 52 (90%) | 0 | 4,105 of 6,700 (61%) | 2 | 2 | 2 of 2 |

| Case | Wait of the cars that waited, median | Seconds below 5 m/s, median | Speed at merge completion over the legal speed, median | Ramp cars with a neighbour braking past 3 m/s² near the merge | of those, the braking car was ours |
|---|---|---|---|---|---|
| I-110 merge | 24.7 s | 0.0 s | 0.44 | 12 | 0 |
| Pasadena merge | 14.5 s | 14.1 s | 0.39 | 1 | 0 |
| Adams merge | 13.8 s | 14.2 s | 0.47 | 0 | 0 |

## A. Merging cars: held-out-7 alone (expert v12, 15 rows a case)

| Case | Ramp cars | Waited 1 s or more | of those, a mainline car of ours among the cars waited for | only a ramp car of ours | Waiting decisions with a mainline car of ours | Failing ramp cars | of those, with a mainline car of ours | Failing rows where every failing car had one |
|---|---|---|---|---|---|---|---|---|
| I-110 merge | 25 in 15 rows | 23 | 16 (70%) | 3 | 2,419 of 5,631 (43%) | 6 | 3 | 3 of 6 |
| Pasadena merge | 25 in 15 rows | 17 | 15 (88%) | 0 | 1,208 of 2,198 (55%) | 6 | 5 | 4 of 5 |
| Adams merge | 25 in 15 rows | 21 | 17 (81%) | 0 | 1,163 of 2,268 (51%) | 2 | 2 | 2 of 2 |

| Case | Wait of the cars that waited, median | Seconds below 5 m/s, median | Speed at merge completion over the legal speed, median | Ramp cars with a neighbour braking past 3 m/s² near the merge | of those, the braking car was ours |
|---|---|---|---|---|---|
| I-110 merge | 24.1 s | 0.0 s | 0.44 | 5 | 0 |
| Pasadena merge | 14.6 s | 13.2 s | 0.42 | 0 | 0 |
| Adams merge | 11.2 s | 12.8 s | 0.48 | 0 | 0 |

## A. How far the helper was when it first mattered (all three steps)

Each mainline car of ours that a ramp car waited for, at the first decision it was waited for: the straight-line distance between the two cars, and its rank by distance among our other cars.

| Case | Mainline cars of ours waited for | Within 150 m then | Within 150 m and among the 5 nearest of ours | Distance, median |
|---|---|---|---|---|
| I-110 merge | 75 | 75 (100%) | 71 | 38.0 m |
| Pasadena merge | 99 | 48 (48%) | 46 | 157.4 m |
| Adams merge | 106 | 58 (55%) | 57 | 138.9 m |

Controls: the 350 episodes with one car of ours have 250 ramp cars, and 0 of them had a car of ours in the stream, as they must.

## A. What opening a gap would cost: the yield merges (Pasadena and Adams)

98 ramp cars waited at a yield line with a mainline car of ours among the cars waited for. Plan v16's gap-opening model on each: the helper brakes at 1.0 m/s² by the least speed that makes the gap in front of it pass the rule driver's own gap test, and the ramp car crosses at its best case. "Call at first decision": the helper starts when the ramp car first decides at the entry. "Call at 150 m": it starts when the two cars are first within 150 m. Medians, with the range in brackets.

| Case | Call | Ramp cars with a gap one of ours could open | Plans found (failing cars) | Helper slows by | Helper falls back by | Time from the call to the crossing | Ramp car crosses sooner than its first passing gap | Line speed, helped against unhelped | Helper ends behind by | Cars behind it (SUMO) end behind by | Helper and cars behind lose in all | Plans where the ramp car gains more than they lose | Hardest braking: helper, cars behind |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Pasadena merge | at first decision | 30 of 46 | 24 (9) | 4.8 m/s (0.4 to 6.7) | 32 m (3 to 50) | 8.6 s (4.2 to 13.8) | 7.5 s (4.2 to 11.9) | 9.2 against 9.0 m/s | 4.5 s (0.5 to 5.4) | 41 (23): 3.2 s (0.3 to 8.4) | 9.1 s (1.6 to 35.0) | 8 of 24 | -1.53, -2.51 m/s² |
| Pasadena merge | at 150 m | 30 of 46 | 4 (3) | 3.5 m/s (0.4 to 6.0) | 26 m (3 to 50) | 8.3 s (7.3 to 13.8) | 8.1 s (6.3 to 11.9) | 16.4 against 14.8 m/s | 3.1 s (0.5 to 4.6) | 11 (5): 2.8 s (0.3 to 8.4) | 8.0 s (1.6 to 35.0) | 2 of 4 | -1.53, -2.51 m/s² |
| Adams merge | at first decision | 32 of 52 | 26 (2) | 4.7 m/s (0.5 to 7.3) | 31 m (2 to 45) | 8.1 s (3.3 to 14.4) | 6.8 s (2.1 to 12.8) | 9.3 against 9.1 m/s | 4.5 s (0.8 to 6.0) | 36 (23): 2.9 s (0.3 to 4.9) | 8.6 s (2.5 to 14.5) | 8 of 26 | -1.62, -1.03 m/s² |
| Adams merge | at 150 m | 32 of 52 | 7 (2) | 2.9 m/s (0.5 to 5.8) | 6 m (2 to 23) | 5.4 s (3.3 to 7.0) | 6.9 s (2.1 to 12.8) | 14.7 against 13.8 m/s | 3.0 s (0.8 to 3.9) | 11 (10): 0.7 s (0.3 to 2.5) | 3.3 s (2.5 to 6.4) | 5 of 7 | -1.62, -0.39 m/s² |

With the ramp car held to a gentle approach (braking at most 1.9 m/s²) instead of its best case:

| Case | Call | Plans found (failing cars) | Helper slows by | Ramp car crosses sooner | Helper ends behind by |
|---|---|---|---|---|---|
| Pasadena merge | at first decision | 21 (8) | 6.1 m/s (0.4 to 8.1) | 7.4 s (2.2 to 11.9) | 6.7 s (0.5 to 7.7) |
| Pasadena merge | at 150 m | 4 (3) | 3.8 m/s (0.4 to 6.3) | 8.1 s (6.3 to 11.9) | 3.1 s (0.5 to 4.9) |
| Adams merge | at first decision | 23 (2) | 5.5 m/s (0.5 to 8.2) | 5.8 s (2.1 to 12.8) | 6.4 s (0.8 to 7.6) |
| Adams merge | at 150 m | 4 (2) | 1.2 m/s (0.5 to 3.0) | 11.9 s (5.8 to 12.8) | 1.3 s (0.8 to 3.5) |

The model's own check: the rule driver's recorded crossing less the model's first passing gap is a median of -0.4 s (Pasadena merge), -0.3 s (Adams merge), so the model's "first passing gap" is close to what the driver did on the typical car. The spread is wide (-20.8 to 12.9 s, -24.3 to 12.3 s), so single cars can be far off.

## A. The room beside a car of ours: the I-110 lane change

On I-110 the ramp lane ends and the car must change into the next lane. While a mainline car of ours was one of the two cars forming the gap beside it and the change was refused, the gap was short of the environment's own check (required gap less the smaller of the current and the projected gap, front plus rear) by the metres below. "Helper's cost" is those metres over the helper's speed: the time it loses by falling back that far.

| Steps | Ramp cars that waited beside a mainline car of ours | Their wait beside it, median | Metres short, median of each car's median | Helper's cost, median |
|---|---|---|---|---|
| all three | 49 of 65 that waited | 17.2 s | 24.6 m | 1.4 s |
| held-out-7 | 16 of 23 that waited | 15.7 s | 24.6 m | 1.4 s |

## B. Passing (Adams, 4 of our cars in 16; expert v12)

| Step | Rows | Failed the passing gate | Never within reach of the pass | Left lane refused by background cars only | A car of ours among the cars that refused it |
|---|---|---|---|---|---|
| held-out-7 | 15 | 5 | 2 (rows 111, 167) | 3 (rows 69, 153, 181) | none |
| study-02 | 30 | 7 | 5 (rows 13, 153, 223, 251, 419) | 0 (rows —) | row 167: ours alone 4.1 s, ours and a background car 1.6 s, background alone 12.2 s; row 335: ours alone 3.8 s, ours and a background car 0.8 s, background alone 13.0 s |

Rows that passed although a car of ours refused the left lane for a time: held-out-7 row 195 (9.5 s); study-02 row 83 (9.9 s); study-02 row 97 (6.1 s); study-02 row 181 (20.6 s); study-02 row 307 (0.7 s).

## C. Following: how often one of ours is behind one of ours (all three steps)

Every controlled car and decision above 5 m/s. "Behind" means within 3 s of the car ahead in its lane.

| Case | Our cars | Moving car-seconds | Behind one of ours | Behind a background car | Further than 3 s | Time gap behind ours, mean | Seconds under 2 s behind ours | Road a 0.6 s gap would free, mean per car |
|---|---|---|---|---|---|---|---|---|
| I-110 merge | 8 | 15,180 | 22% | 30% | 48% | 2.37 s | 102 | 30 m |
| Cruise (v05 road) | 1 | 8,251 | 0% | 26% | 74% | — | 0 | — |
| Passing (v05 road) | 1 | 8,292 | 0% | 17% | 83% | — | 0 | — |
| I-110 following | 8 | 14,830 | 28% | 39% | 34% | 2.31 s | 241 | 29 m |
| Ramp 120 m, 2 lanes | 1 | 4,046 | 0% | 18% | 82% | — | 0 | — |
| 60 mph cruise (v02 road) | 8 | 33,315 | 27% | 0% | 73% | 2.41 s | 0 | 48 m |
| Ramp 180 m, 2 lanes | 1 | 4,034 | 0% | 19% | 81% | — | 0 | — |
| Ramp 180 m, 4 lanes | 1 | 4,122 | 0% | 21% | 79% | — | 0 | — |
| Pasadena merge | 8 | 10,061 | 24% | 34% | 42% | 2.32 s | 209 | 42 m |
| Adams merge | 8 | 10,978 | 24% | 34% | 42% | 2.29 s | 320 | 42 m |
| Pasadena merge, focused | 1 | 1,253 | 0% | 19% | 81% | — | 0 | — |
| Adams merge, focused | 1 | 1,387 | 0% | 12% | 88% | — | 0 | — |
| Pasadena dense following | 8 | 10,262 | 32% | 39% | 29% | 2.25 s | 517 | 40 m |
| Adams passing | 4 | 4,935 | 4% | 34% | 61% | 2.38 s | 54 | 46 m |

## What this cannot say

- **It is not a simulation.** SUMO's cars would react to a helper that slows, the ramp car's driver would have to take the opened gap, and the merge gate's speed band follows the stream. Nothing here predicts a row passing.
- **The cost model is plan v16's**, with its limits: the stream is rebuilt from the ramp cars' records at constant speeds, our cars behind the helper follow by SUMO's IDM as a proxy, and the ramp car is given its best-case approach.
- **A rear car in the left lane is identified by position** on the passing rows (within 1.5 m of the recorded gap), because the records give its gap and not its id. Front cars are identified by id.
- **A braking neighbour is identified by its acceleration**: it is ours if one of our cars' own records shows the same value at the same instant. A car of ours that had already left the controlled stretch would be missed.
- **Who is behind a car is not recorded**, so "a human driver close behind" could not be counted.
- **Expert v11 stands in for v12** on study-01 and dev-06 (the same decisions off passing tasks).
