# Plan v16 study: the dataset, and where expert v11 fails

- **Asked** (November 28, 2026, after held-out-4): "raise budget to get more data to study. then parse through all
  the data, organize it as if you are prepping for machine learning analysis. then analyze the data for anything or
  any metrics that can be used to infer places we can specifically improve at."
- **Budget:** the v16 study cap rose by 800 s, to round 24's total plus 800 s. The study run charged 348.6 s, which
  leaves 682.9 s.
- **Nothing else changed:** expert v11, the gates, the road and the 3D model.
- **What this note is:** an analysis of recorded SUMO runs (kinematic; no physics). The fixes it suggests are
  hypotheses to test, not results.

## The study run

- **Set:** `v16-study` is the same 14 cases at 30 new seeds (6959001–6959030), 420 rows, in phase `v16-7`. It was
  declared study data before it ran, so it is not a held-out check.
- **Result:** expert v11 (unchanged) passes **385 of 420 (91.7%)**.
- **Events:**
  - 6 cut-ins, 4 stops and 1 override episode.
  - **1 free-road stop** (row 228, the 2-lane 120 m ramp; the row fails). No driver had this event kind in any
    earlier v16 benchmark run.
  - No collisions or emergencies in any of the 1,512 episodes.
- **The goal:** as recorded (at least 90% of a fresh held-out set, run once), it is still **not met**: held-out-4 was
  that check, with 186 of 210.
- **All rows v11 was never tuned on:** 714 rows (development-d 37/42, held-out-3 38/42, held-out-4 186/210, study
  385/420). v11 passes **646 (90.5%, 95% interval 88.1–92.4%)**. So v11's true rate is close to 90%, and the 42-row
  and 210-row checks were too small to settle which side of 90% it is on.

## The dataset

The tables live outside Git, in `outputs/highway-merge-v16/dataset/`. Each has a label column.

| Table | Rows | One row per | Label |
|---|---|---|---|
| `episodes.csv` | 1,512 | benchmark step × row | `rebaselined_pass` |
| `route_cars.csv` | 6,372 | controlled car in an episode | `route_passed` |
| `merge_cars.csv` | 965 | graded merging car | `qualified` |
| `decisions.csv.gz` | 520,630 | graded merging car × 0.1 s decision | `speed_match_rebaselined` |

- **Sources:** all 19 v16 benchmark steps: drivers v5–v11 on the development, development-b/c/d, held-out 1–4 and
  study row sets.
  - A `split` column (development, held_out, study) keeps tuned-on rows apart from fresh ones.
- **Checked:** every re-baselined verdict was rebuilt with `experiments/v15_regrade.py` and matches its step's report
  (0 mismatches).
- **Columns:**
  - Case features: road, scenario, lanes, ramp length, controlled cars.
  - The gates' inputs: band misses and their direction and timing, neighbour braking, stops, jerk, overrides,
    headway and TTC.
  - Movement: speeds before entry, crawl time.
  - The expert's own state from `expert.jsonl`: hold and run-up time, hold speed, commits, planned go and arrival
    times, cars waited for.
- **Committed alongside** (`documentation/evidence/v16-dataset/`):
  - `dictionary.json`: every column, described;
  - `build.json`: each source's `results.jsonl` sha256, the counts and the parity check;
  - `analysis.json`: every number below.
- **Rebuild** (67 s with 12 workers at below-normal priority; nothing is simulated):

  ```powershell
  python experiments/v16_dataset.py 12
  ```

  then:

  ```powershell
  python experiments/v16_dataset_analysis.py
  ```

## Where the failures are

Expert v11 on the 714 rows it was never tuned on: 68 failures.

| Case | Passed | Rate | Failures |
|---|---|---|---|
| Pasadena merge, 8 of 16 cars | 34/51 | 66.7% | 17 merge quality |
| I-110 merge | 35/51 | 68.6% | 16 merge quality, 1 route + jerk |
| Pasadena merge, focused | 37/51 | 72.5% | 14 merge quality, 1 route |
| Adams passing, 4 of 16 cars | 40/51 | 78.4% | 11 passing gate |
| cruise (v05) | 48/51 | 94.1% | route checks (2 avoidable braking, jerk) |
| passing (v05) | 49/51 | 96.1% | jerk |
| ramp 120 m, 2 lanes | 49/51 | 96.1% | stops, jerk |
| 3 cases | 50/51 each | 98.0% | 1 each |
| 4 cases | 51/51 each | 100% | none |

- **Four cases hold 58 of the 68 failures.**
- **No iteration has moved the Pasadena merges:** on the 70 shared development rows, every driver from v5 to v11
  passes 3 of 5 on both of them.

## Finding 1: the Pasadena yield-line waits (31 failing rows; up to 26 recoverable)

- **All 32 failing Pasadena cars are too slow,** never too fast.
  - 30 of them miss while the expert is waiting at the yield line (its hold or run-up phase), inside the graded
    window (the 8 s before the merge completes).
  - 74% of their missed samples are waiting samples.
- **Miss rate by second before merge completion** (failing cars):

  | Seconds before | 8 | 7 | 6 | 5 | 4 | 3 and later |
  |---|---|---|---|---|---|---|
  | 8 of 16 | 94% | 90% | 92% | 47% | 12% | 0–4% |
  | focused | 99% | 99% | 91% | 38% | 14% | under 8% |

- **The deciding measure** is how far the band's lower edge sits above the waiting car. Of the 63 cars that wait
  inside the window:
  - more than 2 m/s above: **30 of 33 fail**;
  - otherwise: **0 of 30 fail**;
  - more than 4 m/s above: 25 of 25 fail.
  - Its AUC is 1.0. The time from the wait's end to the merge separates less well (AUC 0.79), and some long waits
    pass.
- **How it happens** (held-out-4 row 38, the worked example):
  - The car crawls at 0.95 m/s, about 4 m short of the stop line, waiting for mainline cars.
  - Meanwhile the environment's road target is about 15 m/s, and the gate's reference rises toward it at 1.5 m/s².
    Over the window's first 3 s, the band's lower edge goes from 10.2 to 14.2 m/s.
  - The reference restarts from the car's speed only when the road target dips below it and comes back up. On the
    waits that pass, that dip happens (road target 4–8 m/s).
  - So the failing cars wait while the environment's road target already expects them to be moving. In row 38 the
    expert commits 3 s into the window, crosses the line at about 2 m/s, and is back in the band about 4.5 s before
    completion.
- **Why the road target stays high** (checked in the code and the recorded traces):
  - At a yield entry, the environment's `merge_context` (`traffic/highway_flow_context.py`) projects every nearby
    car onto the lane past the stop line and takes the nearest one behind us as the gap's rear. That includes the car
    queued behind us on our own ramp.
  - In row 38 that rear is ramp car `ramp_1`, 4.2 m behind at about 1 m/s, for most of the wait. The environment's
    gap plan then sees an open gap behind mainline car `main_3` and asks for 15.1 m/s.
  - The mainline car that closes that gap, `main_0` (23 m/s, alongside about 3.3 s after `main_3`), is not seen until
    it is alongside. So v11 is waiting for a real mainline car that the grade's plan cannot see.
  - Across the fresh Pasadena rows, in the graded window while the expert waits:

    | Gap plan (slot / rear) | Failing cars | Passing cars |
    |---|---|---|
    | between / ramp car | 524 samples (56%) | 0 |
    | behind a mainline car / none | 312 (34%) | 925 (99.7%) |
    | between / controlled car | 93 (10%) | 3 |

  - In the traces, those ramp rears sit 4–15 m behind at 1–2 m/s. The controlled-car rears were all on our own ramp
    lane.
- **What-if: a gate that ignores cars queued behind us** (offline, nothing simulated). Suppose the gate did not
  count waiting samples while the plan's rear is a car queued behind us on our own ramp:
  - ramp cars only: 19 failing cars pass and no passing car changes; 18 rows flip, so **664 of 714 (93.0%)**;
    held-out-4 would be 193 of 210.
  - ramp and controlled cars: 21 cars, 20 rows, **666 of 714 (93.3%)**; held-out-4 would be 195 of 210.
  - The direct fix would be in `merge_context`: take the rear from the mainline stream, not from our own ramp. That
    also changes what the policies observe.
  - Either is a change to the gate or the environment, so it is **your decision**. The goal's rule would then need
    a fresh held-out check, run once.
- **The proposed rule, re-graded exactly** (`experiments/v16_whatif_queued_rear.py`). This is the real re-grade code
  with one extra rule, over all 19 recorded steps; nothing is simulated:
  - **Rule:** at a yield entry, while the car is at most 3 m/s, a decision is not graded when the gap plan's rear is a
    car queued behind us on our own approach. That is a ramp-flow car, or a controlled car approaching the same yield
    line from the same lane. The rule uses only what the environment records, not the driver's own state.
  - **Result:** 26 cars go from fail to pass (25 Pasadena, 1 Adams merge) and none the other way, for every driver
    from v5 to v11.
    - v11 on its 714 never-tuned rows: 646 → **661 (92.6%)**.
    - Held-out-4: 186 → 193 of 210.
  - **Without the 3 m/s condition,** 2 passing cars would fail. They drive through the entry inside the band with a
    car following them, and losing those samples drops their match below 0.9.
  - **Still your decision:** this is a gate change. The goal would then need a fresh held-out set, run once with the
    rule in place. Re-grading held-out-4 after studying it doesn't count.
- **Worth:** if those waiting misses were gone, 27 of the 32 cars would pass, which flips 26 rows: **672 of 714
  (94.1%)**. On held-out-4 alone that is 186 → 197 of 210. This is an upper bound: it assumes the fix changes
  nothing else.
- **What it suggests** (untested):
  1. **A timed rolling start.** When the road target is high, hold further back and run up so the car crosses the
     line at its planned time with speed, instead of crawling to 4 m short of the line.
     - Expert v8 tried a slower hold with a 3 s run-up at 1.2 m/s² and dropped it, because the later arrival added a
       mainline car to wait for.
     - A version that keeps the planned crossing time has not been tried.
  2. **Take the environment's gap** when v11's own rear check (the car behind brakes at most 2 m/s²) allows it.
  3. **Restart the gate's reference while the car holds at the line.** This changes the gate, so it moves the
     goalposts; it is not proposed without your decision. The cause above points to a narrower gate fix: the queued
     car behind us should not count as the gap's rear.
  - Plan v16's option B (an acceleration lane) is meant to shorten or remove these waits (unverified). It needs edits
    to the 3D model, which you have kept off-limits.

## Finding 2: the I-110 merge (16 failing rows)

- **17 failing cars:** 10 on neighbour braking (7 of them at about −4.5 m/s², the gate allows −3), and 7 too slow.
- **Neighbour braking:**
  - The brakes are spread from 7.3 s before to 4.5 s after the merge completes.
  - Only 3 of the 10 fall between 0.5 s before and 2 s after the car's own lane change, and 2 of the 10 rows have a
    cut-in event.
  - The gate records any neighbour's braking, and its own record says this is not causal attribution. So up to 7 of
    these brakes may come from background traffic.
  - Not counting those 7 would flip 6 rows (an upper bound).
  - **Data gap:** which neighbour brakes is not recorded per sample. Telling our braking from background braking
    needs that id.
- **Too slow:**
  - The car brakes at about −2 m/s² into its gap at the lane change, down to 5.7–7.5 m/s, while the band's lower
    edge is about 10–12 m/s.
  - It then accelerates at about 1.7 m/s² and stays more than 2 m/s below the band for 5–6 s.
  - **Why it brakes** (checked in study row 112 and held-out-4 row 182, from the traces and the code):
    - The braking comes from the expert's following-bound term for the car ahead in the lane it is leaving. That
      car is a slow controlled car on the auxiliary lane at about 5.6 m/s. The expert's IDM and free terms both ask
      to accelerate.
    - In the second half of the 3 s lane change, the environment's own hard bound (`_bounds` in
      `environments/highway_merge_v15_env.py`, the context's own-lane front) is that same slow car. In row 112 it
      allowed at most about 11.0 m/s at 31.5 s, falling to about 9.4 m/s at 32.5 s.
    - So the expert brakes early so that it is not clamped at −4.5 m/s² when the lanes switch. At the end it is 2–5
      m/s below the band, the gate's road target jumps to 18 m/s, and its reference rises at 1.5 m/s² while the car
      can accelerate at about 1.7 m/s².
  - **How common:** of the 7 fresh I-110 cars that fail the band, 5 brake harder than −1 m/s² during the lane change
    for the old lane's leader. No passing car does (0 of 48).
  - **When the change could start** (the traces' left-change gap checks, 10 s before each change):
    - For 6 of the 7, the environment's check kept the left change shut on all but at most one decision. The target
      lane's front car was too close on 51–96% of them; the rear car blocked the rest.
    - The 7th (held-out-4 row 56, agent_2) passed the gap check throughout, but another part of the environment's
      lane mask stayed shut.
    - Each change began within one decision of the mask first allowing it.
  - **So** the change can't start sooner. More room to the old lane's leader would mean hanging back, which is what
    makes these cars slow. This group is set by the environment's gap check and bound.

## Finding 3: Adams passing (11 failing rows)

- **11 of 51 rows complete no pass.** 5 of them had one lane change and 6 had none.
- Yet across both passing cases, 65 of the 91 rows that passed had no lane change.
- **How a pass counts** (`environments/highway_environment_v05.py`, which the LA environments inherit unchanged):
  - A controlled car counts a pass once its map y is more than 10 m beyond the slow leader's (the road runs toward
    −y), while the leader is still on the road.
  - No lane change is needed: a car in another lane that drives past counts. That is why most passes have none.
- **The slow leader** starts near the end of the route (edge sb4, or late on sb3) at 10 m/s, and leaves the road
  about 18–28 s in.
- **Reachability** (`experiments/v16_trace_checks.py`; a bound, not a simulation). The bound puts each car at the
  26.8 m/s cap from t=0 and the leader at 10 m/s:
  - in **6 of the 11** failing rows, no controlled car can get 10 m past the leader before it leaves;
  - all 40 passing rows are reachable by this bound.
  - **Correction (after held-out-5):** this bound took each car's first record, at 0.2 s, as its start at 0 s, which
    flattered the cars by about 0.3 s. The exact check (`experiments/v16_adams_reach.py`) gives the same 6 of 11 here.
- **The other 5 rows:**
  - **Study rows 167 and 335:** one car follows the leader for about 16 s. The environment's own lane-change check
    refuses a left change the whole time: left-lane traffic is closing from behind, and the gap it needs grows as the
    car slows (row 167: 47 m needed at 6 s, 82 m at 16 s).
  - **Held-out-4 row 27:** a car changes lanes and draws level with the leader, but is not 10 m past when the
    leader leaves.
  - **Held-out-4 row 167 and study row 419:** no car ever gets behind the leader. They drive at up to the cap but
    start too far back (the bound is optimistic: they start at 22–23 m/s).
- **So:** a driver change could recover at most about 3 of the 11, probably fewer. The rest are set by where the
  scenario puts the leader. Counting a pass only where one was reachable would be a gate change, your decision.

## Finding 4: comfort spikes and the short ramp (about 10 rows)

- **Jerk:** 6 rows fail on a raw requested jerk above 5 m/s³ (cruise 2, v05 passing 2, ramp 120 m 1, I-110 1). The
  route check's peak jerk fails on the same kinds of rows.
- **The 4 rows that fail on jerk alone** (cruise and passing; traces and expert records):
  - **Held-out-4 row 169 and study row 142:** a native car in the left lane, about 19 m ahead at the same 12 m/s,
    starts moving into our lane. The environment's following bound needs 1.5 v + 2.5 m (20.5 m) and clamps the car
    to −4.5 m/s² for one decision (45 m/s³, requested and realized). Before that the car had no leader in its own
    lane.
  - **Study rows 211 and 324:** behind a braking leader, the environment's ceiling falls 2–3 m/s² in one decision
    (211, its following bound: −1.49 to −4.40 m/s²; 324: −0.85 to −3.05). v11's request may change only 0.3 m/s²
    per decision, so it then follows the ceiling (27.8 and 9.9 m/s³). Row 211 also fails on avoidable braking.
  - So 2 come from native cars moving into our lane. A driver could try braking sooner behind a braking leader for
    the other 2 (untested).
- **Cruise:** 2 rows fail on avoidable braking.
- **Ramp 120 m:** on 2 rows the merging car stops for more than 1 s (where on the ramp is not checked). Study row
  228, with the new free-road stop, is one of the failing ramp rows.

## What a model adds

- **Logistic regression** (failing merging cars, 5-fold cross-validated AUC):
  - the road alone: 0.744;
  - pre-merge features: 0.768;
  - both: 0.827.
- **Strongest single features** (failing vs passing medians):
  - speed at entry: 9.4 vs 12.2 m/s;
  - mean speed before entry: 6.4 vs 11.9 m/s;
  - speed at the window start: 4.2 vs 9.4 m/s;
  - hold time: 7.9 s vs 0.
- **Tree:** its riskiest leaf is an entry at 7.95–10 m/s before 22.7 s (20 of 31 fail).
- Both say that slow entries after a wait fail. Finding 1's band measure says why.

## Ranked targets

1. **Pasadena yield waits:** up to 26 rows (to 94.1%). Most come from the gate's plan taking the car queued behind
   us as the gap's rear (18–20 rows; a gate or environment change, your decision). A driver change can't stop that
   plan from asking a waiting car to move.
2. **I-110 neighbour braking:** attribution, or a larger rear gap at the lane change; up to 6 rows. Plus 7 slow
   cars: 5 brake for the old lane's slow leader, which the environment's hard bound enforces during the change. The
   environment's lane mask holds every one of the 7 changes shut until it begins.
3. **Adams passing:** 11 rows. 6 are out of reach for any driver; at most about 3 could be recovered by driving.
4. **Jerk spikes and the short ramp's stops:** about 10 rows. Of the 4 that fail on jerk alone, 2 are native cars
   moving into our lane; braking sooner behind a braking leader might recover the other 2.
