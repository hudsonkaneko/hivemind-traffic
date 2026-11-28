# Plan v16 Phase 0: offline checks

**Asked:** "Yes, run Phase 0" (decision v16-1), November 28, 2026.

**What this is:** offline readings of saved SUMO records (expert v3, v15 Phase 2 run 3, the 70
development rows) and of the code and road files. Nothing was simulated in SUMO or Isaac Sim, and
nothing was charged. Every result is post hoc. None of it is physics.

| Check | Script | Evidence |
|---|---|---|
| 0a, the I-110 merge case | `experiments/v16_phase0_i110.py` | `i110.json.gz` |
| 0b, gap-opening | `experiments/v16_phase0_gaps.py` | `gaps.json.gz`, `gaps.summary.json` |
| 0c, movement checks as gates | `experiments/v16_phase0_movement.py` | `movement.json.gz`, `movement.summary.json` |
| 0d, an acceleration lane | read from the networks, the builders and the 3D model | this report |

## 0a: the I-110 merge case

**The road:** the ramp yields into an added lane (lane 0) that runs 368.2 m and ends at n4. The car
must move one lane left (lane 1) before then. The added lane's legal speed is 18.0 m/s.

**The check:** lane 1's traffic is rebuilt from the records. Our cars come from their own records.
SUMO's cars come from their departures, SUMO's lane-change log and every reading of them by our
cars. Then each ramp car is driven again, open loop, by v3's own pieces with a different target.

**Parity:** v3's lane-change test, recomputed against the rebuilt lane 1, gives the verdict v3
logged at all 1,784 decisions of the 7 ramp cars.

**Why v3 merges late and slowly:**
- Lane 1 carries a platoon of 3–5 cars, 2.6–4.0 s apart, passing n4 at 21–38 s.
- v3 runs alongside it at 10–14 m/s, 3–7 m/s slower. No gap passes its test: the lead ramp car of
  each row found a passing gap at only 2–8 decisions.
- So it reaches the lane end, stops or crawls, and merges at 2–4 m/s. Row 14 is the exception: a
  15.5 s hole in the platoon, merged at 26.5 s at 10.3 m/s.
- Row 0 has three of our ramp cars. Our second car took the slot behind main_3, which trapped the
  first (agent_6) until 43.2 s.
- On the gates, v3 passes 3 of these 5 rows (28, 42, 56). On movement, all 7 of its I-110 cars
  fail a check (0c).

**Would v11's scripted approach help? No.** Waiting 0.8 m/s under the lane-1 car keeps the car
alongside the platoon. It reaches the lane end and stops (lowest speed 0) on every row. Only row
0's third car (agent_2), which had a free lane, merges sooner: 21.7 s against v3's 32.0 s.

**What does help, in the replay: waiting well below the platoon.** At a steady 10 m/s, with the
merge-speed gate, the platoon passes and the car slips in behind it:

| Row | Steady 10 m/s: merge (speed) | v3 recorded: merge (speed) |
|---|---|---|
| 0 (agent_6) | 31.1 s (13.9 m/s) | 43.2 s (3.3 m/s) |
| 14 | 30.6 s (14.4 m/s) | 26.5 s (10.3 m/s) |
| 28 | 27.7 s (14.6 m/s) | 40.5 s (3.2 m/s) |
| 42 | 28.7 s (12.9 m/s) | 35.5 s (4.2 m/s) |
| 56 | 28.5 s (14.6 m/s) | 38.3 s (2.2 m/s) |

- No M1, M2 or M4 flag on any of them. Row 0's queue: agent_0 at 34.3 s and agent_2 at 37.3 s
  (v3: 29.3 s and 32.0 s), also with no flags.
- **Row 28's merge is close to the limit.** The follower's projected braking over the change is
  2.99 m/s², against the gate's 3.0.
- **Best fixed speed per row** (with the gate):
  - row 14: 14 m/s, merging at 20.7 s;
  - row 42: 18 m/s, at 16.1 s (it gets ahead of the platoon);
  - rows 28 and 56: 11 m/s, at 25.8 s and 27.7 s.
- **Pessimistic case** (SUMO's ramp car behind ours still changes lanes where it did):
  - row 28: 10 m/s merges at 40.2 s (11.3 m/s), and the best fixed speed, 8 m/s, at 32.1 s;
  - row 56: 10 m/s merges at 32.0 s (12.2 m/s), and the best, 9 m/s, at 30.6 s.
- Without the gate, the slow plans merge 3–17 s sooner, but slower.

**Caveats:**
- Open loop: lane 1's cars don't answer a car merging ahead of them.
- The gate's target is a proxy.
- The ramp cars behind ours are left out (bounded by the pessimistic case).
- Our own mainline cars are in the platoon on rows 14, 28, 42 and 56 (all of it on row 56).
  Gap-opening (0b) might help there too. That is not tested.

## 0b: gap-opening

**The check:** one of our mainline cars eases off gently from the ramp car's first decision. It
brakes at 1.0 m/s², half of M1's 2.0, by a speed cut dv, then holds the lower speed.
- **The gap test:** the smallest dv (0.1 m/s steps) for which some gap passes v3's own gap test.
  That test asks that the car behind would brake at most 2.0 m/s². The stream is the one the v15
  stream-gap tool rebuilt, and the stored gaps are reproduced to within 0.13 m.
- **The ramp car's approach:**
  - gentle: braking at most 1.9 m/s², under M1;
  - best case: the stream-gap tool's 4.5 m/s². This one breaks M1 itself.
- **The cars behind:** they follow by IDM with their own SUMO parameters. Each one's desired speed
  is set so that it would hold its recorded speed if nothing changed. Our cars are modelled the same
  way, although v3 drives them. The cost is how far each car ends up behind its own no-change run,
  20 s after the merge.

**Rows 8 and 9 don't need it.** Their streams already have gaps that pass. The time is lost in the
ramp queue:
- **Row 8:** the lead ramp car (agent_6) has passing gaps at 7.54 s (by 0.02 m/s with the gentle
  approach) and 11.71 s (by 1.3 m/s), but v3 crossed at 19.9 s. agent_0 and agent_2 queue behind
  it.
- **Row 9:** agent_0's and agent_2's first gaps pass at 7.61 s and 9.73 s. Their ramp leader
  agent_6, a blocked car, crossed at 25.1 s, and they crossed at 28.3 s and 31.3 s.

**Row 22: it helps.** No gap passes before the stream's end at 16.65 s, and v3 crossed at 16.7 s.
Two of the stream's cars are ours. Gentle approach:

| Our car eases off | By | Ramp car crosses | Line speed | Lowest speed on the way | Cost (time behind) |
|---|---|---|---|---|---|
| agent_5 | 3.1 m/s | 8.22 s, **8.5 s sooner** | 16.7 m/s | 8.3 m/s | agent_5 2.9 s, agent_1 (ours) 2.5 s, main_2 (SUMO) 1.5 s |
| agent_1 | 3.5 m/s | 10.63 s, 6.1 s sooner | 13.9 m/s | 4.8 m/s | agent_1 3.3 s, main_2 2.2 s |

- No car in the stream brakes harder than 1.0 m/s² (the eased-off car's own braking; the cars
  behind it 0.2–0.5 m/s²), and none is flagged by M1, M2 or M4.
- Most of the cost comes after the merge, behind a car that is still speeding up from the line.
- With the best-case approach the cuts are 2.8 and 3.0 m/s.

**Row 37: the short ramp decides it, not the stream.** The car starts 49.8 m from the line at 13.2
m/s, so it has to stop unless the first gap opens:
- **The first gap can't be opened in time.** It is in front of agent_5, which passes at 5.3 s at
  26.8 m/s. No cut at 1.0 m/s² opens it in time.
- **Later gaps can be opened, but the car still stops.**
  - agent_4 easing off by 5.3 m/s lets the ramp car cross at 12.23 s, 5.3 s sooner. It still stops
    for 3.0 s and crosses at 3.3 m/s, and agent_4 and agent_7 lose 7.2 and 6.8 s.
  - agent_7 easing off by 5.0 m/s gains 2.8 s and costs it 7.5 s.
- **Not worth it.**

**Caveats:**
- SUMO's cars ahead don't react.
- The stream is at constant speed.
- The follower model is a proxy.
- The ramp car's approach is an upper bound: curves before the line are ignored, and the curve cap
  at the line is kept.
- The gap test applies at the crossing only, as v3's does.

## 0c: movement checks as gates

**The check:** M1–M4 scored for expert v3's 46 merging cars on 40 rows:
- **The 31 yield-line cars:** scored by `traffic/v15_movement.py` unchanged.
- **The 15 lane-change merges:** scored by the same checks on the same samples.

| Situation | Cars | Failing M1, M2 or M4 |
|---|---|---|
| Blocked | 5 | 5 |
| Clear | 7 | 0 |
| I-110 | 7 | 7 |
| Lane change | 15 | 4 (rows 4, 20, 34, 48; rows 20 and 34 merge at about 56 s at 5–8 m/s) |
| Stream | 12 | 11 |

**As gates:**
- If M1, M2 and M4 were gates for the ramp cars, v3 would pass **48 of 70**, against 62 now.
- The 14 rows that would newly fail are 4, 10, 11, 20, 23, 25, 28, 34, 39, 42, 48, 53, 56 and 67.

**Where the road forces it:**
- **M2 is forced only on the five short-ramp stream rows** (37, 38, 39, 53, 67), by 7.0–9.9 s. v3
  exceeds that by 8.4–9.5 s.
- **M1 is not forced by the stop line anywhere.** A steady stop from the first decision needs
  0.23–1.76 m/s² (curves before the line ignored).
- **The proposed exemptions:**
  - M2's limit becomes the forced time plus 1 s;
  - M4 counts only reversals that end with no close leader. This cuts M4's 18 flagged cars to 10.
- **With the exemptions, v3 would pass 49 of 70.** They recover only row 25.

**Mainline cars:**
- M1 flags 5 of 249 mainline cars (rows 9, 36, 64, 65), and M2 flags 2 (rows 9, 64).
- All of them are v3 braking for a "projected" ramp leader. If such cars were gated, a projected
  leader should count as a leader.

**Reading:** the checks are not met where the road allows them to be. The failures are v3's driving
(the I-110 stops, the stream crawls, the blocked queues), not the road. They are targets for expert
v5, not yet gates.

## 0d: what an acceleration lane would take

**Where:** each LA network has one ramp, northbound Pasadena and southbound Adams
(`scripts/build_la_10_110_corridors.py`). Today SUMO joins it to the right lane at a yield line.

**How long:**

| Source | Length |
|---|---|
| Round 18's invented lane (`outputs/highway-flow-rl/v12/la-corridors-01`) | 250 m nominal; compiled 244.3 m northbound and 244.2 m southbound (3.66 m wide, a lane drop at n3, no yield) |
| What plan v12 says 60 mph needs | 266 m |
| v15's ramp cases | 794.6, 834.9 and 915.0 m |
| I-110's ending lane | 368.2 m |

- **Room in SUMO:** from the yield line to the network's end is 381.9 m northbound and 466.5 m
  southbound.
- **Room on the 3D road:** to the next roadway is 364.0 m northbound and 427.4 m southbound. This
  is the side reading, not re-measured. With the builder's 80 m tail, that leaves about 284 m and
  347 m.
- **So 250 m (or 266 m) fits both ramps; 368 m fits only southbound.**

**What changes:**
- **SUMO:**
  - **The builder:** `scripts/build_la_10_110_corridors_exact.py`, with the network checksums pinned
    in `traffic/highway_flow_rl_v12_contract.py`.
  - **No yield entry:** the ramp link becomes a plain merge, so there is no yield entry
    (`traffic/highway_merge_context.py`) and v3 takes its lane-change path, where v15's merge-speed
    rule applies.
  - **New case ids:** the cases need new ids and layouts.
- **The 3D model** (`highway_usd/la_10_110/la_10_110_flat.usdc`, which physics drives on):
  - **The shoulder is too narrow.** Downstream of the merge, the right barrier's inner face is 4.23 m
    and the deck edge 4.83 m right of the right lane's centre (re-measured from the model on both
    ramps). A 3.66 m lane reaches 5.49 m: 1.26 m past the barrier and 0.66 m past the deck.
  - **The edits:** the deck, barrier, paint and bridge edges, and the lane graph. The model's
    checksums change.
  - **No generator:** the model's generator is not in the repository.

**What it would invalidate:**
- 30 of the 70 development rows (8–13, 22–27, 36–41, 50–55, 64–69), 20 of them merges;
- 18 of the 42 held-out rows for each of 3 drivers;
- the 10 physics-gap drives and Stage 5's 2;
- the v15 evidence sets `v15-expert-v4-replay`, `v15-stream-gaps` and `v15-first-decision-jerk`.

Nothing was changed.
