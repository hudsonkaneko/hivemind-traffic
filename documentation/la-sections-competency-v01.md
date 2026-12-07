# Competency rows on four parts of the LA model (steps ls-01 to ls-03)

December 6, 2026, branch `2026-12-03-isaac-live-test`. **SUMO only; nothing here is physics.**

The user: "remember the tests we used to run to prove competency? use the new model for a bunch of those tests are
various parts of the highway model not just one section".

## What ran

- **The tests:** the hive-mind track's merge rows (4, 8, 12 and 16 of 16 cars ours on a yield ramp; the end goal's
  marks M4 to M6) and the benchmark's dense following case (8 of 16), graded exactly as the hive-mind benchmark grades
  them (`experiments/hivemind_benchmark.py`; the table uses option 1, the grading held-out-7 was reported with).
- **Where:** new row set `la-sections-01` (`traffic/la_sections.py`). It covers every merge of the LA model with the
  environment's corridor shape:
  - Adams (CA-110 SB) and Pasadena (CA-110 NB), the benchmark's own corridors;
  - the centre (I-10 WB, off the SE loop, down through the stacked decks);
  - the NW-loop exit (I-10 EB).
- **Seeds:** 8 seeds no driver had run, 7,407,001 to 7,407,008.
- **Rows that cannot be built:**
  - **NW-loop merges, at any seed.** The traffic generator cannot start a car on its 37 m ramp lane: it needs the first ramp car's front at least 10 m in plus its stopping room, and at most 9.5 m is left.
  - **One NW-loop following row (seed 7,407,007).** The generator cannot fit its 16 cars on the 150 m road before the merge.
  - **What is left:** 127 rows. Adams, Pasadena and the centre have 40 each (32 merge, 8 following); the NW loop has 7 following rows.
- **Drivers:**

  | Driver | What it is |
  |---|---|
  | `rule:hivemind-v09-ramp` | The live scene's driver |
  | `rule:hivemind-v05` | The cooperative driver the old tests were run with |
  | `rule:expert-v12` | The project's best driver without messages |
  | `rule:hivemind-v10-ramp` and `rule:hivemind-v11-ramp` | Two fixes of v09, made after step ls-01 (see below) |

- **Cost:** ledger phase `hivemind-15`, own allowance 750 s, 577.5 s used:

  | Step | What ran | Charged |
  |---|---|---|
  | ls-01 | v09, v05 and v12 | 328.8 s (failed batch, recovered from disk; canary and parity matched) |
  | ls-02 | v10 | 121.7 s |
  | ls-03 | v11 | 127.0 s |

  Uncharged plumbing and code checks took about 80 s of SUMO. Re-runs with positions recorded for stills reproduced the saved traces exactly.
- **Development rows from ls-02 on.** After ls-01 these rows are development rows for the ramp driver, because v10 and v11 were shaped on what ls-01 showed.

## Results (option 1; rows passed)

| Section | Test | v11 | v10 | v09 (live) | v05 | v12 |
|---|---|---|---|---|---|---|
| Adams | merge | 4/32 | 4/32 | 4/32 | 31/32 | 31/32 |
| Pasadena | merge | 5/32 | 5/32 | 3/32 | 26/32 | 26/32 |
| Centre | merge | 3/32 | 3/32 | 3/32 | 29/32 | 31/32 |
| All four | following | 31/31 | 31/31 | 31/31 | 31/31 | 31/31 |
| **All** | **merge** | **12/96** | **12/96** | **10/96** | **86/96** | **88/96** |

| Driver | Collisions | Emergency braking | Cut-ins | Stops | Free-road stops | Override episodes | Mean merge done |
|---|---|---|---|---|---|---|---|
| v11 | 0 | 2 | 11 | 21 | 18 | 104 | 16.2 s |
| v10 | 1 | 5 | 11 | 18 | 15 | 103 | 15.9 s |
| v09 (live) | 1 | 4 | 16 | 36 | 28 | 177 | 17.3 s |
| v05 | 0 | 0 | 1 | 1 | 1 | 0 | 18.4 s |
| v12 | 0 | 0 | 0 | 0 | 0 | 0 | 19.9 s |

- **The old competency drivers hold up on the new parts of the model.**
  - Merge rows: v05 passes 90% (86 of 96) and v12 92% (88 of 96), with no collision.
  - On the centre corridor, which no benchmark had used: v05 29 of 32, v12 31 of 32.
  - Every following row passes for every driver.
- **The live scene's driver does not pass the merge test.**
  - v09 passes 10 of 96 merge rows.
  - It has one collision (Adams, 16 of 16, seed 7,407,005). There a ramp car and a main-road car, both ours, enter the merge junction side by side at about 5 m/s. This was checked on a top-down still of the recorded positions.

## Why the ramp driver fails, and what was fixed

The gate fails a merging car when its speed stays more than 2 m/s from the road's speed reference after the merge, or when a neighbour brakes harder than 3 m/s². Of v09's 159 failing merging cars:
- 147 match the reference less than 80% of the time;
- 33 make a neighbour brake harder than 3 m/s².

Two faults were found in the traces and fixed:

1. **Braking held up by the smoothing rule.** `_smooth` slows a rise in the command to 0.05 m/s² a decision. That rule was meant for PhysX cars cruising. It also slowed a rise out of braking:
   - **The example:** a ramp car came out of a one-step hold at −2.6 m/s² and kept braking for 4.5 s with nothing ahead, from 13.8 down to 5.5 m/s (row 9).
   - **How common:** 769 car runs, 10,815 decisions.
   - **The fix (v10):** only a rise above zero is slowed.
2. **A hold that cannot work.** A ramp car with no gap is held short of the conflict point, even when it is already too close and too fast to stop. In row 9 that was 7 m at 13.5 m/s, about 13 m/s² needed. It brakes and enters anyway, slower, in front of the main-road car.
   - **The fix (v10):** such a car goes through at speed instead.
   - **v10 measured too strictly.** It judged the stop to the hold mark, 2 m short of the point. A 5.2 m/s car that could have stopped then went on and was hit (row 103, centre).
   - **v11 corrects it:** the need is measured to the point itself, and only from 8 m/s.

**With both fixes (v11):**
- no collision;
- half of v09's stops and overrides;
- 11 cut-ins against 16.
- The gate count barely moves: 12 of 96.

**What is left is a difference in design, not a bug.**
- **How the gate grades.** Its speed reference starts when the ramp car enters the yield zone and rises at a steady rate.
- **What v05 and v12 do.** They wait at the line, crawling at about 1 m/s for up to 12 s. The reference restarts there and they follow it up.
- **What the ramp driver does.** It was built for the live scene's "no car stopping" goal. It slows inside the zone to fit its planned gap, then accelerates at no more than 1.5 m/s². That cap is the PhysX car's drive limit, so the car stays about 3 m/s under the reference.

Passing this gate would mean either:
- waiting at the line, as v05 does, which the live scene was built to avoid; or
- doing all the gap-fitting slow-down before the yield zone and arriving at road speed. That is a rework of the ramp plan, not a setting.

## Not done

- **v10 and v11 are not in the live scene.** It still runs v09.
- **Neither fix has been checked in the live SUMO runs or with physics.** The smoothing rule exists because of physics flags, and v10 changes it below zero only.
- **No gate, environment rule or held-out row of another set was changed or run.**

## Files

- **Rows:** `traffic/la_sections.py`.
- **Drivers:** `traffic/ramp_driver.py` (`RAMP_V10`, `RAMP_V11`, `RampMergeV10`, `RampMergeV11`); `experiments/hivemind_pool.py`.
- **Steps:** `experiments/hivemind_benchmark.py` (phase `hivemind-15`, prefix `ls`); `configs/evaluation/slim/hivemind-ls-0{1,2,3}.json`.
- **Evidence:** `documentation/evidence/hivemind-benchmark/ls-0{1,2,3}/`.

## Later on December 6: v11 in the live scene, and work toward 98%

The user: "Check v11 live first", then "also lets up the competency to 98%".

### v11-ramp in the live scene (SUMO, batch v11a, against v09's batch fh)

The same 32 runs as fh: 4 corridors, 8 seeds each, 300 s, whole-model SUMO background. Same code apart from the driver.

| Corridor | Driver | Collisions | Ramp trips stopped | Stopped, free road | Stops over 10 s | Longest stop | Emergency braking (SUMO) | Least side clearance |
|---|---|---|---|---|---|---|---|---|
| Adams | v09 | 0 | 43 of 142 | 1,284 | 8 | 28.5 s | 10 | 0.89 m |
| Adams | v11 | 0 | 49 of 135 | 1,245 | 7 | 21.4 s | 11 | 0.86 m |
| Centre | v09 | 0 | 28 of 140 | 653 | 2 | 15.6 s | 6 | 0.86 m |
| Centre | v11 | 0 | 33 of 142 | 802 | 11 | 17.6 s | 9 | 0.86 m |
| NW loop | v09 | 0 | 87 of 137 | 1,537 | 22 | 40.9 s | 10 | 0.28 m |
| NW loop | v11 | 0 | 60 of 175 | 647 | 0 | 9.1 s | 11 | 0.38 m |
| Pasadena | v09 | 0 | 37 of 130 | 915 | 2 | 12.3 s | 2 | 0.68 m |
| Pasadena | v11 | 0 | 30 of 131 | 284 | 1 | 11.0 s | 2 | 1.02 m |

- **Better on the NW loop and Pasadena:** a third to a half of v09's free-road stopping, and no NW stop over 10 s against 22.
- **Worse on the centre:** 802 against 653 free-road stopped decisions, 11 stops over 10 s against 2.
- **Adams about the same.**
- **Emergency braking by SUMO cars:** 33 against 28 over the 32 runs.

### v11-ramp with physics (24 PhysX cars, C3, rounded road, seed 1, 300 s)

| Corridor | v09 (fix5) flagged | v11 flagged | Collisions | Stalled decisions (v09 / v11) |
|---|---|---|---|---|
| Adams | 269 of 71,706 (0.38%) | 272 of 71,722 (0.38%) | 0 / 0 | 0 / 0 |
| Centre | 111 of 71,704 (0.15%) | 168 of 71,718 (0.23%) | 0 / 0 | 0 / 0 |
| NW loop | 1,390 of 66,767 (2.08%) | 2,076 of 63,387 (3.28%) | 0 / 0 | 30 / 33 |
| Pasadena | 187 of 71,700 (0.26%) | 745 of 71,718 (1.04%) | 0 / 0 | 0 / 120 |

- **The Pasadena excess is one event.** At 133 s agent_3 braked hard to a stop on the ramp's upgrade (pitch -0.052, about 3 degrees). It then asked for 0.3 m/s^2 for 20 s with its wheels not turning (the physics controller did not realise the request), and the cars behind it queued.
  - 572 of the run's 745 flags fall between 130 and 160 s.
  - All 120 stalled decisions fall in that window.
- **A single-seed physics run takes a different path after any driver change** (see the December 5 notes), so this does not show the event is v11's own.

**Not adopted:** the live scene stays on v09. Physics is the same on Adams and worse on the other three (most on Pasadena and the NW loop), and SUMO is worse on the centre.

### Toward 98%: what fails, and drivers v12-ramp and v13-ramp (development only)

**What the gate grades.** The gate grades a merging car's speed against a reference.
- The reference starts at the car's speed when it enters the yield zone (for most ramp cars, at their spawn).
- It rises to the environment's road target at up to 1.5 m/s^2 (or the drive limit), or falls with it at up to 2 m/s^2.
- It restarts from the car's speed when the car crosses the stop line.
- A car more than 2 m/s under the reference misses a sample.
- Because the car's own top acceleration is also 1.5 m/s^2, a car that falls 2 m/s behind never catches up.

**Where v11-ramp's 121 failing ramp cars missed** (ls-03):
- 9,582 samples after the stop line, slow;
- 1,247 before it, slow;
- 320 before it, fast;
- the median shortfall was 5 m/s.

What made them fall behind:
- the slot plan slowing the car after the line, to fit behind a slow car;
- the cruise smoothing (0.5 m/s^3) slowing the pull-away from the line, against the reference's 2.5 m/s^3;
- braking for the environment's merge target, lower than the car's speed, right after the merge.

Separately, main-road cars of ours failed the comfort and raw-jerk checks (peak exactly 10 m/s^3, over the 5 m/s^3 limit), from the urgent-braking rule's 1 m/s^2 per decision.

**v12-ramp** (`RAMP_V12`) changes four things:
1. **All slowing before the stop line** (`choose_line`, `past_line`), then full acceleration after it.
2. **No smoothing under 15 m/s.**
3. **Urgent braking builds at 0.49 m/s^2 per decision.**
4. **Keeps its own speed target for 10 s after the merge.**
   - Before the line, a plan must also stay within 1.5 m/s of the environment's live reference over the last 9 s before arrival (`keeps_up`). Plans that can't are still used when nothing else fits.

**v13-ramp** drives to the environment's own gap target before the line (no slot plan, no wait), then acts as v12-ramp.

**Development checks** (uncharged; not ledger steps). Rows of la-sections-01, which are development rows since ls-01:

| Check | Driver | Merge rows passed |
|---|---|---|
| r12f, seeds 1-4 (48 rows) | v12-ramp | 23 of 48 |
| same rows, from ls-01 | expert v12 | 40 of 48 |
| same rows, from ls-01 | v05 | 39 of 48 |
| same rows, from ls-03 | v11-ramp | 2 of 48 |
| r13a, 8 hard rows | v13-ramp | 2 of 8 |

- **Cost:** 86 rows, 260 s of pool clock time (1,163 worker seconds), uncharged. That is more than the 172.5 s left in phase hivemind-15; it is not in the ledger.
- **v12-ramp:** no collision in these checks. Its remaining failures are mostly speed match at 0.80-0.89 against the 0.9 bar, plus a neighbour braking at -4.5 m/s^2 in two rows.
- **v13-ramp:** its ramp cars match the reference (0.92-1.0). But the environment's gap target takes gaps that make a neighbour brake at -4.5 m/s^2 (rows 48, 64, 88), and stops and jerk failures return. (Corrected later on December 6: that neighbour is our own agent_3 in all three rows, braking on the ramp driver's `side` term, not a SUMO car. Read from r13a's expert.jsonl at the times the gate saw the braking.)

**The conflict, plainly.** Before the stop line the gate grades a ramp car against the environment's own choice of gap.
- A car that waits for a safer gap (expert v12, v05) falls behind the rising reference.
- A car that takes the environment's gap (v13-ramp) makes its neighbours brake hard (in r13a, our own main-road car).
- A car that plans its own gap (v12-ramp) is graded against a gap it didn't choose.

**Not done:**
- v12-ramp and v13-ramp have run no live or physics check, and no full 96-row or fresh-seed run.
- 98% is not reached by any driver. The best is expert v12 at 88 of 96 (92%).

## Later on December 6: expert v12 with our main-road cars opening the environment's gap (not adopted)

The user chose "Build on expert v12": fix its 8 failing rows by having our main-road cars open the gap the environment picks, where the first ramp car waits at the line for them.

**What v12 does in those rows** (step ls-01, option 1). On row 64, agent_8 holds 1.32 m/s about 8 m before its line from 10 s to 15 s. v12's gap test is waiting for agent_7 and agent_6 (both ours). Meanwhile the environment's road target is 15.1 m/s and the gate's band runs 7-15 m/s, so every sample there is missed (0.873 of the window). Rows 56, 58, 59, 66 and 67 look the same (0.83-0.89). Rows 26 and 106 fail on neighbour braking instead (-3.0 and -3.58).

**The driver** `rule:expert-v12-envgap` (traffic/envgap_driver.py) is expert v12 except at a yield line:
1. **The ramp car goes when only our cars hold it.** This applies when v12's test waits only for cars of ours and the band's low edge is at least 1 m/s above the car's speed. The car commits only if its check passes:
   - the nearest car it waited for can be the environment's following gap plus 2 m behind it, braking steadily at no more than 1.9 m/s² (2.5 once it has gone, then 3.0 before giving up);
   - it stays that gap behind every car that will be ahead of it, while it climbs with the band after the line;
   - its own motion follows the environment's plan;
   - the plan crosses the line within 5 s.
2. **The cars it counts on yield.** Each brakes at 1.2 times the steady braking it needs, and none speeds up.

No message is modelled: the driver reads the simulator's state, as v12 does.

**Development checks** (uncharged, not ledger steps). Thirteen runs, 418.4 s on the busiest worker (about 9 minutes of pool clock), 29,397 simulated seconds. Phase hivemind-15 still has 172.5 s; none of this is charged to it.

| Check | What changed | Result |
|---|---|---|
| eg1-eg7 | v12's 8 failing rows; going early (9.6 s out), then a 5 s window, braking limits, front checks | 0-2 of 8 |
| eg7p | eg7 on the 40 seed 1-4 merge rows v12 passes | 37 of 40 (loses 27, 104, 107) |
| eg8 | entry limit 1.9 m/s² (the losses had needed 2.1-2.2, the gains 1.5-1.8), all 48 seed 1-4 merge rows | **42 of 48** (v12: 40); gains 64 and 106, loses none |
| eg9 | eg8 with an 8 s window | 27 of 48, one collision (row 107) |
| eg10 | eg8, and a going car retries at 3.0 m/s² before giving up | 42 of 48, the same rows |
| eg11 | eg10, checking only the nearest yielder | 40 of 48 |
| eg10rest | eg10 on the other 79 rows (seeds 5-8, and the following rows) | merge rows **37 of 48** (v12: 48 of 48); following rows 31 of 31; **collisions in row 71** |

**Altogether, eg10 scores 79 of 96 merge rows against expert v12's 88.** It is worse, and it can collide. It is not adopted, and nothing else uses it.

**Why it fails.** The check assumes each car it counts on will be where the check put it. Too often it isn't:
- the yielder is also yielding to another ramp car, or is released and speeds back up;
- the ramp car's own speed target differs from the environment's plan;
- a car further back joins the waiting list.

Then the go is dropped. On eg8's 48 rows, 7 of 12 goes were dropped. A dropped go far from the line brakes the car at up to -4.5 m/s².

Two traces show where that ends:
- **Row 107 (eg9).** agent_0 went 8 s out. Its go was dropped at 3.1 s, 48 m from the line at 14.5 m/s, and v12's stop-line term braked it at -4.5. v12 later committed it, and agent_5 hit it in the junction at 12.6 s. agent_5 had been released from yielding to other ramp cars and was accelerating to 21 m/s; it never had agent_0 among its projected leaders.
- **Row 71 (eg10rest).** agent_11 went 29 m out with agent_15 yielding. A second later the check failed even at 3.0 m/s², 20 m from the line at 9.3 m/s, and the two met in the junction at 5.7 s. Two more junction collisions followed in the same episode.

**What it shows.** Going into the environment's gap is only safe if the car behind is bound to make room and the ramp car is bound to the timing it promised. A per-decision re-check with free release on both sides isn't enough. That is a coupled plan between the two cars: the cooperative planner track's subject, or the hive-mind's bond (hivemind_driver `_bond`). It isn't a rule bolted onto v12.

**Still not reached:** 98%. The best remains expert v12 at 88 of 96 (92%). Two of v12's eight failures (56, 58) also wait for a human car, which no change to our cars can remove.

Files: traffic/envgap_driver.py, tests/test_envgap_driver.py, the id in experiments/hivemind_pool.py, and runs in outputs/hivemind-mappo/code-check-ls/eg1 to eg11, eg7p and eg10rest (untracked).

## Later on December 6: research-based changes toward 98% (none adopted)

The user: "keep making changed that you think are best accordinng to real research and papers that document rl learning until you get to that 98%".

**What the research suggested.**
- Merge-zone coordination: each merging car gets a crossing time and keeps it (Rios-Torres and Malikopoulos, [IEEE T-ITS 2017](https://ieeexplore.ieee.org/document/7534837)).
- The virtual vehicle: the car that lets a merging car in follows a "ghost" of it (traffic/hivemind_ghost.py).
- A safety supervisor and action masking around a learned policy (Chen et al., [arXiv 2105.05701](https://arxiv.org/abs/2105.05701)).
- Residual learning on top of a working controller (Silver et al., [arXiv 1812.06298](https://arxiv.org/abs/1812.06298); Johannink et al., [arXiv 1812.03201](https://arxiv.org/abs/1812.03201)).

**Development checks** (uncharged, not ledger steps): nine runs, 210.2 s on the busiest worker, 12,015 simulated seconds. Phase hivemind-15 still has 172.5 s; none of this is charged to it.

| Check | Driver | Rows | Result |
|---|---|---|---|
| sl1-sl3 | `rule:expert-v12-slot` (a reserved, binding merge slot) | v12's 8 failing rows | 0 of 8; sl1 collided in row 59 |
| sl3all | the same | 48 seed 1-4 merge rows | **26 of 48** (v12: 40), collisions in 6 rows |
| rp1 | `rule:expert-v12-refprobe` (probe: the ramp car drives the middle of the gate's band) | 6 of the failing rows | 0 of 6, but rows 56 and 64 pass the speed match |
| rpall | the probe | 48 seed 1-4 merge rows | **23 of 48**, collisions in 11 rows, emergency braking in 2 more |
| bd1-bd3 | `rule:expert-v12-band` (the probe, plus our car behind the planned gap following the merging car's ghost) | v12's 8 failing rows | 0 of 8, collisions in rows 26 and 106 |

**What the checks found.**
- **Row 59's collision (sl1).** v8's decide holds a committed car with a rear car named at no less than its own speed. So the reserved ramp car kept 9.3 m/s instead of slowing to the 5.0 m/s its reservation was checked on. It reached the junction ahead of agent_3, a car it had planned to follow, and they collided at 17.5 s. Fixed in sl2 (the car drives its checked motion); the later runs had no collision on these 8 rows, but the rows still failed.
- **No driver has ever passed rows 56, 58 or 59.** Across every la-sections-01 run on disk (benchmark steps ls-01 to ls-03 and every development run, 21 or more runs of each of those rows), the union of passes is 93 of 96 merge rows (oracle98.py in the session scratchpad). Even picking the best driver row by row gives 97%, short of 98%.
- **Driving the gate's band can pass the speed match where nothing else did.** In the probe's run, rows 56 and 64 failed only on headway: our car behind the merging car (agent_0) kept 1.19 s and 1.29 s, and the gate needs 1.5 s.
- **But the band is not safe to drive as a rule.** Over 48 rows the probe collides in 11. The environment's gap plan assumes every car keeps its present speed, so the band it sets can lead into a gap that closes. That is why v12 departs from it.
- **Making the car behind open room moves the failure.** That car is often itself a recent merger, still inside its own graded window. Braking it for the next car's ghost pushes it out of its own band (bd1-bd3).
- **A learned residual is not likely to close the gap.** The hive-mind track's MAPPO (2,592 episodes, three seeds) changed no decision. The causes it found are credit spread across several choices and observations that don't predict which change pays (documentation/hivemind-mappo-analysis-v01.md on branch 2026-11-29-hivemind-mappo). A residual on continuous acceleration has the same credit problem in a harder form. No training was run.

**Where 98% stands.** It is not reached. The best driver is still expert v12 at 88 of 96 (92%). Under the grading the project fixed ("keep grading the approach", 2026-12-01), the gate grades a ramp car against the environment's gap plan, and in several rows that plan is unsafe to drive. Getting past about 93-97% needs one of these decisions, which are the user's:
1. **Change how the approach is graded** (a gate change), for example grading against the gap the car's own safety check accepts.
2. **Fund a learned search** with a large SUMO budget (a residual policy over v12 with a safety supervisor, trained on fresh seeds and never on these rows), knowing the MAPPO result above.
3. **Keep expert v12** at 88 of 96 as the competency result.

Files: traffic/slot_driver.py, traffic/reference_probe.py, traffic/band_driver.py, tests/test_slot_band_drivers.py, the ids in experiments/hivemind_pool.py, and runs in outputs/hivemind-mappo/code-check-ls/sl1-sl3, sl3all, rp1, rpall, bd1-bd3 (untracked).

## December 6, evening: the learned go decision (option 2, two rounds, not better than v12)

The user chose option 2 above ("option 2", after asking the difference between the approaches; quoted cost: about 40
minutes of the full machine per training round, several rounds). Ledger phase hivemind-16, cap 7,200 s. SUMO only.

**What was built.** One decision is learned on top of expert v12: whether a ramp car at a yield line goes now
(commits and drives the middle of the gate's band) or leaves the decision to v12.

- A safety supervisor allows a go only if no later car would need more than 2.5 m/s² (ours) or 0.5 m/s² (a SUMO
  car) and the road ahead is clear, within 60 m and 8 s of the line. A go is dropped if those needs pass 3.0 / 1.5
  m/s² while the car can still stop (Chen et al., arXiv 2105.05701).
- Two small networks score a decision from 33 features: the chance a go ends well, and the chance v12's choice does.
  The car goes only when the first is more than 0.05 above the second, so it falls back to v12 when unsure (the
  idea of Laroche et al., ICML 2019, safe improvement over a baseline).
- A decision is labelled by its own car's outcome and the cars behind it, not the episode's (the MAPPO track's
  credit-assignment finding).
- Training rows are new: `la-sections-train-01`, 576 merge rows on 48 new seeds. `la-sections-01` is only scored.
  The confirmation set (`la-sections-confirm-01`, 8 new seeds) was not run.

Files: traffic/learned_go_driver.py, experiments/learned_go_train.py, traffic/models/learned_go_r1.json and
learned_go_r2.json, tests/test_learned_go.py.

**Steps.**

| Step | What ran | Rows | Charged |
|---|---|---|---|
| lg-01 | random exploration of the go decision | 576 training rows | 518.1 s |
| lg-02 | round 1 scored | la-sections-01 (batch failed on row 126, recovered from disk; canary and parity matched) | 121.8 s |
| lg-03 | round 1 driving the training rows (data from its own decisions) | 576 training rows | 497.9 s |
| lg-04 | round 2 scored | la-sections-01 without row 126 | 119.6 s |

1,257.4 of 7,200 s used. Row 126 (a following row) cannot be placed by any driver; ls-01 failed on it the same way.

**Result on la-sections-01** (127 rows; v12 from ls-01 on the same rows and seeds).

| Driver | Option 1 | Approved rule | v15 rules | Merge rows (option 1) | Rows gained / lost (option 1) | Collisions | Merges finished |
|---|---|---|---|---|---|---|---|
| expert v12 | 119 | 113 | 102 | 88 of 96 | | 0 | |
| learned go, round 1 | 118 | 114 | 105 | 87 of 96 | 56, 64 / 16, 24, 63 | 0 | 100.7 s sooner in all |
| learned go, round 2 | 119 | 113 | 104 | 88 of 96 | 64 / 63 | 0 | 140.9 s sooner in all |

- Round 2 ties v12 on the gates and moves better: over the 41 rows it drives differently, 193 merging cars finish
  their merges 140.9 s sooner in all and spend 151.9 s less below 5 m/s before merging. Each scored run had 2
  cut-ins (v12: none).
- Round 1 passed row 56, which no driver had passed before. Round 2 did not.
- On the training rows the exploring driver collided in 7 of 576 rows and round 1 in 2 of 576. The supervisor does
  not remove every collision.
- The go network does not predict a go's outcome better than the base rate on seeds it has not seen (log loss 0.415
  against 0.367 in round 1, 0.416 against 0.406 in round 2). The v12 network does (0.186 against 0.309 to 0.344).
  So the policy mostly learned when v12's own choice goes badly, not which goes are good.

**Where 98% stands.** Not reached: 88 of 96 (92%), the same as expert v12. A third round was not run: two rounds
moved the count by one row in either direction, and the go network has no signal on new seeds. Round 2 is not adopted
as the competency driver; its only gain is movement, and it has not been run on the confirmation set.
