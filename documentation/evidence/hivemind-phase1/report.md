# Hive-mind MAPPO plan v01, Phase 1: the SUMO code checks

Label: uncharged one- and two-row SUMO code checks on development rows (v15-development rows 0, 22 and 28); plumbing checks, not benchmark results; nothing charged; libsumo, below-normal priority.

Each check runs one or two development rows with three drivers: expert v12, `rule:hivemind-v01-off` (calls off) and `rule:hivemind-v01` (calls on). The first two must give the trace the benchmark saved for that row (expert v11's, which is v12's on a merge row). The third is judged by what the cars did.

"Against v12" is the same row and seed under expert v12: seconds sooner (-) or later (+).

The merge gate passes a merging car when its speed matches the target in at least 90% of the samples around its merge and no neighbour brakes past 3 m/s² in any of them.

## Check 1

- **Code:** cad6013.
- **What was new:** the first version: the helper follows the asker's ghost by the following formula at a lane change too, with no floor, and does not withdraw.
- **Run:** rows 0; 1 worker(s); 68.3 s on the clock; 10,724 decisions; uncharged.

**row 0 (I-110 lane end, three ramp cars), seed 6952001**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: a different trace.
- Calls: 14 asked, 1 confirmed, 0 done, 13 declined, 0 ended by the helper, 1 timed out.
- Recorded gates: v12 fail (rolling_merge_quality); calls on fail (rolling_merge_quality). Safety events with calls on: none (v12: none).
- Merge gate, agent_0: speed match 0.925 under v12 and 0.82 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes yes and no.
- Merge gate, agent_2: speed match 0.752 under v12 and 0.565 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes no and no.
- Merge gate, agent_6: speed match 1.0 under v12 and 1.0 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes yes and yes.
- A background car braking past 3 m/s² behind one of ours: under v12, none. With calls on, none.
- First decision that differs from v12's run: agent_0 at 28.2 s, agent_2 at 26.2 s, agent_6 at 28.2 s.

| Car | Lane change or merge under v12 | With calls on | Against v12 | Lowest speed before the merge, v12 then calls on | Seconds below 5 m/s, v12 then calls on |
|---|---|---|---|---|---|
| agent_0 | merged 37.0 s | merged 40.2 s | +3.2 s | 8.1 then 3.99 m/s | 0.0 then 0.8 |
| agent_2 | merged 25.5 s | merged 25.5 s | +0.0 s | 8.1 then 8.1 m/s | 0.0 then 0.0 |
| agent_6 | merged 45.3 s | merged 50.0 s | +4.7 s | 2.28 then 1.36 m/s | 6.6 then 11.9 |

All 8 of our cars together made their last decisions +15.2 s against v12 (positive is later).

## Check 2

- **Code:** cad6013 plus the first two fixes, not yet committed (committed with the third in 1c60dd0).
- **What was new:** beside a lane change the helper matches the asker's speed and keeps the gap the lane-change check asks for; a floor 2 m/s under what it agreed to; it withdraws once the asker is no longer ahead.
- **Run:** rows 0; 1 worker(s); 66.6 s on the clock; 10,582 decisions; uncharged.

**row 0 (I-110 lane end, three ramp cars), seed 6952001**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: a different trace.
- Calls: 13 asked, 2 confirmed, 0 done, 11 declined, 2 ended by the helper, 0 timed out.
- Recorded gates: v12 fail (rolling_merge_quality); calls on fail (rolling_merge_quality). Safety events with calls on: none (v12: none).
- Merge gate, agent_0: speed match 0.925 under v12 and 1.0 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes yes and yes.
- Merge gate, agent_2: speed match 0.752 under v12 and 0.466 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes no and no.
- Merge gate, agent_6: speed match 1.0 under v12 and 1.0 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes yes and yes.
- A background car braking past 3 m/s² behind one of ours: under v12, none. With calls on, none.
- First decision that differs from v12's run: agent_0 at 28.2 s, agent_2 at 25.7 s, agent_6 at 28.2 s.

| Car | Lane change or merge under v12 | With calls on | Against v12 | Lowest speed before the merge, v12 then calls on | Seconds below 5 m/s, v12 then calls on |
|---|---|---|---|---|---|
| agent_0 | merged 37.0 s | merged 44.8 s | +7.8 s | 8.1 then 3.53 m/s | 0.0 then 5.5 |
| agent_2 | merged 25.5 s | merged 25.5 s | +0.0 s | 8.1 then 8.1 m/s | 0.0 then 0.0 |
| agent_6 | merged 45.3 s | merged 35.8 s | -9.5 s | 2.28 then 7.9 m/s | 6.6 then 0.0 |

All 8 of our cars together made their last decisions +1.0 s against v12 (positive is later).

## Check 3

- **Code:** 1c60dd0.
- **What was new:** a car does not help while its own merge is being graded; a late confirm does not bring a withdrawn helper back; rows 28 and 22, where a mainline car of ours is the natural helper.
- **Run:** rows 28, 22; 2 worker(s); 60.2 s on the clock; 15,848 decisions; uncharged.

**row 28 (I-110 lane end, one ramp car), seed 6952003**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: a different trace.
- Calls: 1 asked, 1 confirmed, 0 done, 0 declined, 1 ended by the helper, 0 timed out.
- Recorded gates: v12 pass; calls on fail (rolling_merge_quality). Safety events with calls on: cut_ins 1 (v12: cut_ins 1).
- Merge gate, agent_0: speed match 1.0 under v12 and 0.988 with calls on; share of samples with calm neighbours 1.0 and 0.994; passes yes and no.
- A background car braking past 3 m/s² behind one of ours: under v12, ramp_1 behind agent_0 at 5.2 s (4.5 m/s²). With calls on, ramp_1 behind agent_0 at 5.2 s (4.5 m/s²).
- First decision that differs from v12's run: agent_0 at 5.2 s, agent_4 at 4.8 s, agent_7 at 6.2 s.

| Car | Lane change or merge under v12 | With calls on | Against v12 | Lowest speed before the merge, v12 then calls on | Seconds below 5 m/s, v12 then calls on |
|---|---|---|---|---|---|
| agent_0 | merged 40.5 s | merged 10.5 s | -30.0 s | 2.28 then 9.89 m/s | 8.4 then 0.0 |

All 8 of our cars together made their last decisions -17.2 s against v12 (positive is later).

**row 22 (Pasadena yield ramp), seed 6952002**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: a different trace.
- Calls: 1 asked, 1 confirmed, 0 done, 0 declined, 0 ended by the helper, 1 timed out.
- Recorded gates: v12 fail (rolling_merge_quality); calls on pass. Safety events with calls on: none (v12: none).
- Merge gate, agent_0: speed match 0.85 under v12 and 0.975 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes no and yes.
- A background car braking past 3 m/s² behind one of ours: under v12, none. With calls on, none.
- First decision that differs from v12's run: agent_0 at 11.7 s, agent_1 at 2.4 s.

| Car | Lane change or merge under v12 | With calls on | Against v12 | Lowest speed before the merge, v12 then calls on | Seconds below 5 m/s, v12 then calls on |
|---|---|---|---|---|---|
| agent_0 | merged 18.5 s | merged 21.2 s | +2.7 s | 4.51 then 3.98 m/s | 10.5 then 14.7 |

All 8 of our cars together made their last decisions +6.9 s against v12 (positive is later).

## Check 4

- **Code:** ab1068c.
- **What was new:** calls at a yield line switched off; cars beside a lane change placed by the lane map, not by headings.
- **Run:** rows 28, 22; 2 worker(s); 41.3 s on the clock; 16,013 decisions; uncharged.

**row 28 (I-110 lane end, one ramp car), seed 6952003**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: a different trace.
- Calls: 2 asked, 2 confirmed, 0 done, 0 declined, 1 ended by the helper, 1 timed out.
- Recorded gates: v12 pass; calls on pass. Safety events with calls on: cut_ins 1 (v12: cut_ins 1).
- Merge gate, agent_0: speed match 1.0 under v12 and 1.0 with calls on; share of samples with calm neighbours 1.0 and 1.0; passes yes and yes.
- A background car braking past 3 m/s² behind one of ours: under v12, ramp_1 behind agent_0 at 5.2 s (4.5 m/s²). With calls on, ramp_1 behind agent_0 at 5.2 s (4.5 m/s²).
- First decision that differs from v12's run: agent_0 at 16.4 s, agent_7 at 4.8 s.

| Car | Lane change or merge under v12 | With calls on | Against v12 | Lowest speed before the merge, v12 then calls on | Seconds below 5 m/s, v12 then calls on |
|---|---|---|---|---|---|
| agent_0 | merged 40.5 s | merged 40.0 s | -0.5 s | 2.28 then 1.21 m/s | 8.4 then 8.9 |

All 8 of our cars together made their last decisions +6.2 s against v12 (positive is later).

**row 22 (Pasadena yield ramp), seed 6952002**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: the same trace as v12 (no call changed anything).
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out.
- Recorded gates: v12 fail (rolling_merge_quality); calls on fail (rolling_merge_quality). Safety events with calls on: none (v12: none).

## Check 5

- **Code:** c30cfa6.
- **What was new:** the asker names the first car behind the gap, not the cheapest offer; rows 28 and 0.
- **Run:** rows 28, 0; 2 worker(s); 76.9 s on the clock; 19,877 decisions; uncharged.

**row 28 (I-110 lane end, one ramp car), seed 6952003**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: a different trace.
- Calls: 1 asked, 1 confirmed, 1 done, 0 declined, 0 ended by the helper, 0 timed out.
- Recorded gates: v12 pass; calls on fail (rolling_merge_quality). Safety events with calls on: cut_ins 1 (v12: cut_ins 1).
- Merge gate, agent_0: speed match 1.0 under v12 and 0.988 with calls on; share of samples with calm neighbours 1.0 and 0.994; passes yes and no.
- A background car braking past 3 m/s² behind one of ours: under v12, ramp_1 behind agent_0 at 5.2 s (4.5 m/s²). With calls on, ramp_1 behind agent_0 at 5.2 s (4.5 m/s²).
- First decision that differs from v12's run: agent_0 at 5.2 s, agent_4 at 4.8 s, agent_7 at 6.2 s.

| Car | Lane change or merge under v12 | With calls on | Against v12 | Lowest speed before the merge, v12 then calls on | Seconds below 5 m/s, v12 then calls on |
|---|---|---|---|---|---|
| agent_0 | merged 40.5 s | merged 10.5 s | -30.0 s | 2.28 then 9.89 m/s | 8.4 then 0.0 |

All 8 of our cars together made their last decisions -17.2 s against v12 (positive is later).

**row 0 (I-110 lane end, three ramp cars), seed 6952001**

- Same trace as the saved run: expert v12 yes, calls off yes. Calls on: the same trace as v12 (no call changed anything).
- Calls: 10 asked, 0 confirmed, 0 done, 10 declined, 0 ended by the helper, 0 timed out.
- Recorded gates: v12 fail (rolling_merge_quality); calls on fail (rolling_merge_quality). Safety events with calls on: none (v12: none).

## Notes

- The five checks ran 24 episodes and took 313.3 s on the clock in all. None was charged to the study time, and none used a held-out row.
- Check 2 ran on code that was committed only together with the next fix. Every other check ran on the commit named.
- **Why the merge gate fails on row 28 with calls on (checks 3 and 5).** One background car, `ramp_1`, is directly behind the ramp car on the ramp. It brakes at 4.5 m/s² for one decision at 5.2 s, as the ramp car slows. The same brake, at the same moment and of the same size, is in expert v12's run of that row, where the environment counts it as the row's one cut-in, as it does here. The ramp car's speed is the same in both runs up to 5.0 s. The helper had started easing off 0.4 s before the brake (4.8 s), in the next lane. Under v12 the merge ends at 40.5 s, so the gate's samples start long after 5.2 s. With calls on it ends at 10.5 s, and the sample at 5.2 s is one of the 161: that one sample fails the gate.
- These are plumbing checks on three development rows. They show the code runs and what it did on those rows. They are not a result about the cooperative driver.
