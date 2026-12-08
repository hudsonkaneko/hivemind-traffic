# The ramp car that stopped at the end of the ramp: driver v16-ramp (v01)

December 7, 2026. Branch `2026-12-03-isaac-live-test` (the same commits are pushed as `2026-12-03-la-live-loop`).
Everything here is a SUMO run (kinematic, not physics) on the LA model's Adams on-ramp: the live scene with 24 cars
ours, and the merge drive's staged scenes. Development runs outside the study ledger: no benchmark row, no
held-out row, nothing trained, no gate, grade or environment rule changed. The physics scene is unchanged.

## What the user asked

> also fix the ramp car after u make the videos

`live-traffic-level-v01.md` had named it as the next thing to fix: at 1,500 cars, on 2 of 16 seeds a ramp car of
ours lost its gap, braked to a stop at the end of the ramp and waited there (18 s on seed 44) while main-road cars
of ours braked at 4.5 m/s² for it.

## In short

- **The cause was a bookkeeping rule in v15-ramp, not the ramp car's own driving.** v15-ramp marks a main-road
  car of ours as "giving way to a ramp car" so that no second ramp car asks it again. It marked every car of ours
  behind that ramp car's gap, also cars four seconds back that did not need to slow at all. Beside a line of our
  main-road cars, the next ramp car then found nobody willing to give it any room, lost gap after gap, and
  stopped.
- **Driver `rule:hivemind-v16-ramp` marks only the gap's own rear car, and a car further back only while it is
  asked to slow.** One setting (`yield_rear_only`); nothing else differs from v15-ramp. It is now the live SUMO
  scene's merge driver.
- **Checked once on 16 seeds no setting was chosen on (57 to 72), 1,500 cars, against v15-ramp:** no ramp pass
  under 11 mph (5 before), 4 under 20 mph (14 before), slowest pass 19 mph (5 before), our hard-braking steps 148
  (172 before), no collision, no car stopped. Not all better: our steps at 3 m/s² or more rose from 1,011 to
  1,185.
- **Neither driver stopped a car on those 16 seeds**, so the stop itself is shown fixed only on the seeds it was
  found on (41 to 56: 141 stopped steps to 0, our hard-braking steps 251 to 157).
- **At 2,000 cars it is mixed.** On the unused seeds it is better (hard braking 109 to 60, passes under 20 mph 36
  to 26). On seeds 41 to 56 one run has a main-road car of ours letting four ramp cars in one after another and
  creeping for 20 s (seed 47).
- **Two other changes were built, tried on the same seeds and left off** (section 4): an eased approach to the
  line, and a looser room rule in a kept gap's last seconds. The first ended the seed-44 stop too, but our hard
  braking rose with it.

## 1. What happened (v15-ramp, 1,500 cars, seed 44, 131.8 to 168 s)

Decision logs: `outputs/live-loop/merge-why/why1500-s44`, `dbg1500-s44` (every plan with the stream, the gaps, the
kept gap and the give-way marks).

1. A ramp car of ours (agent_9) is on the ramp beside a line of main-road cars of ours. It keeps the gap between
   two of them (A6 in front, A10 behind). The ramp car ahead of it merges in front of A4, the car ahead of A6.
2. A4 gives way to that first ramp car. A6 slows behind A4, so the kept gap opens later and later.
3. At 136.8 s, 106 m from the conflict point at 35 mph, no speed profile of the line plan reaches the gap's
   window (7.3 to 8.7 s away): the constant-jerk profile may not brake into the line, the run-up only speeds up.
   The plan jumps two gaps back, 12.3 s away, arriving at 16 mph.
4. At 137.0 s A10 is marked "giving way to" the first ramp car. A10 is 4 s behind that car's gap and does not
   slow for it. Marked, it gives agent_9 none of its 2 s, and the gap behind A6 closes.
5. The gap changes six times in 7 s as each is lost in turn. 24 m out there is none; the driver's fallback holds
   the car short of the conflict point: 4.5 m/s² to a stop, then 18 s of waiting, since stopped it fits only
   behind the next main-road car each time. The ramp car behind it stops too.

Step 4 is the fault. `yield_one` (v15-ramp) was built so that one main-road car does not let two ramp cars in;
its mark was set for every car of ours named in the plan's `behind` list, which is every car behind the gap.

## 2. What was changed

`traffic/ramp_driver.py`:

- RAMP's `yield_rear_only` (off for every driver before v16-ramp). In `_yield_term`, a car of ours is marked as
  giving way to a ramp car only when it is the rear car of that ramp car's gap, or the term asks it to slow.
- `RAMP_V16 = dict(RAMP_V15, yield_rear_only=True)`, `RampMergeV16`, id `rule:hivemind-v16-ramp`, registered in
  `experiments/hivemind_pool.py`.
- `traffic/live_loop.ZIPPER_DRIVER` and `traffic/merge_drive.ZIPPER_DRIVER` are v16-ramp. The live app's SUMO
  scene and the merge drive's 'live' background use it. The physics scene keeps v09-ramp.

## 3. What it measured

`experiments/live_merge_check.py run`, 24 cars ours, 180 s a seed. Hard braking is 4.5 m/s² or more. "Crawl" is
steps one of our cars spends under 4.5 mph: on the main road's last 110 m before the merge, or on the ramp past
its first 60 m (counted from the cars' log; cars put back at the top of the ramp start at a standstill, section 5).

### 3.1 The check: seeds 57 to 72, no setting chosen on them, 1,500 cars (run once)

`outputs/live-loop/ramp-ease/c15-s*`, `c16-s*`.

| | v15-ramp | v16-ramp |
|---|---|---|
| Ramp passes | 194 | 205 |
| Passes under 11 mph | 5 | **0** |
| Passes under 20 mph | 14 | **4** |
| Slowest pass | 4.6 mph | **18.9 mph** |
| Hard-braking steps, ours | 172 | 148 |
| Steps at 3 m/s² or more, ours | 1,011 | 1,185 |
| Hard-braking steps, SUMO's cars | 516 | 537 |
| Collisions | 0 | 0 |
| Steps stopped on a free road, ours | 0 | 0 |
| Crawl steps, main road / ramp | 0 / 0 | 0 / 0 |
| Seeds with the joined lane under 30 mph | 0 | 0 |
| Joined lane, last 160 m, mean of seeds | 49.7 mph | 49.5 mph |
| Delay of every car through the merge area | 1,370 s | 1,343 s |
| Ramp car through the area, mean (90th) | 22.1 (25.0) s | 21.7 (24.6) s |
| Queue starts | 2 | 0 |

- The slow passes go: seed 68 had five passes under 20 mph (slowest 5 mph) with v15-ramp and none with v16-ramp.
- Hard braking falls by 14%, less than on the seeds the change was found on (37%).
- Firm braking short of hard (3 m/s² or more) rises by 17%. On the seeds below it fell. Cause not traced.
- No car of either driver stopped here, so this set does not test the stop itself.

### 3.2 The seeds the change was worked out on (41 to 56), 1,500 cars

`outputs/live-loop/traffic-level/t1500-s*` (v15-ramp), `outputs/live-loop/ramp-ease/` (the rest).

| | v15 | eased approach | **rear only (v16)** | both | rear + last seconds | all three |
|---|---|---|---|---|---|---|
| Runs | `t1500` | `ease` | `rear` | `both` | `rearc` | `bothc` |
| Passes under 11 mph | 9 | 12 | **1** | 1 | 0 | 0 |
| Passes under 20 mph | 27 | 27 | **8** | 6 | 7 | 4 |
| Slowest pass, mph | 0.0 | 1.1 | **7.5** | 0.0 | 12.3 | 13.4 |
| Hard-braking steps, ours | 251 | 306 | **157** | 280 | 174 | 270 |
| Steps at 3 m/s² or more, ours | 1,534 | 1,573 | **1,213** | 1,532 | 1,264 | 1,635 |
| Hard-braking steps, SUMO's cars | 682 | 730 | **604** | 675 | 608 | 642 |
| Steps stopped on a free road, ours | 141 | 0 | **0** | 48 | 0 | 0 |
| Seeds with the joined lane under 30 mph | 2 | 2 | **1** | 0 | 0 | 0 |
| Collisions | 0 | 0 | 0 | 0 | 0 | 0 |

For v15-ramp against v16-ramp also: crawl steps on the main road 541 to 45 and on the ramp 443 to 0; delay
through the merge area 2,194 to 1,857 s; queue starts 3 and 3. Seed 44 alone: slowest pass 0 to 23 mph, hard
braking 72 to 14 steps.

### 3.3 At 2,000 cars (the level before December 7; the app's slider still reaches it)

| | v15, seeds 41-56 | v16, seeds 41-56 | v15, seeds 57-72 | v16, seeds 57-72 |
|---|---|---|---|---|
| Runs | `traffic-level/t2000` | `ramp-ease/h16` | `ramp-ease/k15` | `ramp-ease/k16` |
| Ramp passes | 173 | 194 | 182 | 185 |
| Passes under 11 mph | 20 | 15 | 14 | 6 |
| Passes under 20 mph | 60 | 55 | 36 | 26 |
| Hard-braking steps, ours | 77 | 83 | 109 | 60 |
| Steps at 3 m/s² or more, ours | 988 | 1,047 | 875 | 966 |
| Hard-braking steps, SUMO's cars | 1,296 | 1,149 | 1,098 | 1,155 |
| Steps stopped on a free road, ours | 0 | 75 | 46 | 0 |
| Crawl steps, main road (seeds) | 624 (5) | 2,656 (3) | 410 (1) | 0 |
| Seeds with the joined lane under 30 mph | 9 | 10 | 3 | 3 |
| Collisions | 0 | 0 | 0 | 0 |

- Seeds 57 to 72 at 2,000 cars were run after the 41-56 result was seen, to learn whether it repeats. Nothing
  was chosen from them.
- **Seed 47 with v16-ramp, 104 to 134 s** holds 2,027 of the 2,656 crawl steps. A main-road car of ours within
  25 m of the end of its lane, at 5 mph, lets four ramp cars of ours in one after another and creeps at 1 mph
  for 20 s, with our cars queued behind it. Each ramp car reads that car's arrival off its speed, and the slower it goes the
  more room the next one finds. v15-ramp has the same kind of crawl on 5 of those seeds and on seed 66, shorter
  each time. Whether v16-ramp makes it more likely is not settled by one run in 32.

### 3.4 Staged scenes (the merge drive, driver alone, one ramp car of ours)

`outputs/merge-drive/v16-grid`: 48 of 48 scenes merged, and every scene's summary is identical to v15-ramp's
(`v15-grid`). Expected: with no main-road car of ours nobody is marked.

The scene's default was run once more on seeds 57 and 68 after the switch (`ramp-ease/final-s*`) to check it
drives as the `c16` runs did.

## 4. Built, tried and left off

Both are RAMP settings, `None` for every driver including v16-ramp.

- **`ease_m_s2` (an eased approach).** The line plan also tries braking at 1.0 or 2.0 m/s² to a steady speed,
  held to the line, with the speed solved so that the car arrives as its gap opens (`ease_to_line`). It gives
  step 3 of section 1 a plan and ends the seed-44 stop by itself (slowest pass 26 mph). Over the 16 seeds our
  hard braking rose: 251 to 306 alone, 157 to 280 on top of the marking change. A ramp car that arrives at a
  steady lower speed asks more of the cars behind it. With both on, one ramp car stopped for 5.6 s (seed 42).
- **`commit_closing_m_s2` (a kept gap's last seconds).** Within 4 s of its arrival a kept gap counts the room its
  rear car needs to slow at 3.0 m/s² instead of 1.5. It ends the seed-42 stop above. That stop came with the
  eased approach; with the marking change alone no car stopped, and this added 17 hard-braking steps.

## 5. What is not solved

- **Our hard braking at 1,500 cars is still above the 2,000-car level's** (148 against 60 on seeds 57 to 72).
  The main road runs at 50 to 60 mph beside a 45 mph ramp.
- **Firm braking rose on the unused seeds** (3.1). Not traced.
- **At 2,000 cars a main-road car of ours can let several ramp cars in, one after another** (3.3). The live
  scene starts at 1,500 cars.
- **Cars put back at the top of the ramp start at a standstill** on 3 of seeds 41 to 56 (seed 42: 5, seed 48: 2,
  seed 50: 2 of 217 entries). That is the put-back code in `traffic/live_loop.py`, not the merge driver. Found
  while counting slow cars; not changed.
- **No ramp car stopped on the unused seeds under either driver**, so the stop is shown fixed on seeds 41 to 56
  only.
- Seeds 57 to 72 are now used at both levels. The next change needs seeds 73 on.

## Files

- `traffic/ramp_driver.py`: `yield_rear_only`, `RAMP_V16`, `RampMergeV16`; `ease_m_s2`, `ease_to_line`,
  `commit_closing_m_s2` (off).
- `experiments/hivemind_pool.py`: the driver's id. `traffic/live_loop.py`, `traffic/merge_drive.py`: the live
  zipper driver.
- `tests/test_ramp_driver.py`: the mark, v16-ramp's settings, `ease_to_line`, the eased approach;
  `tests/test_live_merge.py`, `tests/test_merge_drive.py`: the live driver's name.
- Runs (untracked): `outputs/live-loop/ramp-ease/` (`ease`, `rear`, `both`, `rearc`, `bothc` on seeds 41 to 56;
  `c15`, `c16` on 57 to 72; `h16` at 2,000 cars on 41 to 56; `k15`, `k16` at 2,000 on 57 to 72; `final`);
  `outputs/live-loop/merge-why/why1500-s44`, `dbg1500-s*`, `dbgboth-s42`; `outputs/merge-drive/v16-grid`. Ten
  batches of 16 live runs, about five minutes each.
