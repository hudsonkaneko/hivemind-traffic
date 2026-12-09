# Slowdowns at the merge: causes, what the papers say, and the fixes tried

December 8, 2026. Live SUMO scene (kinematic; nothing here is physics), Adams on-ramp of the LA model, 1,500
cars, 24 of them ours. Development runs outside the study ledger. No benchmark row, held-out row, gate, grade,
environment rule or training is touched, and no 3D model.

## What the user asked

"keep working until there aren't any more slowdowns boht statistically and visually on the merge ramps. make
sure to analyze the causes for those reasons then look at research papers for both human drivers and autonomous
vehicles then find a solution and iterate through it without moving to the next step until the previous is
validated and confirmedf to have improved results" (December 8).

## 1. How a slowdown is measured

`experiments/live_slowdowns.py`, from the trace every check run saves (all cars, every 0.1 s).

- **Merge area:** a ramp car from 180 m before the conflict point (the top of the ramp), a main-road car that
  starts in the lane the ramp joins from 300 m before it, both to 250 m after it. The first 30 s of a run are
  left out.
- **A pass** is one car's trip through that area. Its **slowdown** is the most speed the car gave up from the
  fastest it had been earlier in the pass. A car that never gives up speed scores 0 whatever its speed.
- Counted per set of runs: passes that lost 5, 10 and 20 mph or more; passes that went under 30 mph anywhere;
  passes with braking of 3 m/s² or more and of 4.5 m/s² or more.
- **Where a slowdown started** (`--roots`): from each pass that lost 10 mph or more the car ahead is followed,
  car by car, to the one that slowed first, and its reason is read from the driver's own log
  (`live_merge_check.py run --why`): the term that set its braking.

## 2. Where things stood (baseline)

Driver v16-ramp with the put-back wait (`documentation/ramp-put-back-v01.md`), seeds 73 to 88
(`outputs/live-loop/put-back/cwait-s*`).

| | Passes | Lost 5 mph+ | Lost 10 mph+ | Lost 20 mph+ | Under 30 mph | Braking 3 m/s²+ | Braking 4.5 m/s²+ | Median lost, mph |
|---|---|---|---|---|---|---|---|---|
| Ramp cars (ours) | 98 | 57 | 30 | 9 | 22 | 21 | 9 | 6.6 |
| Main-road cars, ours | 264 | 168 | 124 | 37 | 18 | 35 | 16 | 8.3 |
| Main-road cars, SUMO | 279 | 162 | 102 | 40 | 34 | 49 | 18 | 7.1 |
| All | 641 | 387 | 256 | 86 | 74 | 105 | 43 | 7.3 |

So 40% of all passes lost 10 mph or more, on every one of the 16 seeds.

**The speed along the road** (seeds 57 to 72, v16-ramp, median of all steps in each 50 m): main-road cars of
ours run 58 mph from 250 m before the conflict point, 52 mph at 100 m, 44 mph at the point, and are back at
52 mph 200 m after it. SUMO's main-road cars go 53, 50, 44, 49. Ramp cars hold 42 to 45 mph down the ramp (its
limit is 45 mph; the main road's is 65) and reach 53 mph 200 m after the point.

## 3. Causes

### 3.1 Where the 256 slowdowns started

| Share | The car the slowing started with |
|---|---|
| 34.4% (88) | A ramp car of ours braking on the ramp for its gap (the plan's own term) |
| 17.2% (44) | A SUMO car with no slower car ahead of it in its lane (it slows for a ramp car at the zipper) |
| 13.7% (35) | A main-road car of ours giving way to a ramp car (`yield_ramp`) |
| 10.9% (28) | A car behind a slower SUMO car that had not itself slowed (a speed difference) |
| 9.8% (25) | A car behind a slower car of ours that had not itself slowed |
| 4.3% (11) | A ramp car of ours held by the environment's following bound |
| 3.5% (9) | A car behind a car of ours just off the ramp that had not slowed |
| 6.3% (16) | Other: a car of ours braked by the environment's ceiling (7), a main-road car of ours following or at its bound (8), one unexplained |

Only 67 of the 256 are the car that started it: 126 are one to five cars behind the start, and 63 are six or
more behind (a braking wave running back up the lane).

### 3.2 Why a merge costs speed here at all

- **The ramp car is 13 to 16 mph slower than the lane it joins, and there is no acceleration lane.** The ramp
  meets the right lane through a 43 m junction lane; the two paths cross 34 m before the shared lane starts.
- **A ramp car enters the ramp at the ramp's top speed, so on the ramp it can only slow to meet a gap.** It
  cannot make up time. Any gap that is not there when it would arrive costs it speed (the largest group above).
- **The lane has few gaps big enough.** The right lane carries 1,338 cars an hour past the point, the ramp 252.
  Headways are 2.3 s at the median; 21% are 3.3 s or more. A 42 mph car in front of a 55 mph car needs about
  2.3 s ahead of that car for it not to brake (SUMO's own following model: 2.5 m + 1.1 s x speed + a term for
  the speed difference, 52 m here), and 0.8 s behind the car in front: a hole of about 3.4 s.
- **One example** (seed 74, 138 to 143 s): a ramp car at 41 mph was 22 m nearer the point than a SUMO car at
  55 mph, in the middle of a 3.4 s hole. SUMO's zipper rule made that car follow it from about 100 m out: it
  braked at 2.2 m/s² to 37 mph, under the ramp car's own speed, and two cars of ours behind it went from 60 to
  45 mph. Had the ramp car been 1 s earlier in the same hole, the room was there.
- **Our own main-road car, giving way, is told to be at the ramp car's speed at the point**
  (`yield_match`, v15-ramp): that is a drop to about 42 mph by design.

## 4. What the papers say

Read on December 8 by a search helper; "how read" says how much of each source was actually read. Figures
marked "arithmetic" are worked out here from a paper's formula, not quoted from it.

### 4.1 Human drivers and road design

| Finding | Source | How read |
|---|---|---|
| Design target: a merging car within 5 mph of the freeway's running speed where the ramp joins | 2004 Green Book, quoted in Nebraska DOT report P582 | Review chapters in full |
| Each 1 mph of merge speed is worth about 0.32 mph of right-lane speed (uncongested field model, V85 right lane = 91.0 - 0.015 Q + 0.324 V85 merge, km/h) | Ahammed et al., quoted in the same report | Review chapters in full |
| Short lanes: half the ramp cars merged at least 3.5 mph faster than the car behind them; at a long lane 80% merged within 5 mph | Kou and Machemehl 1997, SWUTC/98/472840-00064-1 | Parts, from a scan |
| Through-lane drivers prefer moving over to slowing; the disturbance reaches 110 m before to 260 m after the gore | Kondyli and Elefteriadou, quoted in P582 and in van Beinum et al. 2018 | Quoted only |
| A follower's desired gap grows with the speed difference: s0 + vT + v dv / (2 sqrt(ab)) | Treiber, Hennecke and Helbing 2000 | Equation read |
| The plain following model over-brakes "in cut-in situations with ensuing small gaps"; the ACC model eases it towards the braking that just avoids the car ahead if both keep their accelerations | Kesting, Treiber and Helbing 2010, Phil. Trans. R. Soc. A 368, 4585-4605 (arXiv 0912.3613, equations 3 and 4) | Equations read |

Here the ramp car is 13 to 16 mph under the lane it joins, against the 5 mph design value, and the ramp has no
acceleration lane. By Ahammed's slope the ramp's 45 mph limit costs the right lane about 4 mph (arithmetic).
The limit is the network's; raising it is the user's decision and is not done here.

### 4.2 Automated cars

| Finding | Source | How read |
|---|---|---|
| With 10% of highway cars automated, a learned policy and a hand-written rule both hold cars back far before the merge "so that vehicles at the merge point do not slow down" | Yan, Kreidieh, Vinitsky, Bayen and Wu 2023, IEEE T-ASE | Ramp sections in full |
| At 10%, waves from the merge are nearly gone and throughput is +13%; the cars slow near the start of the road, like a ramp meter | Kreidieh, Wu and Bayen 2018, ITSC | Full text |
| One car in 21 or 22 on a ring road: hard braking 8.58 to 0.12 events per car-km | Stern et al. 2018, TR-C 89 | Full text |
| One main-lane car opens the gap 0.7 to 1.6 km before the merge for the ramp cars: delay 78.8 s to 10.7 s; other cars must be kept from moving into the gap | Zhu, Tasic and Qu 2022, arXiv 2202.09454 | Full text |
| A ramp car is released when a gap of 1.6 s or more is found upstream, then follows a virtual leader: delay -80.9% with every car equipped; with human followers the gaps "cannot be maintained" | Guo, Ma, Leslie and Huang 2020, IEEE T-ITS | Skimmed in full |
| Optimal coordination over a 200 to 300 m control zone pays only above 40 to 60% of cars equipped | Rios-Torres and Malikopoulos 2018; Valencia, Mahbub and Malikopoulos 2022; Le, Wang, Orosz and Malikopoulos 2023 | Full text; abstract and conclusion; skimmed |

The first three are single-lane roads: nobody can fill the gap from the next lane. Here cars can.

### 4.3 What follows for this scene

1. **A main-road car of ours opens the gap early and at speed**, not late and hard (Yan, Kreidieh, Zhu).
2. **The ramp car's arrival is timed to a gap** (Guo's release-to-gap; a ramp meter in effect).
3. **The gap is sized by the speed difference** (the following model's own term, and the environment's bound).
4. **Following a car that is speeding up, brake for what is needed** (Kesting's ACC model), since the merged
   car gains speed after the point.
5. **Do not expect control-zone optimisation to pay** at 24 of about 250 cars in the corridor.

Not found: a field figure for how much through-lane speed a merge costs in mph; any merge-speed study of the
Arroyo Seco ramps; NCHRP 730's observed merge speeds (the site refused the fetch).

## 5. Step 1, validated: driver v17-ramp and the timed entry

Five changes, each aimed at one cause found in section 3, each behind a setting that is off in the earlier
drivers (v16-ramp drives exactly as before: seed 73 reproduces step for step).

| Change (setting) | The cause it answers | Where it comes from |
|---|---|---|
| A main-road car of ours takes its place behind a ramp car from that car's plan, starting when the plan is made, at the least braking that gets it there (`yield_follow`, `yield_early`) | The base driver only saw the ramp car through a constant-speed projection 150 m from the shared lane, and then braked late and hard | Cooperative merging with a virtual leader (4.2) |
| Its following term behind a car of ours is eased as the ACC model eases it (`follow_cah='ours'`) | IDM over-brakes for a gap that is short but opening, as behind a ramp car that is speeding up | Kesting, Treiber and Helbing 2010 (4.2) |
| A plan counts what it really asks of a car of ours behind its slot (`own_need`) | Plans looked cheap that needed the following bound's whole gap from our car | The environment's following bound |
| A line plan leaves the gap the following bound needs behind its front car (`front_bound_m_s=0`) | The plan left 0.8 s behind the front car; the environment's ceiling then braked the ramp car at 4.5 m/s² in the junction | The environment's following bound |
| Timed entry: a car of ours goes back on the ramp when its merge plan costs little, waiting up to 10 s (`rejoin_cost=0.3`, live scene only) | A ramp car that starts beside a platoon has no cheap gap to drive to | Ramp metering (4.1) |

### 5.1 On the seeds the settings were chosen on (73 to 88)

| | v16-ramp | v17-ramp + timed entry |
|---|---|---|
| Passes that lost 10 mph or more | 256 | 206 |
| Passes that lost 20 mph or more | 86 | 66 |
| Passes under 30 mph | 74 | 65 |
| Passes with braking of 3 m/s² or more | 105 | 56 |
| Passes with braking of 4.5 m/s² or more | 43 | 33 |
| Ramp passes with braking of 4.5 m/s² or more | 9 | 1 |
| Our steps at 4.5 m/s² | 145 | 29 |
| Collisions | 0 | 0 |

Variants tried on these seeds and not kept: the timed entry alone (limits 0.3, 0.6, 1.0: fewer slow passes but
146 firm-braking passes against 105, so not validated alone); following the plan without the timed entry (276
passes lost 10 mph or more); the front gap with a 1 m/s margin (ramp cars slowed more on the ramp: 14 ramp
passes lost 20 mph or more against 2); the plan's weight on our own car's braking at 1.0 (worse on every count).

### 5.2 Confirmation on seeds nothing was chosen on (89 to 104), run once

Paired: the same 16 seeds with v16-ramp and with the package (`outputs/live-loop/confirm1/base-s*`, `v17-s*`).
"Seeds better / worse" counts the seeds on which the package was lower or higher; p is a two-sided sign test.

| | v16-ramp | v17-ramp + timed entry | Seeds better / worse | p |
|---|---|---|---|---|
| Passes through the merge area | 669 | 670 | | |
| Lost 10 mph or more | 370 | 243 | 14 / 1 | 0.001 |
| Lost 20 mph or more | 173 | 104 | 12 / 3 | 0.035 |
| Under 30 mph | 164 | 107 | 9 / 4 | 0.27 |
| Braking of 3 m/s² or more | 178 | 73 | 16 / 0 | under 0.001 |
| Braking of 4.5 m/s² or more | 61 | 25 | 14 / 2 | 0.004 |
| Ramp passes with braking of 4.5 m/s² or more | 15 | 0 | 8 / 0 | 0.008 |
| SUMO's main-road cars that lost 10 mph or more | 158 | 101 | 15 / 0 | under 0.001 |
| Our steps at 4.5 m/s² | 263 | 28 | 12 / 3 | 0.035 |
| Mean speed through the area, mph | 44.4 | 46.1 | 11 / 5 | 0.21 |
| Collisions | 0 | 0 | | |

No measure is worse. The costs, which the slowdown counts do not show:

- **Our cars wait before going back on the ramp:** 1,102 s over the 16 runs, 5.2 s a put-back on average (off
  the road, as the put-back wait already works). Ramp passes are 116 against 129.
- **Seed 100 jams with either driver** (a stopped car of ours with a free road ahead for 3.6 s with v16-ramp
  and 10.5 s with the package; no other seed has one).

**Adopted for the live SUMO scene** (`traffic/live_loop.ZIPPER_DRIVER`, `SETTINGS['rejoin_cost']`); the scene's
defaults reproduce the confirmed runs exactly (seeds 89 and 96). Not tested on benchmark rows or in physics;
the physics scene keeps its driver and its put-backs.

### 5.3 What is left after step 1

36% of passes still lose 10 mph or more (243 of 670). Where they start, on the confirmation seeds:

| Share | The car the slowing started with |
|---|---|
| 45% (110) | A main-road car of ours giving way to a ramp car |
| 23% (57) | A ramp car of ours braking on the ramp for its gap |
| 10% (24) | A main-road car of ours braked by the environment's ceiling |
| 9% (21) | A SUMO car with no slower car ahead (it slows for a ramp car at the zipper) |
| 9% (22) | A car behind a slower car that had not itself slowed |
| 4% (9) | Other |

## 6. Step 2, validated: ramp cars start at the ramp's speed and wait longer for a cheap gap

**Cause.** After step 1 half the ramp cars still reached the merge point under 40 mph (60 of 116 on seeds 89
to 104; a quarter under 35 mph), on a ramp whose limit is 45 mph, into traffic at 50 to 58 mph. The cars behind
then drop to the ramp car's speed, and in a dense lane the drop runs back through 10 or more cars. Two things
in the put-back made ramp cars slow:

- A car could go back on the ramp at three quarters of the ramp's speed when the car before it was still
  near the top. 31 of 116 started under 40 mph, and 30 of those reached the merge point under 40 mph. The
  timed entry measured its cost at that start speed, so a slow start looked cheap (27 entries at a cost of
  0.3 or less started at 34 mph on the median).
- The timed entry let a car in after 10 s whatever its plan cost. Cars that had waited 5 s or more reached
  the point at 38 mph on the median.

**Change** (`traffic/live_loop.SETTINGS`, the driver is unchanged): `rejoin_ramp_share` 0.97, not 0.75; the
timed entry's limit rises 0.05 a second for up to 20 s, not 0.15 for up to 10 s.

**Design seeds 73 to 88** (against step 1): passes that lost 10 mph or more 206 to 172, under 30 mph 65 to 49,
ramp cars at the merge point under 40 mph 40 to 33, mean speed 48.5 to 49.3 mph. Not kept: full-speed starts
alone (201; ramp passes that lost 20 mph or more 2 to 11); 11 arrival speeds in a plan instead of 6 (218 with
the old patience, 168 with the new: no gain).

**Confirmation on seeds 105 to 120, run once**, paired with step 1 (`outputs/live-loop/confirm2/v17-s*`,
`s2-s*`):

| | Step 1 | Step 2 | Seeds better / worse | p |
|---|---|---|---|---|
| Passes through the merge area | 657 | 684 | | |
| Lost 10 mph or more | 179 | 116 | 15 / 1 | 0.001 |
| Lost 20 mph or more | 62 | 27 | 8 / 0 | 0.008 |
| Under 30 mph | 71 | 16 | 7 / 0 | 0.016 |
| Braking of 3 m/s² or more | 44 | 35 | 9 / 3 | 0.15 |
| Braking of 4.5 m/s² or more | 23 | 17 | 7 / 4 | 0.55 |
| Ramp cars at the merge point under 40 mph | 45 | 19 | 11 / 0 | 0.001 |
| Ramp cars' mean speed at the merge point, mph | 41.2 | 43.5 | 15 / 1 | 0.001 |
| Mean speed through the area, mph | 50.0 | 51.3 | 15 / 1 | 0.001 |
| Put-backs on the ramp | 224 | 221 | | |
| Collisions; stopped cars of ours | 0; 0 | 0; 0 | | |

No measure is worse beyond noise (ramp passes with braking of 4.5 m/s² or more: 0 and 2). **The cost:** a car
of ours waits 7.1 s on average before it goes back on the ramp, against 3.6 s (1,567 s against 815 s over the
16 runs); 14 of 221 entries waited the full 20 s. The cars wait off the road, so the picture shows fewer cars
at the top of the ramp, not a queue. On a real ramp this is a ramp meter's queue.

**Adopted** as the live SUMO scene's put-back settings.

### 6.1 What is left sits on the busy seeds

On the confirmation seeds, the cars arriving in the lane the ramp joins (counted 300 m before the merge point)
against the passes that lost 10 mph or more:

| Arrivals in the joined lane, cars an hour | Seeds | Passes that lost 10 mph or more, per seed | Mean wait at the ramp top |
|---|---|---|---|
| 1,160 to 1,280 | 12 | 0, 0, 0, 2, 2, 2, 3, 3, 4, 4, 5, 5 | 2 to 7 s |
| 1,440 to 1,590 | 4 | 12, 14, 27, 33 | 13 to 18 s |

The correlation over the 16 seeds is 0.85. The ramp adds about 250 cars an hour to that lane. With the
environment's 1.5 s following rule a lane of our cars at 50 mph carries about 1,950 cars an hour, so the four
busy seeds run the lane past the merge at 87 to 94% of that, and a merge there has no hole to go into: every
entry waits 14 to 20 s and still pushes the cars behind it back by about 1.5 s each.

## 7. Tried between steps 2 and 3, not confirmed: waiting up to 40 s at the ramp top

For the busy seeds: let a ramp car wait up to 40 s for a cheap gap before it is let in whatever the cost
(`rejoin_cost_wait_s` 40, not 20).

- **Design seeds 73 to 88** (against step 2): passes that lost 20 mph or more 58 to 24, under 30 mph 49 to 14,
  lost 10 mph or more 172 to 156, put-backs 196 and 194, our hard-braking steps 32 to 43. A slower rise of the
  limit as well (0.025 a second) gave 131 passes that lost 10 mph or more but 9% fewer put-backs (179).
- **Confirmation, seeds 121 to 136, run once** (`outputs/live-loop/confirm3/s2-s*`, `s3-s*`): lost 10 mph or
  more 153 and 153; 20 mph or more 21 and 20; under 30 mph 13 and 12; braking of 4.5 m/s² or more 33 and 27
  (4 seeds better, none worse, p 0.13); mean speed 50.2 and 50.1 mph; wait 2,016 s and 2,244 s.

The gain on the design seeds did not repeat. **Not adopted**; the 20 s limit stays.

## 8. Step 3, validated: cars start at the speed of the lane they go back on

**Cause looked for.** After step 2 the commonest slowdown was a main-road car of ours losing about 10 mph. Per
merge (seeds 105 to 120): our main-road cars with no ramp car ahead of them still lost 4.9 mph at the median and
12% lost 10 mph or more; with a ramp car up to 8 s ahead, 8.3 mph and 35%. SUMO's cars in the same places: 2.7 mph
and 10%, 5.1 mph and 27%. Our cars were put back at the start of the road at SUMO's 'max', 59 mph, in lanes
moving at 54 to 55 mph, and shed that 5 mph behind the lane's traffic before any merge.

**What was tried, on the design seeds 73 to 88, against step 2** (passes that lost 10 mph or more: 172):

| Variant | Lost 10 mph+ | Braking of 3 m/s²+ by SUMO cars in the road's first 50 m, steps | Kept |
|---|---|---|---|
| Step 2 | 172 | 845 | |
| Our cars start at their lane's speed (+0.5 m/s) | 81 | 1,652 | No: see below |
| The same, and the driver holds the speed of the car ahead near a merge | 90 | not counted | No: nothing over the row above; the driver code is removed |
| SUMO's cars start gently too, ours as in step 2 | 170 | 281 | No |
| Both start at the lane's speed, the lane chosen as before | 137 | 67 | See the confirmation |
| **Both start at the lane's speed, the lane with the highest such speed** | **67** | **116** | **Yes** |

- **The braking at the start of the road** was there before this step: SUMO's own recycled cars went back at
  SUMO's 'max', the highest speed that is safe behind the car ahead, which is closer than their own
  car-following model accepts, so they braked at 3 m/s² or more for their first 0.3 s (a 1 to 2 mph dab, 845
  steps on 16 seeds, three quarters of all SUMO hard braking on the corridor). Slowing only our cars doubled it.
  SUMO's cars now go back as ours do: on the lane `_rejoin_place` picks, no faster than an IDM takes gently behind
  that lane's last car (`LiveLoopEnv._native_back`).
- A first run of that failed on 24 of 32 runs: SUMO refuses a start speed above a car type's own top speed on the
  lane (the cautious and balanced types' 0.94 and 0.97 speed factors). Such a car now starts at SUMO's 'max'.

**Confirmation, seeds 137 to 152, run once**, against the step-2 defaults (`outputs/live-loop/confirm4/s2-s*`,
`g1-s*`, `g3-s*`):

| | Step 2 | Lane's speed, lane as before | Lane's speed, fastest lane |
|---|---|---|---|
| Passes through the merge area | 664 | 666 | 645 |
| Lost 10 mph or more | 101 | 101 | **48** (11 seeds lower, 2 higher, p 0.02) |
| Lost 20 mph or more | 15 | 13 | 5 |
| Lost 5 mph or more | 297 | 299 | 190 (15 lower, 0 higher) |
| Went under 30 mph | 11 | 12 | 3 |
| Braking 3 m/s²+ / 4.5 m/s²+ (passes) | 32 / 18 | 29 / 12 | 24 / 14 |
| Mean speed in the merge area, mph | 51.1 | 51.0 | 51.3 |
| SUMO braking of 3 m/s²+ in the road's first 50 m, steps | 625 | 85 | 105 |
| SUMO braking of 3 m/s²+ on the whole corridor, steps | 766 | 306 | 325 |
| Cars an hour starting in the lane the ramp joins | 1,340 | 1,317 | 1,245 |
| Cars an hour through the merge, all lanes | 4,305 | 4,304 | 4,287 |
| Ramp put-backs / mean wait, s | 198 / 7.5 | 208 / 6.3 | 204 / 5.7 |
| Collisions | 0 | 0 | 0 |

**What this does and does not show.**

- The braking at the start of the road is fixed by the gentle start, with either lane rule (625 to 85 or 105).
- **The merge-area gain is not from the speed match.** With the lane chosen as before, the passes that lost 10 mph
  or more are 101 and 101; the design seeds' 172 to 137 did not repeat. The gain comes with the lane choice: cars
  now go back on the lane that is moving fastest, which is rarely the lane the ramp joins, so 7% fewer cars start
  in that lane (1,340 to 1,245 an hour) and the other two lanes take them. The road carries the same traffic
  (4,305 and 4,287 an hour). This is a change in where the scene puts its cars, not in how any car drives, and it
  agrees with section 6.1: what is left depends on how full the joined lane is.
- The other two lanes pay about 1 mph (our cars 55.6 to 54.7 and 56.5 to 55.4 mph; SUMO's 53.1 to 52.2 and 54.0
  to 53.2), mostly the lower start speed. No car in either went under 30 mph in any run.

**Adopted** as the live SUMO scene's put-back settings (`rejoin_main_over_m_s` 0.5, `rejoin_native`,
`rejoin_lane_by_pace`; the defaults reproduce the confirmation runs exactly on the four seeds checked, 137 to
140). `rejoin_lane_by_pace=False` gives the lane choice back as it was and keeps the gentle start. The physics
scene is unchanged.

## 9. From the start to step 3, on the same 16 seeds (section 21 has the table for the settings now)

Driver v16-ramp with the put-back as it was (`confirm1/base-s*`) against the defaults now (`final3/s3-s*`), seeds
89 to 104. These seeds were step 1's confirmation set; steps 2 and 3 were confirmed on other seeds (sections 6
and 8), so this table describes, it does not test.

| | v16-ramp | Now | Seeds lower / higher |
|---|---|---|---|
| Passes through the merge area | 669 | 653 | |
| Lost 10 mph or more | 370 (55%) | 67 (10%) | 16 / 0 |
| Lost 20 mph or more | 173 | 3 | 16 / 0 |
| Went under 30 mph | 164 | 4 | 13 / 0 |
| Braking of 3 m/s² or more | 178 | 35 | 16 / 0 |
| Braking of 4.5 m/s² or more | 61 | 20 | 15 / 1 |
| Mean speed in the merge area, mph | 45.3 | 50.3 | 0 / 16 |
| Ramp cars: lost 10 mph or more | 60 of 129 | 1 of 106 | 16 / 0 |
| Ramp cars: mean speed at the merge point, mph | 35.9 | 43.9 | 0 / 16 |
| Ramp cars under 40 mph at the merge point | 78 | 19 | 14 / 0 |
| Our main-road cars: lost 10 mph or more | 152 of 250 | 48 of 273 | 15 / 0 |
| SUMO's main-road cars: lost 10 mph or more | 158 of 290 | 18 of 274 | 16 / 0 |
| Steps with a car of ours braking at 4.5 m/s² or more | 263 | 19 | 14 / 2 |
| Steps with a car of ours stopped | 36 | 0 | |
| Collisions | 0 | 0 | |
| Wait before a ramp put-back, mean | none | 9.6 s | |

What it cost: a ramp car of ours waits off the road, 9.6 s on average here, before it is put back (a ramp
meter's wait), 18% fewer ramp cars pass in the 150 s counted (129 to 106), and 7% fewer cars start in the lane
the ramp joins.

## 10. What-ifs run and not adopted (the user's decisions)

Design seeds 73 to 88, against step 2 (172 passes lost 10 mph or more, 58 lost 20, 49 under 30 mph, mean 49.3 mph).

- **1,350 cars, not 1,500:** 184 lost 10 mph or more, 37 lost 20, 16 went under 30 mph, mean 50.8 mph, ramp
  passes 143 against 107. Fewer cars remove the deep slowdowns, not the 10 mph ones.
- **The ramp's limit at 55 mph, not 45** (the SUMO lane's limit and the environment's, nothing retuned): 236 lost
  10 mph or more (15 seeds worse), ramp cars 47.9 mph at the merge point against 42.5, mean speed 50.3 mph, our
  hard-braking steps 71 against 32. Faster ramp cars alone do not help: the timed entry and the plan are tuned
  to 45 mph.
- **Waiting up to 40 s at the ramp top:** section 7.

## 11. Where it stood after step 3, and what was not solved (section 21: where it stands now)

On the last seeds nothing was chosen on (137 to 152, the settings now): **48 of 645 passes (7%) still lose
10 mph or more**, 5 lose 20 or more, 3 go under 30 mph, the median pass loses 2.7 mph; 6 of the 16 runs have no
pass that loses 10 mph, and four runs have 7 to 9 each (three of them among the five with the fullest joined
lane). With the settings now (these seeds and 89 to 104) no car of ours stops and there is no collision. So the
goal "no slowdowns" is **not reached**; the slowdowns that are left are short and shallow.

What the 48 started with: 28 a main-road car of ours giving way to a ramp car (the cooperation itself: to let a
car in at a 1.5 s following rule, the car behind the gap gives up speed), 7 a main-road car of ours braked by
the environment's ceiling, 6 a ramp car braking for its gap, 6 a speed difference with the car ahead, 1 a SUMO
car slowing at the zipper.

What would take more, each one the user's decision and none tried beyond the what-ifs above:

1. **The environment's 1.5 s following rule and its ceiling.** A merge into a lane of our cars at 1.5 s needs the
   car behind to open about 3 s; a shorter rule for cars of ours that agree by radio would shrink that. It is an
   environment rule.
2. **How full the merge lane is.** The car count (1,500) and where cars start. Step 3 already moved 7% of the
   starts out of the joined lane.
3. **The lane-change gap rule,** so that a main-road car of ours could move left for a ramp car. A loose rule
   alone did not help on December 7 (the next lane's holes were 44 m against about 80 m needed).
4. **The ramp:** its 45 mph limit against the road's 65, and its length (an acceleration lane is a 3D-model
   change; the lane track was stopped on December 1).

Not checked: physics (everything here is the SUMO scene, kinematic), other ramps than Adams, other car counts
than 1,500 and 1,350, runs longer than 180 s.

## 12. The clip after step 3 (replaced by section 17's)

`outputs/live-loop/slowdown-clips/merge-before-after-seed93-2.mp4` (30 s, sent December 8; not in the
repository): the SUMO scene in the 3D viewer, a kinematic replay, not physics. Seed 93 (the median seed of the
16 by v16-ramp's slowdown count), simulated time 72 to 102 s, v16-ramp's worst stretch on that seed. Top: v16-ramp
with the put-back as it was. Bottom: the settings now. Under each view, every car's speed through the merge area.
On that seed over the whole run: 22 of 35 passes lost 10 mph or more and 11 went under 30 mph before; 3 of 41
(the worst 12.7 mph) and none now. Both recordings end with no collision; hard brakes by cars of ours, 16 and 0.

## 13. Step 4, not confirmed: the full 1.5 s behind the ramp car

**Cause found.** Many of the slowdowns left have their low point 10 to 30 m after the merge point, some with
braking of 3 to 4.5 m/s². A main-road car of ours giving way arrives at the ramp car's speed 1.1 s behind it
(`yield_gap_s`, set in v15 because a ramp car pulling away opens the gap by itself). When the ramp car cannot pull
away (it is behind a car at its own speed), the environment's following bound asks 1.5 s there and brakes our car
to open it: seed 149, `agent_17` behind `agent_23`, 44 mph and 25 m behind at the point, braked to 33 mph in the
next 3 s (its request cut by the environment's ceiling to braking of 3.3 m/s²).

**Tried.** `yield_gap_s` 1.5 (through `--settings`, no code), and 1.5 s only behind a ramp car that cannot pull
away (a setting built and removed). Design seeds 73 to 88, against the settings of step 3: passes that lost
10 mph or more 67 to 40 and 44, passes of our main-road cars with braking of 4.5 m/s² or more 6 to 0 and 0.

**Confirmation, seeds 153 to 168, run once** (`outputs/live-loop/confirm5/s3-s*`, `h2-s*`), `yield_gap_s` 1.5:
passes that lost 10 mph or more 77 and 72 (4 seeds lower, 4 higher); steps with a car of ours braking at 4.5 m/s²
or more 19 to 7 (6 lower, none higher), passes of our main-road cars with such braking 6 to 0; but passes that
lost 20 mph or more 11 to 22 (none lower, 4 higher) and passes under 30 mph 13 to 20. The hard braking after the
point goes; the 0.4 s more that every give-way then costs comes back as deeper slowing before it. One measure
better, one worse: **not adopted**, `yield_gap_s` stays 1.1.

With counts of 50 to 80 passes on 16 seeds, a change of 10 either way is inside the seed-to-seed spread (the
design seeds said 67 to 40; fresh seeds said 77 to 72). Further driver changes of this size cannot be told from
noise with 16 runs of 180 s.

## 14. What is left is where the joined lane is full

The 48 runs with the settings now on seeds nothing was chosen on (89 to 104, 137 to 152, 153 to 168): 192 of
1,935 passes (9.9%) lose 10 mph or more, 19 lose 20 mph or more, 13 runs have none.

| Cars an hour arriving in the lane the ramp joins | Runs | Passes that lost 10 mph or more | Per run, median | Lost 20 mph or more | Runs with none |
|---|---|---|---|---|---|
| under 1,150 | 14 | 4.1% | 1 | 3 | 5 |
| 1,150 to 1,250 | 11 | 1.9% | 0 | 0 | 7 |
| 1,250 to 1,400 | 7 | 18.8% | 5 | 11 | 1 |
| 1,400 and over | 16 | 15.2% | 5.5 | 5 | 0 |

Below about 1,250 cars an hour in that lane (25 runs) 3% of passes lose 10 mph or more and half the runs have
none; above it (23 runs) 16%. The ramp adds about 250 cars an hour, so 1,250 is about 1,500 an hour past the
merge, a little under 80% of what a lane of cars holding the environment's 1.5 s rule carries at 50 mph (about
1,950, an estimate). Above that a ramp car has no hole to go into, and a main-road car must lose more than a second,
which it cannot do without going under the ramp car's 45 mph.

## 15. What-ifs with the settings of step 3 (seeds 153 to 168)

Against the settings of step 3 on these seeds (`confirm5/s3-s*`: 77 of 637 passes lost 10 mph or more, 11 lost
20 mph or more, 13 went under 30 mph, mean 50.8 mph). Runs in `outputs/live-loop/whatif3/`. None is a
confirmation; the last row was then confirmed on other seeds (section 16).

| What-if | Lost 10 mph+ | Lost 20 mph+ | Under 30 mph | Mean mph | Note |
|---|---|---|---|---|---|
| 1,350 cars | 42 | 0 | 0 | 52.8 | our 24 cars come round more often, so the joined lane's passes barely fall (624) |
| 1,200 cars | 23 | 1 | 0 | 54.0 | 3.8% of 601 passes: not zero even here |
| Ramp limit 55 mph | 131 | 22 | 14 | 51.6 | ramp cars 50 mph at the merge point, but the main lane then runs at 60 mph and our cars are braked hard just after the point |
| Ramp limit 55 mph, `yield_gap_s` 1.5 | 119 | 18 | 8 | 51.8 | that hard braking gone (0 passes), the 10 mph difference to the ramp car stays |
| Ramp limit 55 mph, 1,350 cars | 93 | 20 | 11 | 53.2 | |
| Strict meter: cost limit 0.3, no rise, wait up to 120 s | 9 | 0 | 0 | 51.9 | ramp entries 199 to 177, mean wait 6.9 to 12.7 s |
| Strict meter with the limit at 0.1 | 6 | 0 | 0 | 52.2 | ramp passes 98 against 108 with the row above |

The ramp limit and the car count are the user's decisions and nothing here is adopted from those rows. A faster
ramp does not help by itself: the loss is measured from the car's own speed, and with fewer disturbances the lane
runs at our cars' 60 mph top speed, 10 mph over a ramp car at 50.

## 16. Step 5, validated: a strict ramp meter

**Cause.** The timed entry of steps 1 and 2 let its cost limit rise by 0.05 for every second a car had waited and
let the car in after 20 s whatever its plan cost. On the busy seeds those were the entries that made a main-road
car give way at speed (section 14). Waiting up to 40 s with the same rising limit changed nothing (section 7):
by then the limit was so high that any plan passed. The limit must not rise.

**Setting.** `rejoin_cost_per_s` 0 and `rejoin_cost_wait_s` 120 (`traffic/live_loop.SETTINGS`): a car of ours goes
back on the ramp only when its merge plan costs at most 0.3 more than on an empty road, however long it has
waited, up to two minutes. Chosen on seeds 153 to 168 (section 15).

**Confirmation, seeds 169 to 184, run once**, against the settings of step 3 (`outputs/live-loop/confirm6/s3-s*`,
`m1-s*`):

| | Step 3 | Strict meter | Seeds lower / higher |
|---|---|---|---|
| Passes through the merge area | 621 | 618 | |
| Lost 10 mph or more | 79 | **14** | 11 / 2 (p 0.02) |
| Lost 20 mph or more | 18 | **0** | 6 / 0 |
| Went under 30 mph | 17 | **0** | 4 / 0 |
| Lost 5 mph or more | 229 | 99 | 12 / 2 |
| Braking of 3 m/s² or more (passes) | 47 | 15 | 9 / 2 |
| Braking of 4.5 m/s² or more (passes) | 22 | 11 | 8 / 2 |
| Steps with a car of ours braking at 4.5 m/s² or more | 32 | 13 | 8 / 1 |
| Mean speed in the merge area, mph | 50.4 | 51.9 | 2 / 14 |
| Ramp cars under 40 mph at the merge point | 21 | 6 | 9 / 3 |
| Collisions, stopped cars of ours | 0, 0 | 0, 0 | |
| Ramp entries | 219 | 182 | 13 / 0 |
| Ramp cars through the merge area | 131 | 110 | 9 / 3 |
| Wait before a ramp entry: mean, 9 in 10 under, longest | 6.9, 14.9, 21.3 s | 14.9, 49.6, 91.3 s | |
| Waits of a minute or more | 0 | 14 | |
| Cars of ours on the corridor (of 24), mean | 23.3 | 22.3 | |

**What it costs.** 17% fewer ramp entries, the wait doubled on average with a long tail (one wait in thirteen is
a minute or more), and about one more of our 24 cars off the road at any time. The waiting car is off the road
and out of the picture; on a real ramp it would stand in the meter's queue. `rejoin_cost_per_s=0.05` with
`rejoin_cost_wait_s=20` gives step 3's meter back.

**Adopted** as the live SUMO scene's setting; the defaults reproduce the confirmation runs exactly on the four
seeds checked (169 to 172). The driver is unchanged (v17-ramp), and so is the physics scene.

## 17. Where it stood after step 5 (section 37: where it stands now)

**Seeds 169 to 184, nothing chosen on them, the settings now:** 14 of 618 passes (2.3%) lose 10 mph or more, none
loses 20 mph or more, none goes under 30 mph; 10 of the 16 runs have no pass that loses 10 mph; the median pass
loses 1.5 mph. No collision and no stopped car.

**v16-ramp to now on seeds 89 to 104** (`confirm1/base-s*`, `final5/s5-s*`; a description, see section 9):

| | v16-ramp | Now |
|---|---|---|
| Passes through the merge area | 669 | 623 |
| Lost 10 mph or more | 370 (55%) | 6 (1.0%) |
| Lost 20 mph or more | 173 | 0 |
| Went under 30 mph | 164 | 1 |
| Braking of 3 m/s² or more / 4.5 or more (passes) | 178 / 61 | 18 / 11 |
| Mean speed in the merge area, mph | 45.3 | 51.6 |
| Ramp cars: mean speed at the merge point, mph | 35.9 | 45.0 |
| Steps with a car of ours braking at 4.5 m/s² or more | 263 | 5 |
| Collisions | 0 | 0 |
| Ramp cars through the merge area | 129 | 92 |
| Wait before a ramp entry: mean, 9 in 10 under, longest | none | 18.9, 51.5, 119.7 s |

**Not zero.** What is left on seeds 169 to 184: 8 of the 14 are a main-road car of ours that comes up at 60 mph
behind a ramp car just merged at 45 to 48 mph and settles behind it (10 to 20 mph lost, braking of 1 to 2 m/s²
but for one at 4.5); 2 a SUMO car slowing at the zipper; 4 others. That is the difference between the ramp's
45 mph limit and the lane's speed. No pass loses 20 mph; the longest run of slowed cars is five in a row on one
seed (179, 89 to 98 s).

**What it took:** the plan followed early and the timed entry
(step 1), ramp cars starting at the ramp's speed (step 2), cars started on the lane that is moving (step 3, a
change in where the scene puts its cars), and a meter that does not give way to impatience (step 5).

**The costs together:** 29% fewer ramp cars through the merge than under v16-ramp on seeds 89 to 104; a ramp car
waits 15 to 19 s on average off the road, one in ten more than 50 s; 7% fewer cars start in the lane the ramp
joins; the other two lanes run about 1 mph slower.

**Still the user's decisions, none tried beyond the what-ifs:** the car count, the ramp's 45 mph limit and
length, the environment's 1.5 s following rule, the lane-change gap rule. **Not checked:** physics (all of this
is the SUMO scene, kinematic), ramps other than Adams, runs longer than 180 s, how the meter behaves when more
than 24 cars are ours.

**The clip** (replaces section 12's): `outputs/live-loop/slowdown-clips/merge-before-after-seed93-3.mp4`, 30 s,
the SUMO scene in the 3D viewer (kinematic replay, not physics), seed 93, simulated time 72 to 102 s. Top:
v16-ramp. Bottom: the settings now. On that seed over the whole run: 22 of 35 passes lost 10 mph or more and 11
went under 30 mph before; 1 of 35 (10.9 mph) and none now.

## 18. What was left after step 5: holes too small for the following rule, and entries round the meter

The 14 passes of section 17 (seeds 169 to 184) and the ramp merges behind them, one by one
(`scratchpad holes.py`, `guard.py`; SUMO, kinematic):

- **The meter let cars into holes that fit the planner's rule but not the environment's.** The planner arrives
  0.8 s behind the hole's front car and 1.0 s ahead of the car behind, or less when that car is asked to give
  way. The environment's following bound, gap >= 2.5 + 1.5 v + 2 (v - vL), asks 56 m, 2.1 s, of a car at 60 mph
  behind a ramp car at 45 mph. Of 173 ramp merges, 57 came through the point with under 5 m to spare behind them
  by that bound; 6 of those 57 cost the car behind 10 mph or more, against 2 of the other 116.
- **One step over the bound costs 7.5 mph.** The environment brakes a car that is over its bound at 4.5 m/s^2 at
  once, and the request then rises 0.3 m/s^2 a step, so one such step takes 1.5 s to undo: seed 171, agent_8,
  74.7 s, about 2 m short behind a car that had eased off, 45 to 37 mph on the junction lane, and the car behind
  it 60 to 40 mph. It happens 2 to 6 times in 16 runs.
- **The longest run of slowed cars** (seed 179, five passes) began with a ramp car released into a 74 m hole
  between a car of ours and a SUMO car, where the two bounds together ask about 82 m.

## 19. Step 6, validated: the meter asks for a hole that fits the following rule

**The change** (`traffic/live_loop.SETTINGS['rejoin_entry']`, handed to
`traffic/ramp_driver.RampMerge.entry_cost(settings=...)`): settings of the driver that hold for the entry check
alone. A car goes back on the ramp only when its plan fits a hole with 1.1 s behind the front car, 2.2 s ahead of
the car behind, nobody asked to give way (`no_give`), and the main road in view for 420 m. Once on the ramp it
drives by the driver's own settings. The driver, the physics scene and the benchmark are unchanged.

**The first form did not hold, and why.** Without the 420 m view (the driver looks 300 m up the main road) the
check cut passes that lost 10 mph or more from 23 to 7 on the two sets it was chosen on (153 to 184) and from 18
to 7 on unused seeds 185 to 200, but on seeds 89 to 104, which it was not chosen on either, they rose from 6 to
13. Seed 93, 34.1 s: the ramp car was let in with a main-road car 312 m back, outside the 300 m, which arrived
1.4 s behind it. A car 300 to 320 m back arrives inside the 2.2 s and was not seen. With the first section of the
main road in view (420 m) the same two sets gave 5 passes of 1,240 against 24 before.

**Confirmed on three sets of 32 seeds no setting was chosen on** (201 to 232, 233 to 264, 265 to 296; step 5
against step 6, same seeds, `confirm8`, `confirm9`, `confirm10`, variants `s5` and `e4`):

| | Step 5 | Step 6 | Seeds lower / higher |
|---|---|---|---|
| Passes through the merge area | 3,847 | 3,765 | |
| Lost 5 mph or more | 692 | 356 | 70 / 18 |
| Lost 10 mph or more | 64 | 33 | 24 / 7 (sign test p 0.003) |
| Lost 20 mph or more | 4 | 8 | see step 7 |
| Ramp entries | 1,130 | 928 | |
| Collisions | 0 | 0 | |

By set, passes that lost 10 mph or more: 21 to 12, 17 to 8, 26 to 13. The mean speed in the merge area rose on
88 of the 96 seeds (52.0 to 52.8 mph).

**The cost:** 18% fewer ramp entries, and the wait before one roughly doubles (13 to 15 s on average before, 25
to 28 s after).

## 20. Step 7, validated: no entry goes round the check

With step 6 the deep slowdowns that were left followed entries the check never saw:

- **Forced entries.** A car that had waited 2 minutes went in whatever its plan cost (`rejoin_cost_wait_s` 120).
  Seed 214: such entries at 142.6 and 150.3 s (and two later), then four passes losing 11 to 17 mph at 156 to
  163 s.
- **Slow starts.** A car with no room to start at the ramp's speed went in after 6 s at whatever speed the ramp
  allowed, without the check (`rejoin_wait_s` 6). Seed 243: three ramp cars in a row at 30 to 32 mph. Under
  step 5 on that set the only seeds with slow starts were 234 and 240, two of its three seeds with the most
  slowed passes.

**The change:** both limits are None, no limit. A car goes back on the ramp only with room to start at the
ramp's speed and a hole that passes the check.

**Confirmed on 32 seeds no setting was chosen on (265 to 296;** `confirm10`, `e4` against `e6`): passes that lost
10 mph or more 13 to 4, 20 mph or more 6 to 0, under 30 mph 6 to 0, steps with a car of ours stopped 34 to 0;
2 seeds lower (275: 3 to 0, 291: 6 to 0), none higher; the runs differ only from the moment a car would have
gone round the check. Half of it alone (no forced entry) on seeds 233 to 264: 8 to 5, two
seeds lower, none higher. Too rare for a test on its own; no seed was worse in either set. Ramp entries are
unchanged (320 and 324).

## 21. Where it stood after step 7 (section 37: where it stands now)

**Steps 6 and 7 together against step 5, on 32 seeds no setting was chosen on (265 to 296):**

| | Step 5 | Now | Seeds lower / same / higher |
|---|---|---|---|
| Passes through the merge area | 1,292 | 1,245 | |
| Lost 5 mph or more | 269 | 93 | 30 / 0 / 2 |
| Lost 10 mph or more | 26 (2.0%) | 4 (0.3%) | 11 / 20 / 1 (p 0.006) |
| Lost 20 mph or more | 2 | 0 | |
| Went under 30 mph | 2 | 0 | |
| Ramp cars that lost 10 mph or more | 3 of 241 | 0 of 193 (largest loss 7.7 mph) | |
| Main-road cars of ours that lost 10 mph or more | 17 | 1 | 11 / 21 / 0 |
| Braking of 3 m/s^2 or more / 4.5 or more (passes) | 45 / 27 | 20 / 15 | |
| Mean speed in the merge area, mph | 52.0 | 53.1 | 30 seeds higher |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 42 | 20 | |
| Collisions, stopped cars | 0, 0 | 0, 0 | |
| Ramp entries | 392 | 324 | |
| Wait before a ramp entry: mean, 9 in 10 under, longest | 13.9, 42.2, 120.1 s | 23.4, 57.6, 122.5 s | |
| Cars of ours still waiting off the road at 180 s, a run | 1.6 | 3.4 | |

29 of the 32 runs have no pass that loses 10 mph. **The 4 that are left:** a SUMO car braking at 9 m/s^2 27 m
before the point (seed 269, 54 to 40 mph), two SUMO cars one behind the other 15 to 19 m before the point (seed
273, 50 to 34 and 51 to 40 mph), and a main-road car of ours that comes up on slower traffic 250 m past the merge
(seed 296, 60 to 49 mph). None of the four is a ramp car. By the tally of what each slowing started with: two
behind a slower SUMO car, one a ramp car of ours, one a main-road car of ours giving way.

**The check does what it was built for** (seeds 265 to 296, from the saved traces: the ramp car's soonest
arrival at the point against each joined-lane car's arrival at its speed at the moment of entry): entries with
a car due under 2.0 s behind the ramp car 123 of 392 under step 5, 1 of 323 now; entries under 0.9 s behind the
car in front 55 and 0. The one that is left (seed 273, 148.5 s, 1.9 s) is the entry behind that seed's two slowed
SUMO cars: the SUMO car sped up 3 mph after the entry and the ramp car's own plan then slowed it to 36 mph on
the ramp. A prediction that did not hold, not an entry round the check.

**v16-ramp to now on seeds 89 to 104** (`confirm1/base-s*`, `final7/s7-s*`; a description: these seeds were
used on the way):

| | v16-ramp | Now |
|---|---|---|
| Passes through the merge area | 669 | 640 |
| Lost 5 mph or more | 513 | 49 |
| Lost 10 mph or more | 370 (55%) | 0 (largest loss 10.0 mph) |
| Lost 20 mph or more | 173 | 0 |
| Went under 30 mph | 164 | 0 |
| Braking of 3 m/s^2 or more / 4.5 or more (passes) | 178 / 61 | 17 / 13 |
| Mean speed in the merge area, mph | 45.3 | 52.4 |
| Ramp cars: mean speed at the merge point, mph | 35.9 | 45.3 |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 263 | 4 |
| Collisions | 0 | 0 |
| Ramp cars through the merge area | 129 | 81 |
| Wait before a ramp entry: mean, 9 in 10 under, longest | none | 26.4, 58.8, 145.7 s |

**Not zero on unused seeds:** 4 of 1,245 passes (0.3%) lose 10 to 16 mph; three of the four are SUMO cars.

**The costs together:** 37% fewer ramp cars through the merge than under v16-ramp on seeds 89 to 104. A ramp
car waits 23 to 26 s on average off the road, one in ten about a minute or more, with no upper limit now: on a
seed whose joined lane is full the ramp can stay empty for a long stretch (seeds 210, 212, 214 and 216 with no forced entry:
15 entries in four runs, 6 of 24 cars of ours waiting at the end). About 21 of our 24 cars are on the corridor at a time (22.6
under step 5). From step 3: 7% fewer cars start in the lane the ramp joins.

**Still the user's decisions, none tried beyond the what-ifs of sections 10 and 15:** the car count, the ramp's
45 mph limit and length, the environment's 1.5 s following rule and its brake at the bound, the lane-change gap
rule. **Not checked:** physics (all of this is the SUMO scene, kinematic), ramps other than Adams, runs longer
than 180 s, how the meter behaves when more than 24 cars are ours.

**Seeds:** live-scene seeds 73 to 296 are used. Next unused: 297 on.

**The clip** (replaces section 17's): `outputs/live-loop/slowdown-clips/merge-before-after-seed93-4.mp4`, 30 s,
the SUMO scene in the 3D viewer (kinematic replay, not physics), seed 93, simulated time 72 to 102 s. Top:
v16-ramp. Bottom: the settings now, four ramp cars through the merge at 45 mph (74, 78, 94 and 96 s). In that
window 7 cars go under 30 mph before and none now; on that seed over the whole run 22 of 35 passes lost 10 mph or
more before and none of 35 now.

## 22. What was left after step 7, by cause

Every pass that still lost 10 mph or more with the settings of step 7, on all 96 seeds run with them (201 to
296): 13 passes.

| Cause | Passes | Seeds |
|---|---|---|
| A main-road car of ours at 60 mph comes up on the joined lane's SUMO stream (48 to 54 mph) and settles behind it, at the merge or up to 250 m past it | 5 | 207, 219, 230, 253, 296 |
| The lane compresses early in the run and a main-road car of ours gives way from an even position, down to 31 mph | 4 | 219 |
| An entry the check passed at a cost of 0.175: the SUMO car behind sped up and the ramp car's plan slowed it to 36 mph | 2 | 273 |
| SUMO's own cars: a lane change braked for at 9 m/s^2; a 4.5 m/s^2 step where two road pieces join | 2 | 269, 212 |

The largest class is not a merge event. Our cars' free-road speed is 60 mph and the lane they join runs at about
52, so a car of ours with open road ahead of it closes on the stream and gives the difference up in one go.

## 23. Step 8, validated: our main-road cars keep to the pace of the stream ahead (driver v18-ramp)

**From the papers:** speed harmonisation. An equipped car takes the speed of the traffic ahead early, spread over
a distance, instead of closing on it and braking (Malikopoulos, Hong, Park, Lee and Ryu 2019, IEEE T-ITS; the
FHWA field test on I-66, FHWA-HRT-16-023, chapter 2: both read by the search helper on December 8 and not in
section 4's tables).

**The change** (`traffic/ramp_driver.py`, RAMP's `pace_over_m_s`, new driver `rule:hivemind-v18-ramp` = v17-ramp
with it at 0.5): a car of ours that is not planning a merge goes no faster than the slowest car within 250 m
ahead on its own way plus 0.5 m/s. It is an upper bound on the car's acceleration, half the speed still to gain
a second, and it never brakes harder than 0.3 m/s^2: the following terms still do the braking. Off in every
earlier driver.

**A first form failed in the design runs** (seeds 265 to 296, used before). With no lower limit the rule also
held our cars back during the scene's start from 12 m/s (27 mph): SUMO cars cut in ahead of them and the
environment braked a car of ours at its limit 66 times in 32 runs against 7 (57 of the 66 in the first 30 s),
our hard-braking steps 20 to 136. The rule now applies only while that slowest car is at 20 m/s (45 mph) or
more (`pace_min_m_s`). With that, on the same seeds: passes that lost 10 mph or more 4 to 0, 5 mph or more 93 to
31, the environment's limit braking 7 and 8, our hard-braking steps 20 and 20.

**Confirmation, run once on 64 seeds no setting was chosen on (297 to 360), against v17-ramp with the scene's
settings of step 7:**

| | v17-ramp | v18-ramp | Seeds lower / same / higher |
|---|---|---|---|
| Passes through the merge area | 2,525 | 2,349 | 39 / 8 / 17 |
| Lost 5 mph or more | 205 (8.1%) | 62 (2.6%) | 44 / 8 / 12 (p < 0.001) |
| Lost 10 mph or more | 7 | 2 | 6 / 56 / 2 (p 0.29) |
| of those, main-road cars of ours | 5 | 0 | 4 / 60 / 0 |
| of those, ramp cars | 0 | 0 | |
| Lost 20 mph or more, went under 30 mph | 0, 0 | 0, 0 | |
| Largest loss, mph | 15.3 | 10.2 | |
| Braking of 3 m/s^2 or more / 4.5 or more (passes) | 53 / 44 | 44 / 28 | |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 20 | 21 | |
| The environment's limit braking of a car of ours | 10 | 10 | |
| Collisions, stopped cars | 0, 0 | 0, 0 | |
| Ramp entries | 628 | 649 | |
| Mean speed in the merge area, mph (mean of the runs) | 53.0 | 51.7 | 58 lower |
| ours on the main road / SUMO cars | 54.5 / 52.8 | 52.6 / 52.2 | |

The count the step aimed at, main-road cars of ours losing 10 mph or more, is too rare to test alone (5 to 0);
the step is confirmed on the passes that lost 5 mph or more. **The cost is speed and flow:** our main-road cars
drive at the stream's 52 mph where they drove at up to 60, the mean through the area falls 1.3 mph, and 7% fewer
cars pass through the joined lane in 180 s (2,525 to 2,349). The scene's defaults reproduce the confirmation
runs step for step (seeds 297, 312, 338 and 355: identical traces).

**The 2 passes left on those 64 seeds are both SUMO cars, both just over the line (10.1 and 10.2 mph), both in
the run's first minute.** Seed 312: a SUMO car gives way at the merge to the last of five ramp cars of ours that
entered one behind the other at the start of the run and slowed in turn (section 25). Seed 338: a SUMO car
brakes 150 m before the point as another SUMO car changes lane beside it.

## 24. The same road with none of our cars: what the SUMO traffic does by itself

To see how much of what is left the merge has to answer for, the same 64 seeds were run with none of our cars
(`live_merge_check.py run --ours 0`): 1,500 SUMO cars, nothing on the ramp, nobody merging.

| Joined lane, seeds 297 to 360 | SUMO traffic alone, no ramp traffic | With our 24 cars and the merge, v18-ramp |
|---|---|---|
| Passes through the merge area | 2,338 | 2,349 |
| Lost 5 mph or more | 116 (5.0%) | 62 (2.6%) |
| Lost 10 mph or more | 1 | 2 |
| Lost 20 mph or more, went under 30 mph | 0, 0 | 0, 0 |
| Largest loss, mph | 10.1 | 10.2 |
| Braking of 3 m/s^2 or more / 4.5 or more (passes) | 210 / 151 | 44 / 28 |
| Mean speed, mph (all passes together) | 48.9 | 51.5 |

**With the merge running, the joined lane now has no more slowdowns than the same lane has with no ramp
traffic at all**, and fewer of the small ones. The two runs are not the same traffic (24 of the 1,500 cars
differ and the lane's mix changes), so this is a level to compare against, not a paired test.

SUMO's own cars brake at 4.5 m/s^2 for a step or two anywhere on the road, in every lane, with no car cutting in,
no new car near and the car ahead 40 to 110 m away (43 such steps looked at on seeds 297 to 320, none with a
cause in the cars around it). That is SUMO's driver model, and it is where most of the remaining small
slowdowns of SUMO cars come from: 13 of the 27 SUMO passes that lost 5 mph or more under v18-ramp have such a
step. Nothing in our driver or in the scene's put-backs sets it.

## 25. Step 9, validated: the pace read 420 m ahead and 4 s between ramp entries (driver v19-ramp)

**What v18-ramp left** (64 seeds, 297 to 360): no pass of a car of ours that lost 10 mph, and 35 that lost 5 to
9 mph, all gently (braking of 0.3 to 2.0 m/s^2).

- **21 main-road cars of ours.** They entered the merge area at up to 60 mph with the nearest car 250 to 370 m
  ahead, outside the 250 m the pace rule looked, came into view of it and eased 5 to 9 mph off at 0.3 m/s^2;
  the cars of ours behind them did the same.
- **14 ramp cars.** 7 followed a car that itself slowed 3 mph or more before the point (1 of the other 348 ramp
  passes did). In the others two ramp cars had entered 2 s (40 m) apart: the first trimmed its speed to fit its
  hole and the second slowed for the first, by more. The entry check's cost said nothing about them: 284 of 362
  entries had the same cost, 0.277.

**From the papers:** section 5's second idea, the ramp car's arrival timed to a gap (Guo's release-to-gap): one
car to a gap, so ramp cars reach the merge singly and not as a platoon. No paper was read again for this step.

**The change:** driver `rule:hivemind-v19-ramp` = v18-ramp with `pace_range_m` 420 (as far as the entry check
looks up the main road), and `traffic/live_loop.SETTINGS['rejoin_ramp_headway_s']` 4.0: a car of ours waits
until 4 s after the last one went back on the ramp.

**Design runs, seeds 297 to 328 (used in section 23), passes that lost 5 mph or more, against v18-ramp's 40:**

| | All | Ramp cars | Main-road cars of ours | Ramp entries |
|---|---|---|---|---|
| v18-ramp | 40 | 9 | 12 | 311 |
| 4 s between entries alone | 36 | 7 | | 272 |
| 420 m alone | 27 | 9 | 5 | 308 |
| Both | 18 | 3 | 4 | 281 |
| 420 m and 6 s | 16 | 2 | 4 | 251 |

Both together were taken to the confirmation; 6 s bought 2 passes for another 10% of the ramp's entries. The
420 m view added one gentle pass of 11.7 mph in the start of one run (seed 305, 56 s, 0.6 m/s^2).

**Confirmation, run once on 64 seeds no setting was chosen on (361 to 424), against v18-ramp:**

| | v18-ramp | v19-ramp, 4 s | Seeds lower / same / higher |
|---|---|---|---|
| Passes through the merge area | 2,381 | 2,339 | |
| Lost 5 mph or more | 51 (2.1%) | 25 (1.1%) | 24 / 29 / 11 (p 0.04) |
| of those: ramp cars / main-road cars of ours / SUMO cars | 15 / 19 / 17 | 5 / 4 / 16 | ramp 10 / 51 / 3 |
| Lost 10 mph or more | 0 | 0 | |
| Largest loss, mph | 8.9 | 7.5 | |
| Braking of 3 m/s^2 or more / 4.5 or more (passes) | 52 / 33 | 50 / 29 | |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 44 | 35 | |
| The environment's limit braking of a car of ours | 15 | 14 | |
| Collisions, stopped cars | 0, 0 | 0, 0 | |
| Ramp entries | 693 | 661 | |
| Wait before a ramp entry: mean, 9 in 10 under, longest | 18.0, 43.6, 148.0 s | 22.8, 50.9, 130.0 s | |
| Mean speed in the merge area, mph (mean of the runs) | 52.1 | 52.0 | |

Confirmed on the measure it was chosen on. The cost is on the ramp: 5% fewer entries and 5 s more wait. The
scene's defaults reproduce the confirmation runs step for step (seeds 361, 385, 402 and 424: identical traces).

## 26. Where it stood after step 9 (section 37: where it stands now)

**Two sets of 64 seeds no setting was chosen on, and the same seeds with none of our cars** (1,500 SUMO cars,
nothing on the ramp, section 24):

| Joined lane | Seeds 297 to 360: no merge | with the merge, v18-ramp | Seeds 361 to 424: no merge | with the merge, v19-ramp |
|---|---|---|---|---|
| Passes through the merge area | 2,338 | 2,349 | 2,255 | 2,339 |
| Lost 5 mph or more | 116 (5.0%) | 62 (2.6%) | 107 (4.7%) | 25 (1.1%) |
| Lost 10 mph or more | 1 | 2 | 1 | 0 |
| Lost 20 mph or more, went under 30 mph | 0, 0 | 0, 0 | 0, 0 | 0, 0 |
| Largest loss, mph | 10.1 | 10.2 | 10.4 | 7.5 |
| Braking of 4.5 m/s^2 or more (passes) | 151 | 28 | 129 | 29 |

**With the settings now, on 64 unused seeds, no car loses 10 mph anywhere in the merge area, ramp car or
main-road car, ours or SUMO's, and the lane has fewer small slowdowns with the merge running than it has with
no ramp traffic at all.** The no-merge runs are a level to compare against, not a paired test.

**The 25 passes that still lose 5 to 7.5 mph on those 64 runs:** 16 are SUMO cars, 11 of them with one of
SUMO's own 4.5 m/s^2 steps (section 24). 9 are cars of ours, 6 of them in a run's first minute (every car
starts at 27 mph and the first 30 s are not counted; why the next 30 s hold more of these was not looked into);
after that, 3 passes of ours in 64 runs (ramp cars, 5.3 to 6.9 mph, braking of 0.9 to 1.8 m/s^2).

**From v16-ramp to now, seeds 89 to 104** (the 16 seeds the first clip came from; used many times since, so a
description, not a test):

| | v16-ramp, no meter | Now |
|---|---|---|
| Passes through the merge area | 669 | 569 |
| Lost 5 mph or more | 513 | 14 |
| Lost 10 mph or more | 370 (55%) | 0 |
| Lost 20 mph or more | 173 | 0 |
| Went under 30 mph | 164 | 0 |
| Braking of 3 m/s^2 or more / 4.5 or more (passes) | 178 / 61 | 14 / 10 |
| Mean speed in the merge area, mph | 45.3 | 51.1 |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 263 | 6 |
| Collisions | 0 | 0 |
| Ramp cars through the merge area | 129 | 76 |
| Wait before a ramp entry: mean, 9 in 10 under, longest | none | 24.0, 62.1, 100.0 s |

**The costs together:** 41% fewer ramp cars through the merge than under v16-ramp on seeds 89 to 104. A ramp
car waits 23 to 24 s on average off the road, one in ten about a minute or more, with no upper limit. About 21
or 22 of our 24 cars are on the corridor at a time. Our main-road cars drive at the stream's 52 mph where they
drove at up to 60, and 7% fewer cars pass through the joined lane in 180 s (step 8).

**Not fixed, and not ours to change:** the environment brakes a car of ours at 4.5 m/s^2 when one decision is
over its following limit, 14 times in 64 runs now, mostly in the other two lanes; none of those cost a car
10 mph. SUMO's own cars brake as section 24 describes.

**Still the user's decisions:** the car count, the ramp's 45 mph limit and length, the environment's 1.5 s
following rule and its brake at the bound, the lane-change gap rule. **Not checked:** physics (all of this is
the SUMO scene, kinematic), ramps other than Adams, runs longer than 180 s, how the meter behaves when more than
24 cars are ours, benchmark rows.

**Seeds:** live-scene seeds 73 to 424 are used. Next unused: 425 on.

**The clip** (replaces section 21's): `outputs/live-loop/slowdown-clips/merge-before-after-seed93-5.mp4`, 30 s,
the SUMO scene in the 3D viewer (kinematic replay, not physics), seed 93, simulated time 72 to 102 s. Top:
v16-ramp. Bottom: the settings now, three ramp cars through the merge at 46 mph (78, 82 and 86 s). In that
window 7 cars go under 30 mph before and none now; on that seed over the whole run 22 of 35 passes lost 10 mph or
more before, and now no pass of 30 loses more than 2.6 mph. **The chart:**
`outputs/live-loop/slowdown-clips/paths-seed93-5.png`, every car's path through the merge on that seed, before
and now, 20 to 180 s.

## 27. What is left under v19-ramp, looked into

**The first minute.** Small losses (4 mph or more, 96 used seeds with the settings of section 25) bunch
between 40 and 60 s of a run: 12 of our cars' 24 and 14 of SUMO's 47 fall in those 20 s of the 150 s counted.
The same road with none of our cars has a bump too (31 passes between 50 and 60 s against 3 to 21 in the other
10 s stretches, seeds 361 to 424): the scene's traffic settling after every car starts at 27 mph, with no merge
at all. From 40 s on, every 10 s stretch has fewer such losses with the merge than without.

- Our main-road cars in that minute: the pace rule is off while the slowest car ahead is under 45 mph
  (`pace_min_m_s`), so in the start a car of ours runs to 60 mph and eases off when the stream gets there; and a
  car put back on an empty first lane starts at 60 mph (seed 424).
- Our ramp cars in that minute are the run's first entries (31 to 36 s). The joined lane's stream is then losing
  2 to 4 mph (mean acceleration -0.1 to -0.2 m/s^2 between 34 and 50 s on the seeds looked at); the car the ramp
  car planned to follow slows, and the ramp car slows behind it. A first guess, that the stream was still
  speeding up, was wrong and the check built on it was taken out again before any run.

**After the first minute**, the passes of ours that lose 5 to 7 mph are ramp cars with one pattern (two traced,
seeds 398 and 400): the car the ramp car is to follow through the merge is 10 to 20 m ahead of it and gives up
3 mph on the approach (a SUMO car at SUMO's zipper rule, or a car of ours easing to the pace ahead); the ramp
car trims 5 to 6 mph at 1 to 2 m/s^2 between 80 and 40 m before the point to keep its gap, then speeds up.

**The environment's limit braking of our cars** (14 in the 64 runs of section 25): 8 are in a run's first 23 s,
before anything is counted (6 of them the same car in the same junction lane at 4 s: where the scene first
puts it). Of the 6 after 30 s, 1 is a ramp car in the junction lane (seed 402, a first entry), 1 a car just put
back at the start of the main road, and 4 are in the other two lanes with no car within 60 m ahead in their own
lane; in the one followed further a SUMO car 32 m ahead in the next lane moved into the lane 1.5 s later
(seed 423). None is in the joined lane's stream and none cost a car 10 mph.

**A first step 10 was tried and rejected in the design runs** (seeds 361 to 424, used in section 25): three
changes at once, the pace rule holding our cars to 46 mph while the stream ahead is under 45 mph
(`pace_floor_cap`), put-backs on an empty lane at the pace further down the road (`rejoin_empty_pace`), and the
ramp shut for a run's first 60 s (`rejoin_ramp_open_s`).

| Seeds 361 to 424 | v19-ramp | The three together |
|---|---|---|
| Passes that lost 5 mph or more | 25 | 19 (14 seeds lower, 12 higher) |
| of those, cars of ours | 9 | 5 (none in the first minute) |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 35 | 76 (5 seeds lower, 16 higher, p 0.03) |
| The environment's limit braking of a car of ours | 14 | 30 |
| Ramp entries | 661 | 563 |
| Wait before a ramp entry, mean | 22.8 s | 42.6 s |

Four fewer small losses of ours for twice the hard braking and almost twice the wait: not taken further. The
mistake in method was to try three changes in one variant, which cannot say which of them did the harm. None of
the three options is in the code: the first and third were not tried alone and were taken out with the second.

**Then one change at a time** on the same used seeds (361 to 424; the second column is section 25's run):

| Seeds 361 to 424 | v19-ramp | Put-backs at the pace further down | Entry gap 1.3 s | Entry gap 1.6 s |
|---|---|---|---|---|
| Ramp cars' passes that lost 3 mph or more | 12 | 11 | 2 | 1 |
| Ramp cars' passes that lost 5 mph or more | 5 | 5 | 1 | 0 |
| Our main-road cars' passes that lost 3 mph or more | 22 | 19 | 17 | 22 |
| All passes that lost 5 mph or more | 25 | 28 | 19 | 18 |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 35 | 37 | 42 | 40 |
| Ramp entries | 661 | 664 | 637 | 547 |
| Wait before a ramp entry, mean | 22.8 s | 22.6 s | 25.5 s | 29.5 s |

- Put-backs on an empty lane at the pace further down the road (`rejoin_empty_pace`): 61 of the 64 runs are
  the same run to the step. The case is too rare to matter; the setting was taken out again.
- The gap the meter asks behind the car in front of the hole (`rejoin_entry.zip_front_s`, 1.1 s until now):
  with 1.3 s the ramp cars' trims of the pattern above are nearly gone for 4% fewer ramp entries; 1.6 s buys
  one more for 17% fewer. 1.3 s is step 10's candidate (section 28).

## 28. Step 10, validated: 1.3 s behind the car in front of the hole

**The cause** (section 27): a ramp car let in 10 to 20 m behind the car in front of its hole trims 5 to 6 mph when
that car gives up 3 mph on the approach. **The change:** the meter's hole check asks 1.3 s behind that car
(`live_loop.SETTINGS['rejoin_entry']['zip_front_s']`, 1.1 s before). Nothing else changes; the driver is still
v19-ramp. Guo's release-to-gap rule (section 5) is the source for sizing the release to the hole.

**Confirmation, one run on unused seeds 425 to 488** (64 runs an arm, SUMO, kinematic, 1,500 cars, 180 s):

| Seeds 425 to 488 | 1.1 s (v19-ramp as it was) | 1.3 s | Seeds lower / higher | p |
|---|---|---|---|---|
| Our cars' passes that lost 3 mph or more | 40 of 1,323 | 27 of 1,256 | 11 / 2 | 0.022 |
| Our cars' passes that lost 2 mph or more | 94 | 47 | 26 / 6 | 0.001 |
| Ramp cars' passes that lost 5 mph or more | 6 of 302 | 2 of 275 | 4 / 0 | 0.125 |
| Ramp cars' passes that lost 3 mph or more | 9 | 5 | 6 / 2 | 0.29 |
| All passes that lost 5 mph or more | 43 of 2,378 | 36 of 2,349 | 9 / 3 | 0.15 |
| All passes that lost 10 mph or more | 2 | 2 (the same two) | 0 / 0 | |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 19 | 19 | 2 / 2 | |
| The environment's limit braking of a car of ours | 11 | 10 | | |
| Collisions | 0 | 0 | | |
| Ramp entries | 544 | 503 (7.5% fewer) | 24 / 13 | 0.10 |
| Wait before a ramp entry, mean | 25.7 s | 27.8 s | | |
| Mean speed in the merge area | 51.5 mph | 51.6 mph | | |

Read plainly: our cars' small losses fall by a third to a half, which the count over both kinds of our cars
shows beyond chance; the ramp cars' own counts move the same way (6 to 2, 9 to 5) but are too few to test alone.
No measure of harm moved. Adopted as the default.

**These fresh seeds also show two passes that lost 10 mph or more under either setting**, so section 26's "none"
was a statement about seeds 361 to 424 and not a property of the scene:

- A car of ours in the joined lane (seed 469, 52 s): 60 to 48 mph over 14 s at 0.3 to 0.5 m/s^2, 240 m after the
  point. It ran on an empty lane at 60 mph in the run's first half minute and eased off as it caught the stream
  at 49 mph: the first-minute case of section 27 (two more of the kind lose 8 to 10 mph, seeds 459 and 472).
- A SUMO car (seed 444, 89 s): 57 to 47 mph, braking at 4.5 m/s^2 167 m before the point (section 29).

## 29. Why SUMO's own cars brake hard with nothing ahead of them

Under v19-ramp most of what was left was SUMO's: 16 of the 25 passes that lost 5 mph or more on seeds 361 to
424, 11 of them with a step at 4.5 m/s^2, the SUMO cars' full braking; and the same road with none of our cars
has more of it (section 24). Sections 22 and 24 had left these as "no cause around them". Looked into on
December 8:

- **The traces.** 97 SUMO cars start such braking in the merge area in those 64 runs. In 94 neither the car
  changes lane in the next 8 s nor does a car move in ahead of it. The braking is a single step at 4.5 m/s^2
  (40 cases), often repeated every 0.9 s as the car speeds up again and is cut back 1 mph, or a run of 2 to 6
  steps that takes off 5 mph and is then held.
- **What SUMO says at those steps** (three runs replayed with SUMO asked for each braking car's lane-change
  state, 22 steps): every car is in a blocked lane-change state, 7 of them with its own wish to move left for
  speed and 15 with no wish of its own shown. That alone proves little, since a car in dense traffic may be
  "blocked" most of the time; the next test is the evidence.
- **The settings, one at a time**, on the road with none of our cars and an empty ramp (16 runs, seeds 361 to
  376, 1,500 SUMO cars, scratch runs that add one attribute to the SUMO car types):

| SUMO lane-change setting | Passes | Lost 3 mph or more | Lost 5 mph or more | Lane changes made in the merge area |
|---|---|---|---|---|
| SUMO's defaults (the scene until now) | 580 | 83 | 26 | 13 |
| `lcSpeedGain` 0.5 | 593 | 72 | 26 | 15 |
| `lcSpeedGain` 0.2 | 571 | 56 | 9 | 17 |
| `lcSpeedGain` 0 | 619 | 1 | 0 | 0 |
| `lcCooperative` 0, `lcCooperativeSpeed` 0, `lcKeepRight` 0 or `lcSpeedGainUrgency` 1,000,000 | 580 | 83 | 26 | 13 |
| `lcSpeedGainLookahead` 5 | 593 | 78 | 23 | 25 |

**The cause** is SUMO's lane change for speed. Measured: with that wish switched off the braking is gone, and
no other setting tried touches it; with it on, 83 passes are slowed by 3 mph or more for 13 lane changes made.
My reading of the mechanism, not checked in SUMO's source: a car that wants the next lane and finds a car beside
it brakes at its full rate to drop behind that car. It has nothing to do with the merge: the runs above have
none. Only switching the wish off removes it; SUMO's
documentation (the vehicle type page's lane-changing table, read December 8) describes `lcSpeedGain` as "the
eagerness for performing lane changing to gain speed" and says nothing about the braking. No paper is the source
for this step: it is a property of SUMO's driver model, found by tracing.

## 30. Step 11, validated: the merge scene's SUMO drivers do not change lane for speed

**The change:** the merge scene's SUMO car types carry `lcSpeedGain="0"`
(`traffic/live_profiles.LIVE_MERGE_PROFILES`, used by `traffic/live_loop.LiveLoop`). Our cars' type is
untouched: their lane changes are the policy's. SUMO's cars still change lane where their route needs it. The
whole-model background and the staged merge drive keep the live profiles as they were (not tested there).
Live SUMO scene only: the benchmark and the physics scene keep their own drivers.

**Design** (used seeds 361 to 424, against the same runs with step 10's 1.3 s): passes that lost 5 mph or more
19 to 1 (14 seeds lower, none higher), 3 mph or more 73 to 17, hard-braking passes 31 to 0, steps with a car of
ours braking at 4.5 m/s^2 or more 42 to 0, the environment's limit braking of a car of ours 16 to 0; ramp
entries 637 to 565; one run of the 64 let no car onto the ramp at all (seed 385).

**Confirmation, one run on unused seeds 489 to 552** (64 runs an arm, SUMO, kinematic, 1,500 cars, 180 s; the
first column is the scene after step 10):

| Seeds 489 to 552 | After step 10 | Step 11 | Seeds lower / higher | p |
|---|---|---|---|---|
| All passes that lost 5 mph or more | 34 of 2,346 | 1 of 2,281 | 21 / 0 | under 0.001 |
| All passes that lost 3 mph or more | 90 | 27 | 34 / 7 | under 0.001 |
| All passes that lost 10 mph or more | 1 | 0 | 1 / 0 | |
| Our cars' passes that lost 5 mph or more | 12 | 0 | 8 / 0 | 0.008 |
| Our cars' passes that lost 3 mph or more | 28 | 9 | 17 / 5 | 0.017 |
| Ramp cars' passes that lost 3 mph or more | 8 of 314 | 0 of 288 | 8 / 0 | 0.008 |
| SUMO cars' passes that lost 5 mph or more | 22 | 1 | 17 / 1 | under 0.001 |
| Worst loss by any pass | 13.6 mph | 6.9 mph | | |
| Passes with braking at 4.5 m/s^2 or more | 25 | 0 | 22 / 0 | under 0.001 |
| Passes with braking at 3 m/s^2 or more | 40 | 0 | 29 / 0 | under 0.001 |
| Steps with a car of ours braking at 4.5 m/s^2 or more | 54 | 0 | 16 / 0 | under 0.001 |
| The environment's limit braking of a car of ours | 18 | 0 | | |
| Collisions | 0 | 0 | | |
| Mean speed in the merge area | 51.9 mph | 52.4 mph | 17 / 47 | under 0.001 |
| Ramp entries | 571 | 493 (14% fewer) | 42 / 15 | under 0.001 |
| Wait before a ramp entry, mean | 24.3 s | 28.1 s | | |
| Cars of ours on the corridor, mean | 21.5 of 24 | 20.8 of 24 | | |

Adopted. The defaults reproduce the confirmation arm (identical traces on seeds 489, 510, 531 and 552).

**The cost is the ramp's throughput.** SUMO's cars no longer move left out of the joined lane, so it carries
more of them (1,087 passes against 1,016) and has fewer holes the meter accepts: 14% fewer ramp entries, on top
of step 10's 7.5%, and a ramp car waits 4 s longer on average, off the road. The wait still has no upper limit:
in one of the 64 runs (seed 534) no car was let onto the ramp at all.

**Two things went with it.** Our cars' own hard braking (54 steps to 0) and every one of the environment's
limit brakings of our cars (18 to 0), among them the kind section 27 found in the other lanes "with no car
within 60 m ahead". Those were not traced one by one; they stop when SUMO's cars stop braking this way.

## 31. Where it stood after step 11 (section 37: where it stands now)

All SUMO, kinematic, 1,500 cars, 24 of them ours, 180 s a run, the first 30 s left out.

**Unused seeds 489 to 552, and the same seeds with none of our cars** (the no-merge runs now carry step 11's
SUMO setting too):

| Joined lane, seeds 489 to 552 | No merge | With the merge, as the scene now is |
|---|---|---|
| Passes through the merge area | 2,434 | 2,281 |
| Lost 3 mph or more | 10 | 27 |
| Lost 5 mph or more | 0 | 1 (6.9 mph, a SUMO car at 47 s) |
| Lost 10 mph or more | 0 | 0 |
| Largest loss | 4.5 mph | 6.9 mph |
| Braking of 3 m/s^2 or more by any car (passes) | 0 | 0 |
| The environment's limit braking of a car of ours | | 0 |
| Collisions | 0 | 0 |

**The 27 that are left**, every one listed and sorted:

- 10 are between 36 and 54 s of a run, 5 of ours and 5 of SUMO's, 3 to 7 mph at up to 1.1 m/s^2: the scene
  settling after every car starts at 27 mph (section 27). The no-merge runs have 7 of their 10 in the same
  stretch.
- 12 are SUMO cars within 20 m of the point after the first minute, 3.0 to 4.3 mph at 1.0 to 1.9 m/s^2. The two
  traced (seeds 500 and 545) are the car behind a ramp car: the ramp ends 9 m before the point, so the ramp car
  passes the point at the ramp's 45 mph into a lane at 54 to 55 mph, 2.2 to 2.5 s ahead of the next car, and that car
  eases off while the ramp car gets up to speed. The other 10 were not traced.
- 4 are cars of ours after the first minute, 3.1 to 4.1 mph at 0.3 to 0.5 m/s^2, 8 m after to 70 m before the
  point.
- 1 is a SUMO car 247 m after the point.

**The reference seeds 89 to 104, from the start of this note to now** (description; these seeds were used):

| Seeds 89 to 104 | v16-ramp (start) | v19-ramp (section 26) | Now |
|---|---|---|---|
| Passes | 669 | 569 | 574 |
| Lost 10 mph or more | 370 | 0 | 0 |
| Lost 5 mph or more | 513 | 14 | 4 |
| Braking of 4.5 m/s^2 or more (passes) | | 10 | 0 |
| Ramp cars through the merge | 129 | 76 | 60 |
| Wait before a ramp entry, mean | | 24.0 s | 34.1 s |

Seed 93, the one recorded: no pass of 32 loses more than 2.9 mph. Recording (kinematic replay of the SUMO run,
72 to 102 s, v16-ramp above and the scene as it now is below, each with the speeds of the cars in the merge
area): `outputs/live-loop/slowdown-clips/merge-before-after-seed93-6.mp4`, stills `sheet-6.jpg` and
`strip-6.jpg` (looked at before sending: spaced cars, no queue, flat speed lines).

**What it cost.** The smoothness was bought with the ramp's throughput: 60 ramp cars through the merge on the
reference seeds against 129 at the start, a mean wait off the road of 28 to 34 s with no upper limit, and one
run in 64 in which no car is let onto the ramp in 180 s (seed 534 of the confirmation, seed 385 of the design
runs; none before step 11). And step 11 changes SUMO's drivers, not ours:
they no longer change lane for speed in the merge scene.

**What is left, and whose decision it is.**

- The 3 to 4 mph the car behind a ramp car gives up. The ramp car reaches the point at the ramp's 45 mph limit.
  A larger hole behind it would cost more ramp entries; a ramp limit nearer the lane's speed is the user's
  decision; a ramp car speeding up harder after the point is a driver change not tried.
- The first minute: the scene's start at 27 mph, the same with no merge.
- The throughput above: the meter's hole size and the 4 s between entries can be traded back for small
  slowdowns.

## 32. Step 12: a longer hole behind the ramp car

**The cause** (section 31): the ramp ends 9 m before the point, so a ramp car passes the point at the ramp's
45 mph while the lane runs at 54 to 55 mph, and the car behind it, 2.2 to 2.5 s back, eases off.

**Arithmetic first, no run** (the SUMO drivers' following rule, IDM, with the live scene's balanced profile; a
follower at 55 mph behind a car that passes the point at 45 mph and speeds up as ours do now):

| Hole behind the ramp car | The follower gives up | Hardest braking |
|---|---|---|
| 2.2 s (the meter's rule until now) | 3.5 mph | 1.7 m/s^2 |
| 2.5 s | 2.5 mph | 1.2 m/s^2 |
| 3.0 s | 1.3 mph | 0.6 m/s^2 |
| 3.5 s | 0.6 mph | 0.3 m/s^2 |

The same sum for the other two levers: a ramp car speeding up at 2.0 m/s^2 after the point in place of today's
1.0 to 1.4 takes the 3.5 mph to 2.8; a ramp car at the point at 50 mph takes it to 2.0 and at 55 mph to 1.1. So
the hole is the lever this session can pull; the ramp's speed limit is the other and is the user's.

**Design** (used seeds 489 to 552, against section 30's runs; `rejoin_entry.rear_s`):

| Seeds 489 to 552 | 2.2 s | 2.6 s | 3.0 s |
|---|---|---|---|
| All passes that lost 3 mph or more | 27 | 11 (10 seeds lower, none higher) | 10 (11 lower, none higher) |
| SUMO cars' passes that lost 3 mph or more | 18 | 5 | 4 |
| All passes that lost 2 mph or more | 83 | 41 | 24 |
| Ramp entries | 493 | 422 (14% fewer) | 341 (31% fewer) |
| Wait before a ramp entry, mean | 28.1 s | 37.3 s | 45.0 s |
| Runs of 64 with no ramp entry in 180 s | 1 | 3 | 8 |

2.6 s brings the count to that of the same road with no merge (10 of 2,434, section 31); 3.0 s buys one more
pass for twice the cost. 2.6 s is the candidate.

**Confirmation, one run on unused seeds 553 to 616** (64 runs an arm):

| Seeds 553 to 616 | 2.2 s (the scene after step 11) | 2.6 s | Seeds lower / higher | p |
|---|---|---|---|---|
| All passes that lost 3 mph or more | 35 of 2,304 | 19 of 2,236 | 12 / 0 | under 0.001 |
| SUMO cars' passes that lost 3 mph or more | 20 | 8 | 10 / 0 | 0.002 |
| All passes that lost 2 mph or more | 85 | 48 | 19 / 3 | 0.001 |
| All passes that lost 5 mph or more | 8 | 8 (the same eight) | 0 / 0 | |
| All passes that lost 10 mph or more | 2 | 2 (the same two) | 0 / 0 | |
| Braking of 3 m/s^2 or more by any car, limit braking of ours, collisions | 0, 0, 0 | 0, 0, 0 | | |
| Ramp entries | 449 | 377 (16% fewer) | 34 / 7 | under 0.001 |
| Wait before a ramp entry, mean | 32.7 s | 37.6 s | | |
| Runs of 64 with no ramp entry in 180 s | 2 | 7 | | |

**Confirmed on what it was aimed at, and not adopted by itself.** The follower's easing goes as the arithmetic
said. But 7 runs of 64 then show an empty ramp for the whole 3 minutes, and a merge scene with no merging is not
what was asked for. The eight passes that lost 5 mph or more are untouched by it: every one is between 38 and
59 s of a run (the first minute, section 34).

**Why the lane sometimes has no hole at all** (measured on these runs, 360 m before the junction, after 30 s):
in the two runs with no ramp entry under either rule (seeds 554 and 567) the joined lane's cars come down 2.1 to
2.3 s apart (median), never closer than 1.8 s, and not one gap of 4.1 s in 150 s; a run with 12 entries (seed
553) has nine such gaps. The scene puts a car back at the start of the road the moment it leaves the end, in the
lane with the best pace, so the three lanes fill evenly, and since step 11 SUMO's cars no longer leave the joined
lane. The meter then waits for a hole that the traffic never offers. Section 33 is the step for that.

## 33. Step 13: the loop leaves a hole in the joined lane for a waiting ramp car

**The cause** (section 32): the loop puts every car back at the start of the road the moment it leaves the end,
in the lane with the most room, so on some seeds the joined lane is one even stream with no hole the meter may
use. Real traffic arrives in bunches with gaps between them; this loop's does not.

**First design, rejected.** While a ramp car of ours has waited 10 s, cars going back take the other two lanes
until the joined lane's last car is 5.5 s down the road (`rejoin_hole`). On seeds 553 to 616 it gave 62% more
ramp entries (449 to 728) and no run with an empty ramp, but more slowed passes (5 mph or more: 8 to 18) and
ten times the hard braking in the road's first 100 m (344 steps to 3,619). Traced on seed 584 at 81 s: the two
cars sent to the next lane went in 10 to 30 m behind the car before them and so started at 29 to 32 mph; a SUMO
car then put in the joined lane at 54 mph, with 143 m clear ahead, braked at 4.5 m/s^2 for 1.8 s down to 37 mph
beside them. That is SUMO's rule against passing on the right (the car in the right lane may not pass a slower
car in the lane to its left), the rule the user lifted for the benchmark's merge runs on December 2 and which the
live scene still has.

**Second design.** The same hole, but a car is never squeezed in: with `rejoin_hole` set, a main-road car, ours
or SUMO's, goes back only into a lane where it starts at 95% of that lane's pace or more, and never into the lane
that is being kept clear; otherwise it waits off the road, up to 8 s (`_main_place`). Design runs on used seeds
553 to 584 (32 runs an arm):

| Seeds 553 to 584 | Today (2.2 s) | 2.6 s alone | Hole, 2.2 s | Hole and 2.6 s |
|---|---|---|---|---|
| All passes that lost 3 mph or more | 19 | 9 | 11 | 7 |
| All passes that lost 2 mph or more | 48 | 27 | 26 | 20 |
| All passes that lost 5 mph or more | 6 | 6 | 2 | 2 |
| Ramp cars through the merge | 122 | 101 | 205 | 190 |
| Ramp entries | 217 | 176 | 340 | 326 |
| Wait before a ramp entry, mean (longest) | 33.5 s (126) | 43.7 s (142) | 22.1 s (83) | 25.3 s (90) |
| Runs of 32 with no ramp entry | 2 | 4 | 0 | 0 |
| Fewest ramp entries in a run | 0 | 0 | 3 | 3 |

Cars waited off the road for a start 28 car-seconds a run (of about 7,000 car-seconds on the main road); none
reached the 8 s limit. All seven of the hole-and-2.6 s arm's passes that lost 3 mph or more are in a run's first
67 s. The candidate is the hole with the 2.6 s gap: with the hole, the longer gap costs 4% of the ramp entries
(340 to 326), against 19% without it (217 to 176).

**Confirmation of steps 12 and 13, one run on unused seeds 617 to 680** (64 runs an arm; step 12's second set
of unused seeds):

| Seeds 617 to 680 | Today (2.2 s) | 2.6 s alone (step 12) | 2.6 s and the hole (steps 12 and 13) |
|---|---|---|---|
| All passes that lost 3 mph or more | 34 of 2,288 | 19 | 11 of 2,241 (20 seeds lower than today, 3 higher, p under 0.001) |
| SUMO cars' passes that lost 3 mph or more | 21 | 6 | 1 |
| Ramp cars' passes that lost 3 mph or more | 5 | 5 | 1 |
| All passes that lost 2 mph or more | 81 | 44 | 31 (33 seeds lower, 3 higher) |
| All passes that lost 5 mph or more | 8 | 8 | 4 |
| All passes that lost 10 mph or more | 0 | 0 | 0 |
| Ramp cars through the merge | 305 | 235 | 387 |
| Ramp entries | 531 | 418 (21% fewer) | 678 (28% more) |
| Wait before a ramp entry, mean (longest) | 23.9 s (143) | 33.1 s (153) | 23.7 s (90) |
| Runs of 64 with no ramp entry (fewest in a run) | 1 (0) | 3 (0) | 0 (4) |
| Our cars on the road, mean of 24 | 21.0 | 20.3 | 22.0 |
| Mean speed in the merge area | 52.5 mph | 52.8 mph | 52.1 mph |
| Collisions; braking of 3 m/s^2 or more in a measured pass | 0; 0 | 0; 0 | 0; 0 |
| Limit braking of a car of ours | 0 | 0 | 1 |
| Hard braking in the road's first 100 m, SUMO cars (steps) | 179 (221) | 197 (247) | 306 (470) |

**Both validated and adopted** (`rejoin_entry.rear_s` 2.6 and `rejoin_hole` in `traffic/live_loop.SETTINGS`).
Step 12 alone repeats its first result (the follower's easing goes, the ramp runs dry); the hole on top of it
gives the ramp 62% more entries (418 to 678) with no more slowed passes (19 to 11, not a significant fall).
The arm made 7 holes a run and kept cars waiting off the road for a start 20 car-seconds a run; none reached
the 8 s limit.

What the arm did not fix, and one thing it made worse:

- **The first minute.** 10 of its 11 passes that lost 3 mph or more are between 37 and 49 s of a run (the
  other: 3.7 mph at 90 s). Section 34.
- **One limit braking** (seed 666, 33.5 s): a ramp car of ours let in at 23 s reached the point 1.2 s behind a
  main-road car of ours that was easing from 58 to 53 mph, which the meter had counted on holding its speed;
  the environment braked the ramp car for half a second (45 to 41 mph). The same entry in the other two arms
  met a different lane and no braking. A first-minute case too: the car ahead was easing down from a run at
  58 mph.
- **Hard braking where cars re-enter** rises (306 SUMO cars against 179, most for one or two steps of 0.1 s;
  cars braking three steps or more on seeds 553 to 584: 7 to 23). It is outside the measured area (the road's
  first 100 m; the area starts 78 m in). Traced on four cases: each is a SUMO car put back at the lane's pace
  that brakes to the speed of a car 20 to 30 m ahead of it in the lane to its left, 3 mph slower. SUMO's rule
  against passing on the right again. Section 35.

## 34. Step 14: the first minute

**What it is.** Every remaining pass of a car of ours that loses 3 mph or more starts between 37 and 60 s of a
run. They all look alike: a main-road car of ours comes into the merge area at 54 to 60 mph and eases, at 0.3
to 0.6 m/s^2, down to a stream at 46 to 53 mph.

**Why the stream is slower then** (measured, seeds 553 to 584 before step 12): in a run's first 30 s the main
road holds 44 cars and runs at 48 to 51 mph; by 120 s it holds 40 and runs at 54 mph, because four of our cars
are then waiting off the road for the ramp. The scene also starts every car at 27 mph. So the first minute is
the scene's densest and slowest.

**Why our cars arrive fast** (traced, seed 581 under section 32's runs and seeds 658, 666 and 680 under section
33's; the driver's own record of which rule set its acceleration): at the end of the road there is no car
ahead, so a car of ours runs up to 58 to 60 mph before it is taken off; put back at the start, it keeps
gaining for a few seconds (its following rule alone, +1.0 to +1.5 m/s^2 at 51 to 56 mph) and only then eases.
The rule that should hold it to the stream's pace (step 8, `pace_over_m_s`) is switched off whenever the
slowest car in view is under 44.7 mph (`pace_min_m_s`, 20 m/s), and in the first minute one often is. That the
rule was off at those moments is read from the record (the rule in force was the following rule, not the pace
rule); the slow car that switched it off was not looked up case by case.

The lower limit was put there in step 8 for a reason that no longer holds: with the pace rule at every speed,
SUMO's cars cut in ahead of our slower cars at the start (57 limit brakings in the first 30 s of 32 runs). Since
step 11 SUMO's cars in this scene do not change lane for speed.

**The change** (`pace_floor_cap`): under a stream slower than 44.7 mph the car keeps to 45.8 mph (the limit
plus the rule's usual half metre a second) instead of having no pace rule at all. A start from low speed is not
held back: below 45.8 mph the rule only bounds the acceleration.

**Design** (used seeds 617 to 680, against section 33's arm; the first half holds two of the cases, the second
half nine):

| Seeds | Passes of our cars that lost 3 mph or more | 5 mph or more | All passes, 3 mph or more | Limit braking | Ramp entries |
|---|---|---|---|---|---|
| 617 to 648 | 2 to 0 | 0 and 0 | 2 to 1 | 0 and 0 | 369 to 353 |
| 649 to 680 | 8 to 0 (7 seeds lower, none higher) | 4 to 0 | 9 to 2 | 1 to 0 | 309 to 318 |

**Confirmation, one run on unused seeds 681 to 744** (64 runs an arm, against section 33's defaults):

| Seeds 681 to 744 | Defaults after step 13 | With the floor | Seeds lower / higher |
|---|---|---|---|
| All passes that lost 3 mph or more | 12 of 2,198 | 6 of 2,251 | 5 / 2 |
| Our cars' passes that lost 3 mph or more | 6 | 5 | 4 / 2 |
| All passes that lost 5 mph or more | 4 | 1 | 4 / 1 |
| All passes that lost 2 mph or more | 26 | 19 | 11 / 11 |
| Limit braking of a car of ours; our hard-braking steps | 1; 1 | 0; 0 | |
| Ramp entries | 708 | 697 | |

Every count falls, none by enough to tell from chance on these 64 seeds alone (the events are too few: 12 in
64 runs). The floor has no setting that was chosen on any seed, so the 64 design seeds are a fair test of it
too: over all 128 seeds it ran on, passes that lost 3 mph or more go 23 to 9, lower on 15 seeds and higher on
5 (sign test p 0.04), 5 mph or more 8 to 2, limit braking 2 to 0, ramp entries 1,386 to 1,368. **Taken as
validated on the 128 seeds, not on the 64 alone.**

What it leaves (six passes on seeds 681 to 744, five of them between 41 and 43 s): cars of ours that came off
the open end of the road at 56 to 57 mph, went back in at their lane's pace, and eased to a stream at 46 to
53 mph that the floor does not apply to. A start nearer cruising speed was tried through `initial_speed_m_s`
and changed nothing (30 of 32 runs identical): the start speed is set by the cars' spacing at 2.0 s, not by
that setting.

**A second run on unused seeds 745 to 808** (64 runs an arm, both with section 35's re-entry fix on):

| Seeds 745 to 808 | Without the floor | With the floor | Seeds lower / higher |
|---|---|---|---|
| All passes that lost 3 mph or more | 10 of 2,299 | 4 of 2,265 | 6 / 3 |
| Our cars' passes that lost 3 mph or more | 6 | 2 | 5 / 1 |
| All passes that lost 5 mph or more | 5 | 0 | 4 / 0 |
| All passes that lost 10 mph or more | 1 | 0 | |
| Limit braking of a car of ours | 1 | 0 | |
| Ramp entries | 648 | 680 | |

The two unused sets together (128 seeds, 681 to 808): passes that lost 5 mph or more 9 to 1 (8 seeds lower, 1
higher, sign test p 0.04), 3 mph or more 22 to 10 (11 lower, 5 higher, p 0.2), 2 mph or more 46 to 36 (22 and
22: no change), limit braking 2 to 0, ramp entries 1,356 to 1,377. **Validated for the larger slowdowns and
adopted** as driver `rule:hivemind-v20-ramp` (v19-ramp with `pace_floor_cap` on, nothing else), now the live
scene's driver at the zipper merge. It does not change the count of 2 mph easings.

## 35. Step 15: hard braking where cars re-enter the road

**What it is.** SUMO cars brake at 3 to 4.5 m/s^2 for 0.1 to 0.5 s in the road's first 100 m, just after the
loop puts them back: about 3 cars a run before step 13, 5 after it. It is outside the measured merge area and
350 m before the merge, so no count above shows it.

**The cause, measured** (section 33's arm, seeds 617 to 648: all 2,532 SUMO put-backs after 30 s, each with
the nearest car ahead of it in the lane to its left):

| The car ahead in the lane to the left | Put-backs | Braked at 3 m/s^2 or more in the first second |
|---|---|---|
| Within 30 m and slower | 268 | 171 |
| Within 30 m, not slower | 789 | 3 |
| 30 m or more ahead | 556 | 1 |
| No lane to the left (the left lane) | 919 | 0 |

SUMO's drivers may not pass on the right above 37 mph, so a car put back faster than a near car in the lane to
its left is braked to about that car's speed (four cases traced: 50 to 47 mph beside cars at 47 mph).

**Three fixes tried on used seeds 617 to 648** (32 runs each, against section 33's arm):

| Seeds 617 to 648 | Section 33's arm | Passing on the right allowed | Wait for both lanes | Start at the neighbour's speed |
|---|---|---|---|---|
| SUMO cars braking at re-entry (steps) | 175 (276) | 0 | 3 (13) | 0 |
| All passes that lost 3 mph or more | 2 | 8 | 9 | 2 |
| All passes that lost 2 mph or more | 11 | 56 | 22 | 15 |
| Ramp entries | 369 | 308 | 348 | 368 |
| Cars waiting off the road for a start, car-seconds a run | 23 | | 90 | |

- *Passing on the right allowed* (SUMO's `--lanechange.overtake-right`, the option the user adopted for the
  benchmark's merge runs on December 2): the braking goes, but SUMO's cars then run 2 mph faster, more of them
  ease off after the merge, and the ramp gets 17% fewer entries. Not taken for this scene.
- *Wait for both lanes* (a car goes back only where it could also follow the left lane's last car): it works,
  at four times the waiting and 6% fewer ramp entries, with more slowed passes. Not taken.
- *Start at the neighbour's speed* (`rejoin_beside` 35 m): one of SUMO's cars put back within 35 m behind a
  slower car in the lane to its left starts at that car's speed, which is the speed SUMO brakes it to within
  0.3 s today. The braking goes and nothing else moves. The candidate.

**Confirmation, one run on unused seeds 745 to 808** (64 runs an arm, against section 33's defaults):

| Seeds 745 to 808 | Defaults after step 13 | Start at the neighbour's speed | Seeds lower / higher |
|---|---|---|---|
| SUMO cars braking at 3 m/s^2 or more at re-entry (steps) | 371 (587) | 0 | |
| Braking at 3 m/s^2 or more anywhere after 30 s, any car | the 587 steps above | none | |
| All passes that lost 3 mph or more | 14 of 2,333 | 10 of 2,299 | 3 / 0 |
| All passes that lost 2 mph or more | 28 | 20 | 5 / 2 |
| Ramp entries; mean wait | 657; 25.3 s | 648; 25.4 s | |
| Mean speed through the area | 51.2 mph | 51.2 mph | |

**Validated and adopted** (`rejoin_beside` 35 m is the default). The small rise in 2 mph easings on the design
seeds (11 to 15) did not repeat.

## 36. What was read for sections 32 to 35

Only the abstracts of these two were read (the full texts could not be opened here), so nothing beyond the
abstracts is claimed.

- **Human drivers: headways are spread, not even.** Bham and Ancha, "Statistical Models for Preferred Time
  Headway and Time Headway of Drivers in Steady State Car-Following" (ASCE, Applications of Advanced Technology
  in Transportation, 2006): on FHWA aerial data from four freeway sites, one of them a ramp merge, time headways
  in steady following fit a shifted lognormal distribution (shifts of 0.21 and 0.26 s). A lognormal stream has
  short and long headways side by side; this scene's loop, which puts each car back where there is most room,
  made a stream with nearly none of the long ones (section 32: on seed 554 the joined lane's headways had a
  median of 2.1 s, none under 1.8 s, two of 3.7 s or more and not one of 4.1 s in 150 s). Step 13's holes put some back. The abstract
  gives no share of long headways, so how many holes a real lane at this flow would offer is not known from it.
- **Automated vehicles: the main line makes the gap.** Zhu, Tasic and Qu, "Improving Freeway Merging Efficiency
  via Flow-Level Coordination of Connected and Autonomous Vehicles" (arXiv 2108.01875, 2021): main-line
  vehicles "proactively decelerate to create large merging gaps" matched to ramp platoons in size, speed and
  arrival time; the abstract reports higher merging throughput and no numbers. This scene's holes are made
  where traffic enters the road, not by slowing cars on it, for two reasons already measured here: sb1 is
  412 m, where a car easing 3 mph opens about 23 m (arithmetic), and the earlier cooperative driver's helpers
  lost more time than the ramp cars gained (plan v02, v06). Slowing main-line cars to open a gap would also be
  a slowdown by this note's own measure.

SUMO's rule against passing on the right (sections 33 and 35) is from this project's own record of SUMO 1.27.1's
source (`MSAbstractLaneChangeModel::avoidOvertakeRight`, plan v17), and from the measurement in section 35.

## 37. Where it stands after step 15

All SUMO, kinematic, 1,500 cars, 24 of them ours, 180 s a run, the first 30 s left out. The scene as committed:
driver v20-ramp, 2.6 s behind the ramp car, the hole in the joined lane, the re-entry speed rule.

**Against the same road with no merge, on unused seeds 745 to 808** (64 runs each; the no-merge runs have none
of our cars, so no car uses the ramp, and run with today's settings):

| Seeds 745 to 808 | No merge | With the merge | Seeds where the merge is lower / higher |
|---|---|---|---|
| Passes through the merge area | 2,524 | 2,265 | |
| Lost 2 mph or more | 38 | 17 | 20 / 9 |
| Lost 3 mph or more | 11 | 4 | 8 / 3 |
| Lost 5 mph or more | 0 | 0 | |
| Largest loss | 4.7 mph | 3.8 mph | |
| Braking of 3 m/s^2 or more, any car, after 30 s | none | none | |
| Mean speed through the area | 50.0 mph | 51.0 mph | |
| Collisions | 0 | 0 | |

By this measure the merge adds no slowdown to the road: the easings of 2 to 4 mph that remain are fewer with
the merge than without it, and nine of the eleven without it are SUMO's own cars settling 220 to 250 m after
the point in a run's first minute. The four passes of 3 mph or more that remain with the merge: two cars of ours easing 57
to 53 mph at 39 s on seed 751, and two of SUMO's cars easing 3.2 and 3.3 mph.

**Against where this note started, on seeds 89 to 104** (16 runs; these seeds were used to design the first
steps, so this row is a description, not a test):

| Seeds 89 to 104 | Driver v16-ramp, as it was | Now |
|---|---|---|
| Passes that lost 10 mph or more | 370 of 669 | 0 of 576 |
| Passes that lost 5 mph or more | 513 | 0 |
| Passes that lost 3 mph or more | 558 | 1 (3.3 mph) |
| Passes that lost 2 mph or more | 591 | 10 |
| Braking of 3 m/s^2 or more after 30 s (steps, all cars) | 3,480 | none |
| Mean speed through the area | 45.3 mph | 50.9 mph |
| A ramp car's speed at the merge point | 35.9 mph | 45.6 mph |
| Collisions | 0 | 0 |

**What it costs.** Fewer cars use the ramp and they wait for it: on seeds 745 to 808 a car of ours waits 24.7 s
on average before a ramp entry (90% under 47 s, longest 100 s), 680 entries in 64 runs, no run with fewer than
7; on seeds 89 to 104 the ramp carries 86 passes against 129 at the start (a third fewer) and the area 576
against 669. The waiting is off the road, in the loop that puts cars back; a real ramp would hold that queue on
the ramp, as a ramp meter does. Main-road cars wait off the road for a start about 31 car-seconds a run.

**What is not shown by this.** One corridor (Adams), one traffic level (1,500 cars), one share of our cars (24),
SUMO only: no physics run, no benchmark row, no other ramp. The first 30 s of a run are left out of every count.
The no-merge road carries 11% more passes through the area than the merge scene, because about two of our 24
cars are off the road waiting at any time.

**The visual check.** `outputs/live-loop/slowdown-clips/merge-before-after-seed93-7.mp4` (30 s, seed 93,
simulated time 1:12 to 1:42, the merge view; a SUMO run drawn in Isaac, kinematic): the driver as this note
found it above, today's scene below, each over a chart of every car's speed through the merge area from the
same run's trace. In that window seven cars go under 30 mph above and none below; below, every trace stays
between 44 and 56 mph. The stills were looked at before it was sent. Later in the same run (1:41 to 1:50) four
cars ease 2 to 3 mph; the window does not show them.

## 38. The papers again, this time from their full texts

Section 36 rested on two abstracts. The papers below were then read from their full texts (PDF text extracted;
figures not seen, some table labels lost). "Full" means the whole text was read, "part" that the passages on
merging were. The lines marked *checked* were compared with the extracted text a second time; the others are
one reading. Not opened, so not used: Laval and Leclercq (2008), Daamen, Loot and Hoogendoorn (2010), Marczak,
Daamen and Buisson (2013), Ntousakis, Nikolos and Papageorgiou (2016), Scarinci, Hegyi and Heydecker (2017);
Bham and Ancha (2006) remains abstract only.

**Human drivers**

- van Beinum, Farah, Wegman and Hoogendoorn, "Driving behaviour at motorway ramps and weaving segments based
  on empirical trajectory data", Transportation Research Part C 92 (2018), accepted manuscript, TU Delft
  repository (full). Helicopter video of Dutch ramps with acceleration lanes of 300 to 340 m in free flow.
  Merging cars enter at about the stream's speed. The speed and headway of the main-road car behind a merging
  car do not differ significantly between 10 s before the merge and the merge itself (Table 6; *checked*: "no
  cooperative behaviour" is the paper's reading). Accepted gaps average about 4 s at the busier site. The
  merging car's own headway grows over the next 10 s (relaxation).
- Kou and Machemehl, "Modeling Driver Behavior During Merge Maneuvers", SWUTC/98/472840-00064-1 (1997)
  (part). A site with a short acceleration lane (about 300 ft): the mean lag gap accepted is 2.2 s, few ramp
  cars merge more than 5 mph off their neighbours' speed, and the main-road car behind slows more than the
  ramp car does.
- Schakel, Knoop and van Arem, "LMRS: an Integrated Lane Change Model with Relaxation and Synchronization"
  (TRB 2012 version, TU Delft repository) (part), and Keane and Gao, arXiv 1904.08395 (part): after a merge
  the short headway relaxes back over 20 to 30 s (*checked* in LMRS: other studies' estimates of 20 to 30 s).

**Ramp metering**

- Cassidy and Rudjanakanoknad, "Increasing Capacity of an Isolated Merge by Metering its On-Ramp" (UCTC
  working paper, 2004; Transportation Research Part B 39, 2005) (full). I-805, San Diego: a queue forms in the
  shoulder lane at the merge, lane changes away from it rise, and outflow drops about 12%. Holding the ramp
  back restored the higher outflow, never for more than 13 minutes, and holding it back too far starved the
  merge (outflow down to 8,400 veh/h); the authors warn against over-controlling a merge (*checked*).
- Cambridge Systematics, "Twin Cities Ramp Meter Evaluation", executive summary (2001) (part): with the
  meters on, the average wait at a metered ramp was 2.3 minutes in the peak; with them off, peak throughput
  fell 14% and freeway speeds about 7 mph.

**Automated vehicles**

- Zhu, Tasic and Qu, arXiv 2108.01875 (full). All vehicles automated and connected, one main lane, a 240 m
  acceleration lane, VISSIM. A main-line car slows early to open one large gap; ramp cars wait, form a platoon
  and arrive at the merge at the main line's speed. With the scheme the main line still carries 0.8 to 5.3 s
  of delay a vehicle (1.0 to 236 s without), and at low volumes the ramp's delay rises (15.7 to 21.5 s at
  1,600 and 300 veh/h), so the authors would switch it on only above a volume (Table VI; *checked*).
- Rios-Torres and Malikopoulos, "Automated and Cooperative Vehicle Merging at Highway On-Ramps", IEEE T-ITS
  18(4), 2017 (full), and their survey of the same year (part). A central controller gives every car on both
  roads an acceleration profile over a 400 m zone at 13.4 m/s (30 mph); main-road cars are sped up and slowed
  in every case shown, and at 29 m/s the zone had to be 1,200 m. Ramp cars that arrive slower are brought to
  the main road's speed before the merge.

**What this says about the scene.**

1. No paper read shows a merge with no adjustment at all on the main road. The human data show changes too
   small to tell from none when the ramp car enters at the stream's speed off a 300 m lane; the automated
   schemes remove the speed difference with distance (240 m of lane, or a 400 to 1,200 m control zone) and
   still leave the main line a second or more of delay. The no-merge road is therefore the level to compare
   with, not zero (section 37).
2. This scene's ramp car enters 9 to 10 mph under the stream with 9 m between the ramp's end and the merge
   point. Both the human data (few merges more than 5 mph off) and the automated schemes treat that as
   something to remove before the merge. Here it cannot be removed by driving: the ramp's 45 mph limit and
   its length are the model's and the user's (the acceleration-lane track was stopped on December 1). The
   steps above work round it with a longer hole (2.6 s) behind the ramp car.
3. The meter's cost has the sign the papers give it, and less of it: a mean wait of about 25 s against the
   Twin Cities' 2.3 minutes, with the same warning from Cassidy and Rudjanakanoknad that a merge held back
   too far is starved (this scene's ramp carries about a third fewer cars than at the start of this note).
   No paper read tests a meter that releases a car only into a hole that already exists, so there is no
   direct figure to compare the wait with.

## 39. Step 16: what is left, traced, and two more fixes that did not work

**Every pass that still loses 2 mph or more, traced** (unused seeds 745 to 808; for each, the car ahead of it
in its lane when it began to ease):

| What was ahead when the car began to ease | With the merge (17 passes) | No merge (38 passes) |
|---|---|---|
| The same car as 3 s earlier, 50 to 135 m ahead, slower | 11 | 32 |
| The same car as 3 s earlier, not slower | 5 | 2 |
| No car within 200 m | 1 | 3 |
| A car that had just come in ahead (ramp, lane change, put back) | 0 | 1 |

By time, with the merge: 7 in the first minute, 5 between 60 and 90 s, 5 later; without it 20, 4 and 14. By
car, with the merge: 6 of our main-road cars, 1 ramp car, 10 of SUMO's (3 of them behind a car of ours). None
began with a car coming in ahead from the ramp. What is left is cars closing slowly on a slower car in their
own lane, at 0.1 to 0.3 m/s^2 over 10 to 20 s, with or without a merge.

**Why the first minute has more.** Every car starts at 25 mph (the start speed the cars' spacing makes safe);
the stream is at 49.5 mph at 30 s, when counting starts, and 52 mph by 60 to 90 s (16 runs measured).

**Two fixes tried on the used seeds 745 to 808, neither taken:**

- *Re-entry no faster than the lane's last car* (a car goes back no faster than the last car of its lane when
  that car is within 150 m, not at the lane's mean speed): passes that lost 2 mph or more 17 to 14 with the
  merge (10 seeds lower, 8 higher) and 38 to 44 with no merge (14 and 14); 2% fewer ramp entries. No effect.
  The easing is not the speed a car goes back at; SUMO's cars differ in the speed and gap they want, and the
  faster one closes on the slower.
- *A faster, evenly spaced start* (every place used, so the smallest gap and the start speed are larger):
  SUMO refused the start at every speed tried, 14 to 22 m/s ("Controlled spawn timeout"). Not pursued: the
  road holds about 50 cars at 45 to 51 m apart, so by arithmetic (not run) the fastest safe start would be
  about 40 mph, not the stream's 52.

Both were removed from the code. **Where that leaves it:** on these seeds 0.75% of passes ease 2 mph or more
with the merge and 1.5% without; none eases 5. The papers of section 38 give no case of a merge with none.
Taking the count to nothing would mean making SUMO's own drivers identical (one speed, one gap), which would
remove the traffic's variety and is not a property of the merge; or an acceleration lane and a ramp limit
equal to the stream's speed, which are the user's decisions and outside this note.

**The visual pass.** Looked at before anything was sent, all SUMO runs drawn in Isaac (kinematic):

- `speeds-all-runs-7.png`: every pass's speed against distance to the merge point, three panels: the driver
  this note started with (16 runs, speeds down to 0), the scene now on the 64 unused seeds (a band from 43 to
  60 mph, ramp cars joining at 45), the same road with no merge (46 to 55 mph).
- `run-sheet-s93-7.jpg`, `run-sheet-s751-7.jpg`: a still every 10 s of the whole run on seeds 93 and 751, 0:50
  to 3:00. No queue on the ramp or in the joined lane in any still.
- `merge-largest-left-seed751-7.mp4`: 30 s round the largest slowdown left (three of our cars ease 2 to 4 mph,
  57 to 53, at 0:32 to 0:39 on seed 751).
- `merge-before-after-seed93-7.mp4` (section 37).

All in `outputs/live-loop/slowdown-clips/` (untracked).

## 40. Step 17 (not taken), and the same scene with more cars

**Step 17, not taken.** Our cars leave the open end of the road at 60 mph (median 59.8 over 1,299 laps, 16
runs: nothing is in view ahead there) and go back at the joined lane's mean speed, 52 mph in the median but
56 mph or more one time in ten, when their own pace rule then eases them to the slowest car in view. A variant
put a car of ours back no faster than that rule would hold it (the lane's slowest car plus the margin). On the
used seeds 745 to 808: passes that lost 2 mph or more 17 to 16 (11 seeds lower, 10 higher), our cars' 7 to 6.
No effect; removed. Three different re-entry rules (section 39's and this one) leave the same 14 to 17 small
easings in 64 runs, each time on different cars: that count is the scene's noise, not one cause left to fix.

**More cars** (the user: "does this still hold up with higher voluem of vehicles on the simulation?"). The
committed build, nothing tuned, on unused seeds 809 to 824 (16 runs a level, with the merge and with none of
our cars), against the 1,500-car level of section 37 (64 runs, seeds 745 to 808, so not like for like in run
count):

| Cars in the whole model | 1,500 (64 runs) | 1,750 | 2,000 | 2,500 |
|---|---|---|---|---|
| Cars on this road at 120 s, merge / no merge | 43 / 50 | 45 / 53 | 50 / 56 | 57 / 60 |
| Passes that lost 2 mph or more, merge / no merge | 17 / 38 | 1 / 23 | 6 / 23 | 53 / 40 |
| Passes that lost 3 mph or more, merge / no merge | 4 / 11 | 1 / 8 | 1 / 5 | 27 / 17 |
| Passes that lost 5 mph or more, merge / no merge | 0 / 0 | 0 / 1 | 1 / 0 | 9 / 2 |
| Largest loss with the merge | 3.8 mph | 3.1 | 5.3 | 8.4 |
| Lowest speed in the area with the merge | 43 mph | 42 | 41 | 35 |
| Collisions | 0 | 0 | 0 | 0 |
| Ramp entries a run; mean wait before one | 10.6; 25 s | 10.0; 32 s | 8.8; 34 s | 6.3; 49 s |
| Main-road cars waiting off the road for a start, car-seconds a run | 31 | 61 | 196 | 524 |
| Main-road cars let in after the 8 s limit | 0 | 0 | 87 | 423 |

- **To 2,000 cars it holds:** the merge stays under the no-merge road's count, nothing under 41 mph, no
  collision. One SUMO car lost 5.3 mph, 230 m after the point, at 2,000.
- **At 2,500 it does not:** the merge is above the no-merge road (53 against 40 passes at 2 mph or more, 9
  against 2 at 5), down to 35 mph. Still no pass loses 10 mph and none goes under 30.
- **How it holds, and what gives first.** More cars in the model put only a few more on this road (50 to 60 at
  2 minutes). **Corrected December 8:** this first said "the rest wait off the road". They do not: the scene is two
  SUMO runs that exchange no cars (`traffic/la_live.LaPolicyLoop`), and the corridor run gets only its share of
  the total by lane length; the other cars drive in the background run on the rest of the model. So this test
  raised the load on the merge stretch by about 12% (2,000) and 20% (2,500), not by a third and two thirds. Some
  of the corridor's own cars do wait off the road for a start at the lane's pace, and for the ramp. That waiting is what
  rises (31 to 524 car-seconds a run, the ramp wait 25 to 49 s, ramp entries down 40%), and from 2,000 cars the
  8 s limit lets cars in at a slower start (87, then 423): those slower starts are where the slowdowns at 2,500
  come from (inferred from the counts, not traced). In a real road that queue would stand on the road upstream
  and on the ramp.

Seeds 809 to 824 are now used.

## 41. The other three ramps: the result is not general yet

The user: "make sure to check other ramps too. make sure the policy isn't just adapting to one merge". Every step
of this note was designed and confirmed on the Adams on-ramp alone. The LA model has three more on-ramp corridors
in the live scene (`traffic/la_live.CORRIDORS`): the centre ramp onto I-10 westbound, the Pasadena ramp onto CA-110
northbound, and the NW loop onto I-10 eastbound. None had been run in this work.

**Runs.** Unused seeds 825 to 840, 16 runs a ramp, 1,500 cars, 24 ours, 180 s, SUMO (kinematic). Three arms: the
code before this work (`ce1d279`, driver v16-ramp; its eight changed source files loaded over today's tree, which
reproduces the saved run `confirm1:base-s93` row for row), today's build (`c64b6db`, nothing tuned), and today's
build with none of our cars (no merge). `LaPolicyLoop(corridor=...)` picks the ramp; the measure's lane lengths and
conflict point are read from each corridor's network. The NW loop is short (132 m of main road and a 37 m ramp
before the merge), so its area is 130 m of main road and 40 m of ramp before the point, not 300 and 180.

| | Adams | Centre | Pasadena | NW loop |
|---|---|---|---|---|
| Ramp length; conflict point before the shared lane | 193 m; 34 m | 177 m; 35 m | 359 m; 16 m | 37 m; 17 m |
| Passes losing 2 mph or more: before / now / no merge | 596 of 680 / 10 of 546 / 8 of 627 | 554 of 727 / 16 of 576 / 5 of 502 | 560 of 636 / 322 of 499 / 4 of 497 | 673 of 746 / 397 of 663 / 0 of 696 |
| 5 mph or more | 506 / 0 / 0 | 404 / 0 / 0 | 415 / 168 / 0 | 499 / 17 / 0 |
| 10 mph or more | 372 / 0 / 0 | 212 / 0 / 0 | 284 / 102 / 0 | 375 / 1 / 0 |
| Largest loss, mph | 58.9 / 3.5 / 3.2 | 60.0 / 4.0 / 2.8 | 49.6 / 48.2 / 3.7 | 43.8 / 10.9 / 1.6 |
| Lowest speed in the area, mph | 0 / 43 / 46 | 0 / 44 / 49 | 7 / 5 / 48 | 0 / 26 / 45 |
| Steps braking 3 m/s² or more | 2,769 / 0 / 0 | 1,851 / 0 / 0 | 2,645 / 526 / 0 | 4,582 / 18 / 0 |
| Collisions | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 10 / 0 / 0 |
| Ramp car's speed at the point, mph: before / now | 38 / 45 | 42 / 46 | 38 / 40 | 22 / 32 |
| Runs where the merge has more 2 mph passes than no merge (of 16) | 5 (lower on 4) | 8 (lower on 2) | 16 | 16 |

- **Every ramp is better than before the work** (lower on all 16 seeds at each ramp), and the NW loop's 10
  collisions are gone.
- **Adams and the centre ramp hold.** Centre, never tuned, has no pass losing 5 mph and no braking of 3 m/s²;
  it is a little above its no-merge road (16 against 5 at 2 mph, 3 against 0 at 3 mph, worst 4.0).
- **Pasadena and the NW loop do not.** Pasadena still has queues (102 passes lose 10 mph or more, down to
  5 mph). On the NW loop 6 passes in 10 lose 2 mph or more, almost all 3 to 5 mph.

**Causes, measured on these runs.**

- **Pasadena: the ramp meter cannot see the cars the ramp car will meet.** The ramp trip takes 25.2 s (9.9 s at
  Adams). In that time the joined lane's cars cover 547 m, and the corridor has 439 m of main road before the
  point: the car a ramp car will meet is not on the road yet when the meter decides. The meter priced 234 of 240
  entries at 0, the mean wait was 0.6 s (24 s at Adams), and no hole was made (130 at Adams). Ramp cars went out
  4 s apart and sorted the merge out at the point: 224 of the 322 slowing passes are at the point; 21 of 131
  ramp cars went under 30 mph on the ramp. The ramp car also starts at 29 mph there (45 at Adams).
- **NW loop: our own main-road cars ease before the point.** 395 of the 397 slowing passes are our main-road
  cars, 376 of them before the point, and the driver term in force was the free-road term (185 of 194 on the
  eight runs read), not the car ahead or the ramp. Which speed target it is easing to was not pinned down. The
  ramp car there starts at 30 mph and is at 32 mph at the point, 13 mph under the joined lane, on a 37 m ramp.
- **Centre:** 16 passes, 11 of them after the point, SUMO's and ours about equally; not traced further.

Nothing was changed. Seeds 825 to 840 are now used on all four ramps.
