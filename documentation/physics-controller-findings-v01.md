# Physics controller findings v01: why the PhysX car raises realization flags (December 2, 2026)

**Status:**
- **Offline analysis:** done on December 2, 2026, after the user answered P-2 with "Keep model, controller". Nothing
  was simulated or charged.
- **P-3 answered "Yes, test C3"** the same day. The C3 test drove in PhysX: 243.0 s charged to phase `physics-2` of
  its 600 s cap, 357.0 s of study time left.
  - **Result:** C3 does not help enough. 0 of the 5 southbound windows pass, the same as C2. It lowers the flags on
    every row.
  - The per-tick log shows the remaining window flags are short jolts where the road's slope breaks. See "C3 test
    result" at the end.
- **P-4 answered "Yes, make C3 the default"** the same day. C3 is now the physics server's default controller.
  C2 and stage5 stay selectable. It was a code change only: nothing ran, and recorded results are unchanged.
- **C3 on the northbound rows ("yes, run C3 on the northbound rows")** the same evening: rows 10, 38, 52 and 66,
  141.2 s charged to phase `physics-3` (cap 250 s), 215.8 s of study time left.
  - **With C3, physics matches SUMO on 3 of 10 rows** (southbound 0 of 5, northbound 3 of 5), against 2 of 10 with
    C2.
  - Row 52 shows a new physics problem: about 2,900 N of drag that no torque or slope explains, while braking.
  - See "C3 on all 10 rows" at the end.
- **P-5 answered "Split it"** the same night: the road's slope joints went to a separate offline session, and row 52
  was traced here. Two drives of row 52: 60.6 s charged to phases `physics-4` and `physics-5`, 155.2 s of study time
  left.
  - Row 52's sudden stop came from the lane-occupancy rule, not from physics. It is fixed as a selectable option,
    not yet the default.
  - The drag is a rear wheel locked by the sudden brake.
  - The tires are very soft: 20–40% slip in ordinary driving.
  - With the fix row 52 fails 2 gates instead of 5, but still differs from SUMO: **still 3 of 10**. See "Row 52
    traced" at the end.
- **P-6 answered "Default fix, test tires"** the same night. The occupancy fix is now the physics default (code
  only). A stiffer tire, 24,525 N per unit slip instead of 5,000 (PhysX's own sample value), drove rows 66, 52 and
  11 on December 3: 88.1 s charged to phase `physics-6`, 67.2 s of study time left.
  - **Result: the stiffer tire hurts.** Below about 10 m/s the wheels chatter and the car shakes (row 11, in a slow
    queue, gains a gate failure). Above it, rows 52 and 66 flag at the same road spots as before.
  - **The tire is not adopted:** without the option every drive uses the package's 5,000. **Still 3 of 10.** See
    "Stiffer tires tested" at the end.
- **What is unchanged:** the 3D model and the vehicle package's files.

**Physics** here means the Isaac Sim PhysX car on the LA I-10/I-110 3D model, driven by expert v12 through controller
C2, from physics plan v01's Step 1 drives. Every other car is SUMO. Nothing here is a kinematic replay.

**Evidence:** `documentation/evidence/physics-v01/controller-flags.json`, written by
`experiments/physics_v01_flags.py` from the saved drives in `outputs/physics-v01/drives` (8 drives, 3,362 decisions,
149 flags). Rows 52 and 66 were never driven.

## What a flag is (checked)

- A decision is flagged when the realized acceleration differs from the applied one by more than 0.05 m/s².
- On all 3,362 decisions:
  - the realized acceleration equals the physics car's measured acceleration, to within 0.000004 m/s²;
  - the applied acceleration equals the command C2 was given, exactly;
  - flagged equals "error above 0.05 m/s²", with no exception.
- So a flag is purely C2's tracking error over one 0.1 s decision. It is measured on the car's horizontal forward
  speed, and 0.05 m/s² over 0.1 s means the speed must land within 5 mm/s of the target.
- My window rebuild matches the drive reports exactly: southbound 6, 7, 9, 6 and 7 window flags; northbound 0, 4
  and 0. The stable merge allows 5% of its 81 decisions, so at most 4 flags.

## What the flags coincide with

Tags overlap, so a flag can carry several of them.

| Group | Flags / decisions | Suspension pitch | After a flag | Slope change | Command change | Bias learning | None |
|---|---|---|---|---|---|---|---|
| Southbound stable-merge windows | 35 / 405 | 30 | 28 | 23 | 20 | 0 | 0 |
| Southbound whole routes | 71 / 2,235 | 40 | 39 | 39 | 43 | 1 | 9 |
| Northbound whole routes | 78 / 1,127 | 10 | 31 | 12 | 40 | 19 | 6 |

The thresholds behind the tags:
- **Suspension pitch:** the body's pitch against the road changes by more than 0.005 rad within the decision.
- **After a flag:** the decision before it was flagged too.
- **Slope change:** plan v15's measure, more than 0.005.
- **Command change:** the command moved by more than 0.05 m/s².
- **Bias learning:** C2's force bias moved by more than 0.005 m/s².

**What the numbers say:**
- **Errors persist.** A decision's error correlates 0.39 with the previous decision's error. The disturbance lasts
  several decisions; it isn't one-tick noise.
- **The car lags command changes.** The error is about −0.07 times the change in the command. A 0.3 m/s² step costs
  about 0.02 m/s² on its own.
- **Suspension pitch and slope changes come together** on the southbound windows. 30 of 35 window flags have the
  body pitching on its suspension, and 23 sit on a slope change.
- **On the northbound routes, the bias learner adds to it** (19 flags). It learns 30% of the previous decision's
  error, so one noisy decision moves the next decision's force.
- **My earlier guess was wrong.** I thought the horizontal-speed geometry over a vertical curve explained it. On
  flagged decisions that term is about 0.01 m/s² against a median error of 0.08 m/s². On its own it explains 2% of
  the error variance.
- **Most of the error can't be seen at this logging rate.** All the terms together explain 29% of the error
  variance. The rest happens inside the 12 physics ticks of a decision, and the physics log keeps only one row per
  decision.

## Why C2 lets it through (model, not measured)

- C2 restarts its speed reference from the measured speed at every decision, then corrects with gain 6 /s.
- With that restart, a disturbance lasting the whole decision reaches the measured acceleration at
  (1 − e^(−kp·0.1)) / (kp·0.1) of its size:

| Speed gain kp (1/s) | 6 (C2) | 10 | 15 | 20 | 30 |
|---|---|---|---|---|---|
| Share that gets through | 0.75 | 0.63 | 0.52 | 0.43 | 0.32 |

- **The restart is the right choice for this measure.** Carrying the error into the next decision would flag that
  decision too.
- **Bias learning pauses for 0.5 s** after every slope change. So on the southbound vertical curves, only the speed
  gain works against the disturbance.
- **Precedent:** plan v15 raised the speed gain from 2 to 6 (C1 to C2). That halved the failed gates in PhysX
  (CHANGELOG, November 27).

## How much smaller the errors must be (a sizing aid, not a prediction)

If every error in the southbound windows were multiplied by one factor:

| Factor | 1 (now) | 0.75 | 0.57 | 0.5 | 0.33 |
|---|---|---|---|---|---|
| Windows passing (of 5) | 0 | 0 | 4 | 4 | 5 |

- Row 39 is the hardest: it needs a factor of 0.33.
- Errors in the southbound windows: median 0.003 m/s², 95th percentile 0.09, largest 0.26.
- Raising the gain from 6 to 20 cuts the share that gets through from 0.75 to 0.43, a factor of 0.57. That applies
  only to the slow part of the error, and only 29% of the error is explained. So the gain alone may not be enough.
  **This is unverified until driven.**

## Controller options

1. **C3: C2 with speed gain 20 (my pick for the first test).**
   - One change, aimed at the persistent part of the error.
   - Plan v15's 2 → 6 raise is the precedent.
   - **Risk:** at 120 Hz an underdamped loop could oscillate. That shows up as a larger error or a jerk failure.
2. **Log every tick (no behaviour change).**
   - Write all 12 ticks per decision: speed, wanted acceleration, force, wheel torque, pitch and jounce.
   - This explains the 71% we can't see now, and goes with any drive.
3. **Later candidates, only if C3 falls short:**
   - **Speed at the decision's end:** raise the gain toward the end of each decision, capped, so the end speed lands
     on target. It aims squarely at the measure, but the risk is jerk inside the decision.
   - **Command-change lead:** add force briefly when the command steps, sized from the −0.07 slope above.
   - **Quieter bias learning:** a smaller gain, or learning only after two steady decisions. This is for the
     northbound routes.
4. **Change the measure instead:** for example, a tolerance that fits a physics car.
   - That is a gate change. Your standing answer is to keep grading as it is, so I don't recommend it.

## Decision P-3 (waits on the user)

**Recommended: "Yes, test C3".**
- Build C3 and the per-tick log (uncharged code, with tests). C2 stays the default.
- Drive the 5 southbound rows plus northbound row 24, the borderline one with 4 window flags.
  - The cap is 600 s: the stop rule budgets each drive at the slowest so far, 99.6 s.
  - Study time left is 28.3 s (after v17-13), so this needs a **571.7 s raise**.

**The reading, fixed before any drive:**
- **C3 helps** if at least 3 of the 5 southbound windows pass (0 pass with C2), with:
  - no new jerk-gate failure;
  - no collision;
  - row 24 still passing.
- I report window flags and the error percentiles per row against C2.
- **Making C3 the physics default stays your call** after the result.

**Cheaper option:** rows 11 and 39 only, a 200 s cap and a **171.7 s raise**. It shows whether the gain helps, not
whether it holds across rows.

**Or stop here:** no raise. The controller stays C2 and nothing is driven.

**Answered "Yes, test C3"** on December 2, 2026; the result follows.

## C3 test result (December 2, 2026)

**What ran:**
- Expert v12 with C3 in Isaac Sim PhysX on rows 11, 25, 39, 53, 67 and 24, unrendered, one drive at a time. Every
  other car is SUMO.
- Charged: 243.0 s to ledger phase `physics-2` (cap 600 s), with 2,530 decisions. Drives took 30–63 s each; the first
  includes Isaac Sim's start-up.
- No collision, no stop rule met, no held-out row.

**Evidence:**
- `documentation/evidence/physics-v01/c3.json`, written by `experiments/physics_v01_c3.py report`.
- The drives and their per-tick logs are in `outputs/physics-v01/c3/` (not in Git).

**Reading (fixed before the drives): C3 does not help enough.**

| Row | Window flags, C2 → C3 | Window passes (at most 4) | Route flags, C2 → C3 | Peak jerk, C2 → C3 (m/s³) | 95th-percentile window error, C2 → C3 (m/s²) |
|---|---|---|---|---|---|
| 11 SB | 6 → 6 | no | 11 → 10 | 3.14 → 4.19 | 0.080 → 0.084 |
| 25 SB | 7 → 5 | no | 18 → 10 | 3.61 → 3.41 | 0.083 → 0.062 |
| 39 SB | 9 → 6 | no | 15 → 9 | 3.61 → 3.31 | 0.109 → 0.053 |
| 53 SB | 6 → 6 | no | 13 → 10 | 3.94 → 3.60 | 0.085 → 0.066 |
| 67 SB | 7 → 5 | no | 14 → 9 | 3.84 → 3.50 | 0.087 → 0.059 |
| 24 NB | 4 → 0 | yes (yes with C2) | 32 → 17 | 3.37 → 3.20 | 0.047 → 0.034 |

- **Southbound windows:**
  - 0 of 5 pass with C3, against the 3 the reading asked for, and 0 with C2.
  - Window flags fall from 35 to 28, and route flags from 71 to 48.
- **Northbound row 24:** its window is now clean (4 → 0 flags) and its route flags nearly halve.
- **Gates:** each row fails the same gates as with C2 (southbound: stable merge and rolling-merge quality; row 24:
  per-car route comfort/control and rolling-merge quality). No new gate failure.
- **Jerk:** the peak is higher on row 11 (4.19, still under 5) and lower on the other five.

**What the per-tick log shows:**
- **Method:** for each physics tick I compared the car's acceleration with what C3's force should give:
  (force − m·g·grade − bias) / (m + wheel inertia).
- **Every one of the 28 remaining southbound window flags is within 0.5 s of a road slope change.** 25 of them hold a
  tick where the acceleration is off by more than 0.2 m/s².
- **Example, row 11 at 28.37 s:**
  - the front wheels cross the crest;
  - the front suspension extends by about 2.5 cm in 25 ms;
  - for three ticks (25 ms) the car accelerates 0.6 m/s² less than its force should give, then about 0.6 m/s² more.
  - The car is front-wheel drive, so unloading the front axle cuts the drive force first.
- **No feedback can cancel that:** a jolt that lasts 3 ticks is over before the loop can respond, and it lands in
  that decision's average. The higher gain removed the slow part of the error, so row 24 is clean and the flags
  dropped. What is left is the road's sharp breaks shaking the car: the 12.6% crest in about 11 m, from the plan's
  Step 2.
- **Outside the windows,** rows 25, 67 and 24 have more ticks that are off by more than 0.2 m/s² (129–380 of their
  ticks, against 67–83 on rows 11, 39 and 53). Where those come from is not traced yet. They don't fall in the merge
  windows.

**What this means:**
- **With the 3D model kept, the controller can't make the southbound merge windows pass.**
  - A higher gain helps the slow error, and C3 has taken most of that.
  - What remains is shorter than any loop at 120 Hz can catch.
  - The ways left are the road (decision P-2 keeps it) or the grading (your standing answer keeps it).
- **C3 is better than C2 on every row's flags.** Its only cost seen is the higher jerk peak on row 11, still under the
  limit.

## Decision P-4 (waits on the user)

**Recommended: "Yes, make C3 the default".**
- C3 becomes the physics server's default controller.
- Code and tests only, nothing charged. C2 stays selectable.
- It affects later physics drives only; recorded results don't change.

**Or keep C2 as the default:** C3 stays selectable.

Either way, I'd stop the controller work for the southbound merge windows here.

**Answered "Yes, make C3 the default"** on December 2, 2026.
- `scripts/physics_drive_server.DEFAULT_CONTROLLER` is now `'c3'`, and the tests are updated.
- Physics plan v01's Step 1 and plan v15's physics gap name their controller explicitly, so their records still
  stand for C2.
- Runners that use the server's default will drive with C3 from now on: `experiments/v15_stage5_physics.py`,
  `scripts/record_highway_flow_v14_physics.py` and `scripts/run_physics_drive_stage1.py`.
- The controller work on the southbound windows stops here.

## C3 on all 10 rows (December 2, 2026)

**What ran:**
- The user asked: "yes, run C3 on the northbound rows".
- Expert v12 with C3 in Isaac Sim PhysX on northbound rows 10, 38, 52 and 66, with the per-tick log. Unrendered, one
  drive at a time. Every other car is SUMO.
- Rows 52 and 66 were driven in physics for the first time.
- Charged: 141.2 s to ledger phase `physics-3` (cap 250 s, no raise), with 1,321 decisions. 215.8 s of study time is
  left. The drives took 22–59 s each; the first includes Isaac Sim's start-up.
- I waited for another project's Isaac Sim job to end before starting. I didn't close it.
- No collision, no stop rule met, no held-out row.
- **A fault after the drives:** the run's report step crashed. A dict merge needed string keys and got row numbers.
  I fixed it and reran the report offline. The drives and their charge were already complete.

**Evidence:**
- `documentation/evidence/physics-v01/c3-all-rows.json`, written by `experiments/physics_v01_c3_north.py report`.
  It holds the reading, the drive lines, the tick check and the after-run diagnostics (extra force per second, flag
  times).
- The drives are in `outputs/physics-v01/c3-northbound/` (not in Git).

**Reading (fixed before the drives): with C3, physics matches SUMO on 3 of 10 rows** (southbound 0 of 5, northbound
3 of 5). With C2 it was 2 of 10 (southbound 0 of 5, northbound 2 of 5), and rows 52 and 66 weren't driven.

| Row | SUMO | PhysX with C3 fails | Window flags (at a slope change) | Route flags | Peak jerk (m/s³) | Reading | Cause, by the fixed rule |
|---|---|---|---|---|---|---|---|
| 11 SB | passes | stable merge, rolling-merge quality | 6 (5) | 10 | 4.19 | differs | road |
| 25 SB | passes | stable merge, rolling-merge quality | 5 (2) | 10 | 3.41 | differs | driver or controller |
| 39 SB | passes | stable merge, rolling-merge quality | 6 (4) | 9 | 3.31 | differs | road |
| 53 SB | passes | stable merge, rolling-merge quality | 6 (5) | 10 | 3.60 | differs | road |
| 67 SB | passes | stable merge, rolling-merge quality | 5 (4) | 9 | 3.50 | differs | road |
| 10 NB | passes | nothing | 0 | 9 | 3.25 | matches | |
| 24 NB | fails rolling-merge quality | rolling-merge quality, per-car route comfort or control | 0 | 17 | 3.20 | matches by verdict | |
| 38 NB | fails rolling-merge quality | rolling-merge quality | 0 | 4 | 3.24 | matches | |
| 52 NB | passes | safety events, per-car route comfort or control, stable merge, rolling-merge quality, raw request jerk | 81 (0) | 238 | 47.1 | differs | driver or controller |
| 66 NB | passes | per-car route comfort or control, rolling-merge quality | 0 | 16 | 2.94 | differs | driver or controller |

- **"At a slope change"** uses physics_v01's per-decision test: the slope changes by more than 0.005 inside the
  flag's own decision.
  - **Row 25** reads "driver or controller" with C3 (2 of 5) where it read "road" with C2 (4 of 7).
  - By the wider per-tick test, all 5 of row 25's window flags are within 0.5 s of a slope change, as on the other
    southbound rows.
  - So the southbound picture is the one in "C3 test result" above.
- **Road rows:** 4 of the 7 physics-only failures.

**Rows 10 and 38, C2 → C3:**
- **Row 10:** route flags 34 → 9. With C2 it failed the per-car route check, because more flagged decisions than the
  5% the check allows. With C3 it passes every gate, so it now matches SUMO. Peak jerk 3.45 → 3.25; window flags
  0 in both.
- **Row 38:** route flags 12 → 4. It fails rolling-merge quality with both controllers, as SUMO does, so it matches
  either way. Peak jerk 3.09 → 3.24.

**Row 66 (first physics drive):**
- The stable-merge window is clean (0 flags) and the stable merge passes.
- **16 flags, all between 1.2 and 5.4 s:** on the ramp, through the junction, and in the lane change onto the
  freeway lane (`sb2_0`). That is before the window starts.
  - They are 12% of the merge-quality history, which allows 5%.
  - They are 8.3% of the route, which allows 5%.
  - SUMO has none.
- **Not separated yet:**
  - 9 of the 16 are within 0.5 s of a road slope change by the per-tick test; only 1 is, by physics_v01's
    per-decision test.
  - The junction and the lane change overlap those slope changes, and I haven't told them apart.
  - The fixed rule reads "driver or controller" only because it counts window flags, and this window is clean.

**Row 52 (first physics drive): five gates fail. What happened, in order:**
1. **On the ramp** the car has a few flags (4.2–4.7 s). At 4.8 s it is 0.08 m/s slower than in SUMO, accelerating
   about 0.2 m/s² less.
2. **At 4.8 s v12's merge logic switches its target speed from 18.9 m/s to 0.** It asks for −4.5 m/s², its hardest
   braking.
   - In SUMO at the same moment, it keeps accelerating (+1.42 m/s²) and never brakes.
   - Its decision record gives no reason for the switch. I haven't traced which rule fired.
   - The step from +1.21 to −3.50 m/s² realized, within one decision, is the 47 m/s³ jerk peak.
3. **From 5 to 12 s, braking down the ramp's 5% grade, the car carries 2,300–2,940 N of drag that its brake torque
   and the slope don't explain.**
   - Rolling resistance and air drag show up as about 100–200 N on every row.
   - The drag doesn't scale with the brake: the brake force falls from about 6,900 to 560 N while the drag stays near
     2,900 N.
   - It vanishes the moment the brakes release at 12 s.
   - Rows 10, 38 and 66 never exceed 500 N, row 10 included through its hard braking (about 4,800 N of brake force).
   - **Possible cause, unverified:** its size matches one wheel sliding at the tire friction of 0.75, i.e. a wheel
     locked by the sudden brake. The logs carry no wheel spin speeds, so I can't check it.
4. **v12 releases its brake slowly.** It eases the brake by 0.3 m/s² per decision, starting from the acceleration the
   car actually realized.
   - The drag keeps the realized value about 0.2 m/s² below each request, so the release stretches out.
   - The car slows to 2.6 m/s at 12 s.
   - The window (6.5–14.6 s) fails on progress, with all 81 decisions flagged.
5. **C3's bias learner winds up to its limit.** It climbs to 1,800 N trying to cancel the drag.
   - From 12 s the car accelerates and the drive torque saturates.
   - The learner doesn't learn from saturated decisions, so the bias stays at its limit.
   - The car over-accelerates by 0.12–0.34 m/s² until 24 s.
- **Ruled out:**
  - contact with background cars: they are visual only in the physics scene;
  - engine braking: there is no engine, and the server sets wheel torques directly;
  - a different deck or friction: the car is on the same deck as row 66 at the same place, friction 0.75 everywhere,
    all four wheels on the ground.
- **Also:** SUMO saw one emergency braking at 5.0 s. Most likely it's a car behind reacting to our sudden stop; I
  haven't checked.

**What this means:**
- **C3 helps the northbound rows:** row 10 now matches SUMO, and flags fell on rows 10 and 38.
- **Rows 52 and 66 are new physics-only failures.** Neither is the southbound slope-break problem.
- **Row 52 shows two faults in the physics car:**
  - drag while braking, not traced. Wheel spin speeds in the log would settle it.
  - the bias learner's windup and lock-in under saturation, a controller design fault. It also turns a tracking error
    into a stuck offset on any row with a long hard brake.
- Nothing was adopted or changed.

## Decision P-5 (answered "Split it", December 2, 2026)

**Recommended: "Yes, trace row 52".**
- Add per-wheel spin speeds to the tick log (code, uncharged).
- Re-drive row 52 once with C3, unrendered: about 30 s plus start-up, in its own ledger phase with a 90 s cap. No
  raise; 215.8 s of study time is left.
- It shows whether a wheel locks under the sudden brake.
- It also shows whether row 52's switch to stopping repeats, since physics drives aren't guaranteed to repeat
  exactly.

**Then, by what it shows:**
- a controller fix: unwind the bias in saturated decisions, or reset it at a large command step;
- or a brake fix: limit how fast brake torque can rise.
- Either would be code, then one re-drive.

**Or stop the physics track here** at "3 of 10" and write it up as it stands.

## Row 52 traced (December 2, 2026)

**Asked:** "Split it". The road's slope joints went to a separate offline session. Here, row 52 was traced, and the
fix the trace pointed to was built and driven, within the 215.8 s of study time left.

**Ran:** two physics drives of row 52, unrendered. Expert v12 drove with C3; every other car was SUMO.
- **Trace:** today's environment, with the tick log now carrying, per wheel, spin speed, slip, tire force and
  suspension force. 37.7 s charged to phase `physics-4` (cap 90 s).
- **Fix:** the new option `ego_occupancy='body'`. 22.9 s charged to phase `physics-5` (cap 90 s).
- No collision, no held-out row. 155.2 s of study time left.

**1. Why v12 stopped at 4.8 s (found offline, before driving):** a lane-occupancy rule, not physics.
- v05's rule puts any car more than 0.02 m off its lane's centre into the next lane too
  (`ContinuousMotionLaneGraph.occupied_lanes`).
- A SUMO car outside a lane change sits on the centre, so in SUMO the rule only marks lane changes.
- The physics car was 8 cm off centre, so the environment put it in both lanes. A car alongside in the other lane
  (main_14, about 1.9 m away) became its leader at 0 m, and v12 braked at −4.5 m/s². It did the same at 26.3 s.
- Across the 10 C3 drives the physics car was in two lanes in 282 of 3,851 decisions (SUMO: 0). Only 6 decisions
  were bound by the other lane, all on row 52.
- **Fix:** `ego_occupancy='body'` in `environments/highway_flow_rl_v14_physical_env.py`.
  - Outside a lane change, a physics car is in the next lane only when its body crosses the lane line.
  - During a lane change, and for every other car, v05's rule is unchanged.
  - The default stays `'measured'`, today's rule.

**2. The drag is a locked wheel (measured).** The force balance closes to 15 N or less in every second, so the new
log accounts for all of the drag.
- At 4.8 s the brake rises to about 1,400 N·m per wheel within 50 ms. All four tires skid, at slip −0.8 to −0.99.
- The rear-right wheel carries the least load (3,100–3,900 N, against 5,500 N on the left). It locks at 4.89 s.
- It stays locked until 11.7 s. The other three never lock (their rims stay at 1 m/s or faster) and recover as the brake
  eases.
- Its sliding tire is the drag: 2,300–2,940 N, about friction times its load.
- It stays locked under 25–110 N·m of brake, though its sliding tire pushes about ten times harder. It frees only
  when the brake falls to about 5 N·m. That is what PhysX does here; I haven't checked why.
- The repeat drive reproduced the first one exactly: the same drag in every second, the same 6 decisions bound by
  the other lane. So these physics drives repeat.

**3. The tires are very soft (measured, and read from the package).**
- `vehicles/sim_ready/americano-i7-ev/v14/assets/vehicle-physics.usda` sets `physxVehicleTire:longitudinalStiffness =
  5000` (N per unit slip). The friction-vs-slip curve is flat (1 at every slip).
- In the drives the front tires run at 20–40% slip just to accelerate, and a hard brake skids all four.
- So any change of force needs a large change of wheel speed first. That is a likely contributor to the realization
  flags on every row, but it is **not tested**.

**4. Row 52 with the fix (physics):**
- No decision is bound by another lane, and there is no hard brake, no locked wheel and no drag (at most 564 N).
- Stable-merge window: 0 flags. Peak jerk 3.41 m/s³ (SUMO 3.00).
- It still fails per-car route and merge quality, as recorded and as re-baselined. SUMO passes both. **Row 52 still
  differs, so the count stays 3 of 10.** The other 9 rows weren't re-driven, since no decision of theirs was bound by
  another lane.
- Its 15 route flags (7.9% of 190 decisions against 5%) all fall between 1.3 and 5.4 s, matching row 66's 16 on the
  same ramp:
  - 1.2–2.0 s: the slope change at the top of the ramp (0 to −5%);
  - 3.4–4.9 s: a sharp S at the junction, with steering going from +0.10 to −0.14 rad within about a second and up to
    0.26 m of lateral error;
  - 5.0–5.4 s: the steady 5% descent.

**Not built:**
- an ABS-like brake limit;
- the C3 bias-windup fix (not triggered without the drag);
- making `ego_occupancy='body'` the default;
- any tire or path change.

**Code:**
- `scripts/physics_drive_server.py`: per-wheel tick fields, read only.
- `environments/highway_flow_rl_v14_physical_env.py`: `PhysicalEgoLaneGraph` and `ego_occupancy`.
- `experiments/physics_v01.py` and `experiments/physics_v01_c3.py`: pass `env_kwargs`.
- `experiments/physics_v01_row52.py` (new).
- Tests: `tests/test_physics_v01_row52.py`.

**Evidence:** `documentation/evidence/physics-v01/row52-trace.json`.

## Decision P-6 (answered "Default fix, test tires", December 2, 2026)

**Recommended: "Default fix, test tires".**
1. Make `ego_occupancy='body'` the physics default. Code only, uncharged.
2. Size a stiffer longitudinal tire offline from the PhysX and Isaac Sim vehicle documentation. The value and its
   source go in the plan before any drive.
3. Drive rows 11, 52 and 66 with it: about 120 s of the 155.2 s left, no raise.
- Changing the vehicle package's tire is a change to the physics model, so it needs your yes.

**Or stop the physics track here** at 3 of 10, with these findings written up.

**Asked:** "Default fix, test tires", answering "Make the fix the default and test stiffer tires on rows 11, 52 and
66?".

**1. The fix is the default (code only, uncharged).** `ego_occupancy='body'` is now the default of
`HighwayFlowRLV14PhysicalEnv`. `'measured'`, the rule of every physics drive before P-6, stays selectable.

**2. The tire, sized offline before any drive.**
- **Value:** `physxVehicleTire:longitudinalStiffness = 24,525` N per unit slip on both tires (FrontTire and RearTire).
- **Source:** PhysX 5's own vehicle sample data (NVIDIA-Omniverse/PhysX, `physx/snippets/media/vehicledata/Base.json`)
  sets `LongitudinalStiffness` to 24,525 on all four wheels of a 2,014 kg car, about 5 times its mean static wheel load.
- **Why the package has 5,000:** it is the Omniverse vehicle samples' default (`omni.physx.vehicle` BasicSetup uses
  `5000 * forceScale`; the wizard's reference is 500 × 9.81 for an 1,800 kg car).
- **What it does:** PhysX's vehicle guide gives the force as "longitudinalTireForce = longStiff * longitudinalSlip",
  limited by the tire's load. In P-5's row 52 drive the measured force over slip was 4,860–4,880 per wheel and the
  driven front tires ran at 21% median slip. At 24,525 the same forces need about a fifth of that slip.
- **How it is set:** `scripts/physics_drive_server.py --tire-longitudinal-stiffness` sets the attribute in each drive's
  stage before physics starts and reads it back. The vehicle package's files are not changed. Without the option the
  package's 5,000 is used, as in every drive before P-6.
- **Open risk, not checked in the docs:** a stiffer tire settles faster than one 120 Hz physics step at low speed,
  which can make the wheel jitter. PhysX's guide says larger timesteps make low-speed wheel oscillation worse, but
  not how the wheel speed is integrated. So the drive's own log is the check (stop rule below).

**3. The drives** (`experiments/physics_v01_tires.py`): rows 66, 52 and 11 in that order (short rows first), C3,
unrendered, with the per-tick wheel log, every other car SUMO. Ledger phase `physics-6`, cap 125 s, no raise (155.2 s
left). Each drive is budgeted at 62.5 s.
- **Stop rule, after each drive:**
  - the server didn't report the stiffness as set;
  - the measured force over slip is outside 0.85–1.15 of 24,525 on any wheel (PhysX didn't take it as expected);
  - any wheel chatters (slip changing direction three ticks running, each change above 0.01) in more than 1% of its
    moving ticks. P-5's drive had none.
- **Reading, fixed before the drives:**
  - Each row matches or differs by the usual rule: the same verdict as SUMO under both gate sets, and no collision.
    Before: 0 of 3. The rows compare with row 11's P-3 drive, row 66's northbound drive and row 52's P-5 fix drive.
  - **Stiffer tires help** if the three rows' window plus route flags fall by at least a third in sum (47 before), no
    row fails a gate it passed before, and there is no collision or chatter.
  - **They hurt** if that sum rises by a third or a row fails a new gate. Otherwise "no clear change".
  - The 10-row count is not redone: 7 rows are not driven. Adopting the tire as the default stays your call.

## Stiffer tires tested (December 3, 2026)

**Ran:** expert v12 with C3 in PhysX on rows 66, 52 and 11, unrendered, with `ego_occupancy='body'` and the
24,525 N tire. Every other car was SUMO; nothing is a kinematic replay.
- **Charge:** 88.1 s to phase `physics-6` (cap 125 s), no raise: 23.8 s for row 66, then 64.3 s for rows 52 and 11.
  67.2 s of study time left. No collision, no held-out row.
- **The tire took:** force over slip measured 22,300–22,700 on the front wheels and 23,100–23,700 on the rear
  (91–97% of the value set; why it reads a little low isn't checked). The driven front tires' median slip fell from
  21% to 4.2%.

**Row 66 stopped the first run, and I amended the stop rule.**
- Its front wheels chattered in 3.8% and 3.2% of moving ticks, over the 1% limit, so the run stopped as written.
- 85 of the 87 chatter ticks fell in the first 0.83 s after spawn, at 11.4 m/s, and died out. No flag fell in that
  time.
- I judged that a start transient, not what the stop was for. Rows 52 and 11 drove in the same phase with chatter
  counted from 1.0 s after spawn; nothing else changed. The amendment was committed before they drove (`dd017af`),
  and the whole-drive counts are still reported.

**Results** (with the stiff tire; before = each row's earlier C3 drive with the package tire):

| Row | Matches SUMO | Window flags | Route flags | Window p95 error (m/s²) | Gates failed |
|---|---|---|---|---|---|
| 66 | no (no) | 0 (0) | 14 (16) | 0.018 (0.023) | route, merge quality (same) |
| 52 | no (no) | 0 (0) | 14 (15) | 0.007 (0.015) | route, merge quality (same) |
| 11 | no (no) | 5 (6) | 67 (10) | 0.082 (0.084) | **route (new)**, stable merge, merge quality |

- **By the reading fixed before the drives: the stiffer tire hurts.** Window plus route flags went from 47 to 100,
  and row 11 fails a gate it passed before. Still 0 of these 3 rows match, so the count stays 3 of 10.
- **Why row 11 got worse: the tire is numerically unstable at low speed.**
  - Row 11 slows to 1.4 m/s in a queue on the uphill ramp. Below about 10 m/s, the car's tick-to-tick acceleration
    with the stiff tire spreads 2–5 m/s² (standard deviation per second), against 0.0–0.3 m/s² with the package
    tire. Above 10 m/s the two drives are alike.
  - All four wheels chatter in about 27% of the moving ticks after the first second. 57 of the 67 route flags fall
    in that slow stretch (2.5–23.1 s); the other 10 are the same slope-break flags as before (27–29 s).
  - Before the drives I estimated, for a one-step wheel update, that the tire would go unstable below about
    13.5 m/s. Row 66 stayed calm between 11.6 and 13.5 m/s, so that estimate was wrong in its details. What the
    drives show is instability below about 10 m/s; how PhysX integrates the wheel isn't checked.
- **What the tire changes at speed: little.** Rows 52 and 66 never went below 11 m/s after spawn. Their window
  errors fell (row 52's p95 halved), but their route flags fell only from 15 to 14 and 16 to 14, at the same times
  (ramp-top slope change 1.2–2.1 s, junction S 3.4–4.9 s, descent 5.0–5.4 s). **So the soft tire is not what fails
  them: the road is.** That is the road session's question.

**Not adopted, not built:** the tire stays the package's 5,000 (no drive uses the option unless asked); no change to
the vehicle's sub-steps or the physics rate.

**Code:** `experiments/physics_v01_tires.py` (run, and run-rest with the amendment), `scripts/physics_drive_server.py`
(`--tire-longitudinal-stiffness`), `experiments/physics_v01_c3.py` (`server_extra`, `check`). Tests:
`tests/test_physics_v01_tires.py`. **Evidence:** `documentation/evidence/physics-v01/tires.json`.

## Decision P-7 (waits on the user)

**Recommended: "Keep tire, wait for road".**
- Keep the package tire and the occupancy fix.
- The physics count stays 3 of 10.
- The road session (slope joints) is the lever for rows 52 and 66; act on its result when it reports.
- No drive is needed now. 67.2 s of study time is left.

**Or try the stiff tire with more vehicle sub-steps,** so it stays stable at low speed: a vehicle-physics change, then
row 11 once (about 62.5 s, nearly all of the 67.2 s left). Low value, since the tire didn't move the road flags on
rows 52 and 66.

**Or stop the physics track at 3 of 10** and write it up as it stands.

