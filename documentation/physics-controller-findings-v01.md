# Physics controller findings v01: why the PhysX car raises realization flags (December 2, 2026)

**Status:** offline analysis done on December 2, 2026, after the user answered P-2 with "Keep model, controller".
Nothing was simulated and nothing was charged. The 3D model and controller C2 are unchanged. Decision P-3 (below)
waits on the user.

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
