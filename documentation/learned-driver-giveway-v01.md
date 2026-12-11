# Learned driver: the give-way stall and the hand-back rule, v01 (closed early, December 10, 2026)

**Short answer.** The stall has a known cause and a fix exists as an option that is off by default. With it on, a
run is a **hybrid (network + rule)**, not the learned network alone, and is outside the learned-driver goal's pass
mark. The first test runs had no collision and the rule driver took over where it was meant to. **The pass marks
fixed for it were not judged**, and the later test stages were not run: the work was closed at the user's word
("close out any tasks that aren't going to help with running all 2000") when the target became 2,000 policy cars of
2,000. Whether the rule is needed at that share is to be read from the 100% runs.

## The cause (read-only study, seven "before" runs, 12,896.4 s of SUMO)

- At the give-way into junction n17 (lane `w119052435_0`) nothing but the driver's own request holds a car. There
  the network follows the rule driver's "go" from a standstill in 3 to 7% of decisions.
- The rule driver's go from a standstill is mostly a one-second pull-away timer in its memory. The network cannot
  see it, and the data it was fitted on hold no standing car on that lane.
- At the other give-way (n42, lane `w148356720_0`) SUMO itself drives the policy car (a guard stretch). Standing
  there happens under both drivers and cannot be fixed in the driver.
- The block at 20% policy cars was seen on seed 873 and not on seeds 874 and 875.

## The rule (`--hand-back giveway-v1`, `traffic/learned_driver.HAND_BACK`)

A policy car slower than 3.0 m/s on a true give-way lane or its junction lane is driven by the rule driver, until it
is at 5.0 m/s or more and off those lanes. The lanes: entries marked not zipper, with a conflict point, not a guard
stretch. In the loop scene that is eight lanes with their junction lanes (n17, n65, n134, n111, n60, n68, n16, n15);
in the four ramp scenes none. Off, nothing differs from before (tests; the saved before/after check).

## What was run (SUMO, kinematic; seed 873 unless said)

| Run | Decisions the rule driver took | Result |
| --- | --- | --- |
| Adams ramp, seed 873; NW loop ramp, seed 876 (option on) | 0 | identical to the saved network runs (results and traces) |
| 20% (400 of 2,000), hybrid | 931 of 720,000 (4 cars; first at 76.8 s, the car that had blocked the junction) | no collision; 39.65 mph (network alone 39.31, rule driver 38.59); "every car moves" holds (lost under the network alone); "no car standing" still lost (holds under the rule driver) |
| 20%, control: the network on 399 of the 400 cars, no rule | none | no collision; 40.04 mph; "every car moves" holds too |
| 10% (200 of 2,000), hybrid | 403 of 360,000 (2 cars) | no collision; 40.30 mph (network alone 40.15) |
| 4% (80 of 2,000), seed 883, hybrid | 786 of 144,000 (3 cars) | no collision; all seven scene checks hold; 41.07 mph (network alone 41.07) |

**Reading, with its limit.** The control run changes one car's driver and the worst sign of the block (a car that
never moves) is gone there as well. So these scene checks cannot tell the fix from a chance change of the traffic.
The marks that could (stands at the junction, car by car, against the rule driver) were fixed in the coordination
file before the runs but **not computed**: the measuring script was still being checked when the work was closed.

## Not done

- The pass marks S1 to S6 and Gate 1: not judged.
- Stage 2 (other seeds at 20%) and Stage 3 (4% regression on twelve seeds): not run.
- A refit of the network for give-way lines: specified by the study, not started (new training needs the user's yes).
- An independent review of the hand-back code was running when this was written; its findings are not in this file.
