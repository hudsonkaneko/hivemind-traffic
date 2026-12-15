# Release v5: the link brakes early, and lines make room (December 13, 2026)

What this release is: release v4 (`documentation/release-v4.md`: tight following in lines, arm `av-tight-chain`)
**plus one new hivemind arm, `av-tight-brake-room`**, which adds two layers on top of v4. Nothing in v3 or v4
changes: every earlier arm drives exactly as before, the default arms of `run` are the same, and earlier cells stay
comparable. Read the v3 and v4 guides first; this page only covers what is new.

**The sweep to report has not been run for this release.** The numbers below are three-seed runs made while
building. They tell the analysis what to expect and are not results.

## The new arm

| Arm | Treated cars are | Use |
| --- | --- | --- |
| `av-tight-brake-room` | `av-tight-chain` (v4) + the link as earlier braking (`traffic.sumo_link:LinkBrake`) + room for a merging human car (`traffic.sumo_room:MergeRoom`) | **the v5 hivemind arm** |
| `av-tight-brake` | v4 + the link braking only | what the earlier braking adds |
| `av-tight-room` | v4 + merge room only | what the room adds (measured: nothing on its own) |

How it drives:

- **The link brakes early (`LinkBrake`).** In v4 each car reacts only to the gap it sees, one step after its leader
  has slowed, so at a 0.4 s setting a mild slowdown turns into a hard brake. Here, the step a hivemind leader brakes,
  its hivemind follower (same road, within 1.5 s or 45 m of gap, above 5 m/s) may be sent a lower speed: the
  leader's braking, plus extra if it is already closing. SUMO's driver stays in charge with all its checks on and
  takes the lower of that speed and its own. **The link can only slow a car, never speed it up**, and no car is
  handed between controllers. That is why it is collision-free where the full link controller was not.
- **Lines make room (`MergeRoom`).** When a human car beside a line wants in and is blocked, the hivemind car behind
  the gap it wants opens its time gap towards 1.5 s for a few seconds, then closes again. Only the gap setting
  changes, never a speed command.
- **Everything else is v4:** the 0.4 s setting behind a hivemind car, lines forming, rerouting.

**Not in this release:** the full link controller (`LinkFollow`, `LinkFollowV2`: rear-end collisions in three
versions), the whole-line brake broadcast, line length caps and room in standing queues. Those are kept, switched off,
on branch `archive/tight-link-following-v4`.

## How to run it

Setup, commands and output files are those of release v3.

**Launcher** (`sweep-launcher.cmd`): under "More options", tick **Link braking (v5)**. It adds one run of
`av-tight-brake-room` beside the others on identical traffic. The "Dense v5 test" preset fills in 2,000 cars, 80%
share, 3 seeds with both v4 and v5 ticked, so plain AVs, v3, v4 and v5 are compared within each seed (15 runs).

**Command line:**

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 60 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-tight-chain av-tight-brake-room av-tight-app --tag <tag>

The no-link control is still `av-tight-app` (command line only). `smoke` now also runs `av-tight-brake-room`.

## What is known so far (not results)

**One condition: 2,000 cars, 80% share, 3 seeds**, frozen map `la-sandbox-net-04`, baseline-v4 drivers, 40 minutes
measured after a 20-minute warm-up, on the PC (tag `v4-brake`, commit ca141e6 of `archive/tight-link-following-v4`; the
code of the two new layers is unchanged in this release). **0 collisions, 0 teleports in 9 cells.** Whole fleet,
means of 3 seeds, changes against v4 (`av-tight-chain`), per seed in brackets:

| Arm | Vehicle-km | Hard brakes over 3 m/s² per 1,000 car-steps | Over 4.5 m/s² | Human cars' km | Missed splits (all legs) |
| --- | --- | --- | --- | --- | --- |
| `av-tight-chain` (v4) | 27,520 | 1.81 | 0.040 | 5,221 | 477 |
| `av-tight-brake` | +3.8% (+0.3, +8.0, +3.4) | 0.78, -57% (-55, -56, -60) | 0.052 | +2.7% | 477 |
| `av-tight-room` | -0.3% (-8.3, +6.6, +1.3) | 1.89, +4% | 0.050 | +0.3% | 471 |
| **`av-tight-brake-room` (v5)** | **+3.6%** (-1.0, +6.3, +5.7) | **0.69, -62%** (-60, -67, -59) | 0.050 | +4.4% (+2.5, +5.1, +5.7) | 429, -10% |

Following gaps are unchanged (median 0.57 s at speed), so the braking gain does not come from following further
back. Against the no-link control at the tight gap (`av-tight-app`): distance +11%, hard brakes -86%. Against v3
(`av-hive`): distance +16%, fuel -4.5%, hard brakes still 2.4 times v3's. Human cars brake hard 17% less often than
under v3.

Reading:

- **This is the clearest link result so far.** The braking gain needs the link (a car cannot know its leader is
  braking until the gap shrinks), and the no-link control at the same gap brakes hard 7 times as often.
- The distance gain over v4 (+3.6%) is inside the seed spread (one seed -1.0%). Report v5 as "same distance, much
  smoother", not as faster.
- Merge room does nothing alone and helps a little with the early braking (human cars' distance, missed splits).

## Known limits (read before writing a claim)

Every limit in the v3 and v4 guides still applies. New or sharper in v5:

1. **Measured at one condition only.** 2,000 cars, 80% share, 3 seeds. Unlike v4, `av-tight-brake-room` has no run
   at other shares or car counts. Run `check --strict` on every sweep and treat a collision as a finding.
2. **Hard braking is still 2.4 times v3's** (0.69 against 0.29 per 1,000 car-steps). The rare hardest brakes (over
   4.5 m/s²) did not improve (0.050 against 0.040 for v4).
3. **Humans still miss more exits than under v3** (156 against about 117; per 100 human goal legs 6.7 against
   5.5, and 5.4 with `av-off`), and merge room does not fix it. Traced after this release was built: 92 of the 93
   extra misses are at two short exit roads with a standing queue, which is longer under v5 because more traffic
   arrives. Elsewhere human miss rates are flat or lower. So the cause is the queue at those two exits, not tight
   lines being hard to merge into in general (`documentation/handoff.md`).
4. **The link carries braking, not acceleration.** A line still pulls away car by car.
5. **The braking gain in SUMO is a smoothness result, not a safety result.** SUMO's cars are collision-free at
   this gap with or without the link. The safety argument for the link still rests on the separate braking model
   (`experiments/shared_brake_test.py`).
6. **Three seeds give a direction, not an interval.** Plan for 10 or more.

## Checks for this release

See the pull request for the test and smoke output of the released commit.
