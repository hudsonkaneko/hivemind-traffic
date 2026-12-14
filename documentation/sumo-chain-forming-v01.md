# Chain forming on the SUMO base, v01

December 12, 2026. Code: `traffic/sumo_chain.py`, `experiments/chain_clip.py`, `experiments/chain_report.py`,
`tests/test_sumo_chain.py`. Built on `sumo-base-hivemind` (baseline-v4 drivers). One seed in the cloud, then three seeds on the workstation
(tag `chain-v01`). **The three seeds overturn the one-seed reading: chains form, and they do not help.**

## What was asked

The user: "i think they should be actively trying to form the chain for hivemind". Close following
(`traffic/sumo_follow.py`) lowers a hivemind car's time gap to 0.8 s only once it is within 80 m of a hivemind
leader, and on free-flowing road that almost never happened: more than half of the paired time was in queues under
10 mph.

## Why pairs did not form at speed (the main finding about the model)

Every automated car wants the same speed, the limit. SUMO's IDM accelerates by
`a x [1 - (v / v0)^4 - (s* / s)^2]`. When a car already drives its wished speed `v0`, the first two terms cancel and
any gap `s` leaves it braking slightly, so it drifts back until the gap is very large. Six automated cars started
90 to 250 m apart on a straight road at the limit, with close following on, were 5 to 7 seconds apart after four
minutes and still opening (`test_close_following_alone_never_closes_up_at_speed`).

So the 0.8 s setting is only reached where traffic is slower than the cars want to go: in queues. That is why close
following showed up as queue discharge and not as trains. It also applies to the `av-gap` control.

## What the layer does

It works through each car's wished speed (its speed factor) and never commands a speed, so SUMO's car-following,
safe speed and lane-change safety stay on and the `setSpeed` traps do not apply.

- **Catching up.** A hivemind car whose leader is a hivemind car within 300 m, with routes shared for the catch
  plus 800 m, both at 75% of the limit or faster: wished speed 1.08 x the limit (5 mph over at 65; human drivers'
  factors in baseline-v4 run 0.8 to 1.2). Given up after 40 s without closing 10 m.
- **Staying.** Inside a 2.0 s gap the wished speed rises, to 1.5 x at 1.2 s. The car cannot use it because the
  leader is in the way; it only removes the free-road term so the car settles near close following's gap (0.9 s
  measured, not 0.8).
- Speed-gain lane changes are off for a car in either role (otherwise it overtakes the car it is joining). Route
  changes, cooperative changes and keep-right stay on.
- **Leaving.** SUMO cuts a car that is above its wished speed down to it in one step. A car released at 70 mph on a
  65 mph lane lost 2 m/s in 0.1 s, which the ledger logs as braking at 9 m/s^2: the first version showed ten times
  the hard brakes of close following alone, and a per-event log put 81% of them on this. A released car now slows
  to its own wished speed at 1 m/s^2. After the fix hard braking is the same as without chains.

Variants and controls in the same file: `ChainFormEase` (the head of the chased line slows 5 mph, nobody exceeds
the limit to catch up), `ChainFormHold` (staying only, no catching up), `FasterAlways` (no chains, every hivemind
car 5 mph faster all the time), `ChainFormSilent`. `ChainMeter` changes nothing and counts chains the same way in
every arm.

Straight road, six cars: one train at 0.9 s gaps within 400 s, never more than 4.9 mph over the limit, nobody
changes lane, settings restored on release (`test_six_cars_form_one_train_and_give_their_settings_back`).

## How chains are measured

Every second after the warm-up, per hivemind car: "open road" is 22 m/s (49 mph) or faster; "in a chain" is linked
to a hivemind car directly ahead or behind at a time gap of 1.2 s or less (bumper gap less the standstill gap,
over the car's speed).

## A counting pitfall found on the way

The runner's `counted` flag keeps a leg if it could finish at 2.5 x its free-flow time before the run ends, and the
free-flow time is computed from the car's wished speed. Raising the wished speed therefore lets more legs count.
With that flag the chain arm showed +53% goals where an honest count shows +49%. `chain_report.py` counts every leg
that started after the warm-up and arrived, in every arm. This applies to any layer that changes a car's speed
factor or top speed. The numbers below are not comparable with reports that use `counted`.

## Results: three seeds, workstation, tag `chain-v01` (the result to use)

1,000 cars, 80% share, 40 minutes read from minute 20, commit `6c4dfae`, 12 cells, 0 collisions. Means of three
seeds, with the range by seed, against `off`:

| Arm | Open-road hivemind time in a chain | Goals reached | Matched trip time | Matched fuel per km | Lane-drop cars/h | Missed exits | Cars that braked hard |
| --- | --- | --- | --- | --- | --- | --- | --- |
| hive (current arm) | 7.9% | +46.5% (+43.2 .. +51.0) | -12.2% (-16.2 .. -9.2) | -3.9% (-5.7 .. -2.9) | 1,693 | 47 | 151 |
| hive + chain forming | 54.1% | +37.6% (+30.6 .. +49.2) | -8.3% (-8.9 .. -7.4) | +2.8% (+2.1 .. +3.5) | 1,569 | 42 | 157 |
| hive + staying only | 48.3% | +42.0% (+26.7 .. +54.2) | -8.7% (-13.8 .. -4.9) | -1.2% (-3.7 .. +0.8) | 1,582 | 47 | 139 |

- **Chains form reliably**: 52 to 57% of open-road hivemind time in every seed, against 7 to 8%.
- **Chain forming does not beat the current hivemind arm.** It is behind on goals in two seeds of three and on
  matched trip time in all three, and its fuel per km is worse than the plain automated cars in all three.
- **Staying only** is not separable from the current arm on goals (its range is 27 points wide) and is behind on
  trip time in all three seeds.
- **Why it probably does not help** (not tested further): the loop's limit is its bottlenecks, and close following
  already gives the short gap in queues, which is where capacity is decided. A train on open road adds no capacity,
  arrives at the same queue, and the catching costs fuel. The lane-drop flow is lower with chains, not higher.
- **Run-to-run spread is large.** Seed 1 on the workstation gave hive 3,519 goals and chain 3,267; the same seed in
  the cloud gave 3,328 and 3,461. The same seed does not reproduce across machines, so the one-seed table below
  could not have settled anything, and three seeds settle only the direction.
- Three seed-1 cells failed at start on the first pass (netconvert reading a half-written scene file while six
  cells started at once: likely a race on shared scene files, not confirmed) and passed on re-run.

## Results: seed 1, 1,000 cars, 80% share, 40 minutes, read from minute 20, cloud (superseded by the three seeds)

All against the automated cars with nothing on (`off`). `hive` is the current hivemind arm
(UniformAV + CloseFollow + RerouteSolo); the others add one layer to it.

| Arm | Open-road hivemind time in a chain | In a line of 4+ | Goals reached | km driven | Matched trip time | Fleet L/100 km | Lane-drop cars/h | Missed exits | Hivemind brakes over 4.5 m/s^2 per 1k car-s | Collisions |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| off | 0.9% | 0.0% | 2,374 | | | 8.32 | 1,527 | 172 | 0.016 | 0 |
| hive | 6.9% | 0.9% | 3,328 (+40.2%) | +30.3% | -8.3% | 7.65 | 1,440 | 62 | 0.027 | 0 |
| hive + chain forming | 54.8% | 18.4% | 3,461 (+45.8%) | +32.0% | -11.5% | 7.95 | 1,710 | 63 | 0.027 | 0 |
| hive + staying only (control) | 48.1% | 12.3% | 3,332 (+40.4%) | +29.2% | -10.0% | 7.75 | 1,707 | 38 | 0.023 | 0 |
| hive + head eases (variant) | 48.9% | 13.1% | 3,171 (+33.6%) | +21.5% | -7.2% | 7.91 | 1,635 | 44 | 0.026 | 0 |
| hive + 5 mph faster always (control) | 10.5% | 1.9% | 3,252 (+37.0%) | +26.1% | -9.3% | 8.12 | 1,572 | 47 | 0.029 | 0 |

What this says, plainly (one seed; the seed-to-seed spread on goals in earlier runs was about 3 points):

- **Chains form.** Hivemind time on open road spent in a chain goes from 7% to 55%, a fifth of it in lines of four
  or more, with no collisions and no extra hard braking.
- **Most of the chains do not need active catching.** The staying-only control reaches 48%. Cars come within two
  seconds of each other often enough by themselves; what was missing was the ability to stay. Catching up adds
  seven points of chain time.
- **The payoff over the current hivemind arm is small.** Goals +4% (inside the one-seed noise), matched trip time
  3 points better, lane-drop flow +19%. The lane drop is only queued 60% of the time in these arms, so that flow is
  mostly demand arriving, not capacity. On free-flowing road a chain adds no capacity, as expected.
- **It costs fuel.** Fleet fuel is 3.9% worse than the current hivemind arm with catching (7.95 vs 7.65 L/100 km),
  1.2% worse with staying only. SUMO's HBEFA model has no drafting benefit, so chains cannot earn fuel back here;
  a real platoon would.
- **Speeding is not the mechanism.** Driving 5 mph faster with no chains does worse than the current arm.
- **Easing the head instead of speeding the follower is worse** on every outcome: it slows whole lines.

## The clip

`train_forming.mp4` (project files `chain-forming-sumo/`): 55 s at 2x, the camera rides with one train on an outer
loop while it grows from 2 to 8 cars. Seed 1, minutes 7:08 to 8:58. Recorded before the leaving fix; the forming
is the same. Re-render: the commands at the top of `experiments/chain_clip.py`.

## Not done

- Joining a hivemind car in the next lane. The dropped rule-driver version found lane changes to join were what
  caused its jams, so v01 joins in the car's own lane only.
- A sensor-only control (catch up with any car ahead). Catching needs to know the car ahead is a hivemind car going
  the same way, which is what the link gives; whether that matters to the outcome is untested.
- 50% share, other car counts.
