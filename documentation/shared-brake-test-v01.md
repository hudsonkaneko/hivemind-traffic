# Does the link make the short gap safe? Hard-braking test v01 (Dec 11, 2026)

Asked because the 3-seed PC result on baseline-v4 (80% share) put the no-cooperation control (every automated car at
0.8 s, -12.0% goal time) level with close following behind hivemind leaders (-10.2%): the gain is the gap, and "the
link makes the gap safe" was asserted, not tested.

`experiments/shared_brake_test.py`: its own small model (not SUMO: SUMO's action step is not a sensing delay, a car
with a 1.0 s action step and a 0.8 s gap still stopped behind a leader braking at 9 m/s^2). Eight identical IDM cars
(the uniform AV's settings), one lane; the first brakes to a stop. `sense`: each follower acts on a picture `delay`
seconds old. `shared`: in addition it brakes at least as hard as the car ahead reports over a 0.1 s link. 192 cases.

## Result (collisions among the 7 followers; worst impact speed)

| Gap | Followers can brake | Lead brakes | Sensors only, delay 0.1 / 0.3 / 0.5 / 1.0 s | With the link (any delay) |
| --- | --- | --- | --- | --- |
| 0.8 s | 9 m/s^2 | 3, 6 or 9 | 0 / 0 / 0 / 3 to 7 crashes at 14 to 22 m/s | 0 |
| 0.8 s | 6 m/s^2 | 3 or 6 | 0 / 0 / 0 / 3 to 7 crashes | 0 |
| 0.8 s | 6 m/s^2 | 9, at 20 m/s | 0 / 1 / 1 / 7 (3 to 15 m/s) | 0 |
| 0.8 s | 6 m/s^2 | 9, at 29 m/s | 1 / 2 / 3 / 7 (8 to 23 m/s) | 1 at 1 m/s |
| 1.5 s | 9 or 6 m/s^2 | any | 0 in all but one case (delay 1.0 s, lead 9, followers 6: 1 at 9 m/s) | 0 |

## Reading

- The link removes every serious crash in this model, including with a 1 s sensing lag.
- But with sensing lags of 0.5 s or less and followers that brake as hard as the leader, the 0.8 s gap is already
  safe without the link. Commercial ACC lags are in that range, and commercial systems do offer gaps near 0.8 s.
- So the defensible statement is narrower than "the link makes it safe": the link is what keeps a 0.8 s gap safe
  when a car reacts slowly (1 s) or cannot brake as hard as the car ahead. A lone automated car with fast sensors
  and equal brakes does not need it.
- Limits: one deterministic model, no sensor noise, no lane changes or cut-ins, identical cars, no message loss.

## Side finding for the SUMO layers

In SUMO a car under `setSpeed` brakes no harder than its comfortable `decel` (2.0 for the uniform AV) even when its
own car-following asks for more: in the first, SUMO-based version of this test the commanded followers ran into the
braking leader at 2.0 m/s^2. Any layer that holds a car on `setSpeed` (helpers, zipper, the guard's follower) can
stop it from emergency braking. This fits the guard's one collision at 80% share (its follower, under `setSpeed`,
hit its leader). `CloseFollow` and `QueueDischarge` only use `setTau` and are not affected.

## Lost, late and interrupted messages (added Dec 11, evening; Hudson: "yes add the packet loss test for the paper")

`python experiments/shared_brake_test.py --link-study`. Same model, 0.8 s gap, 29 m/s (65 mph), first car brakes at
9 m/s^2. The link sends each car's braking to the car behind 10 times a second. A follower uses the newest message
it has; one older than 0.5 s counts as no message. Random loss: 200 runs per case. "Fallback" = a pair whose link is
down already keeps the 1.5 s gap, so it meets the braking at 1.5 s with sensors only.

Followers brake as hard as the leader (9 m/s^2):

| Case | Sensing lag 0.3 s | 0.5 s | 1.0 s |
| --- | --- | --- | --- |
| Sensors only | safe | safe | 7 of 7 cars crash, up to 22 m/s |
| Perfect link | safe | safe | safe |
| Link late by 200 or 300 ms | safe | safe | safe |
| Random loss 10%, 30%, 50% | safe | safe | safe (0 of 200 runs) |
| Random loss 70% | safe | safe | crash in 6% of runs, up to 10 m/s |
| Random loss 90% | safe | safe | crash in 86% of runs, up to 19 m/s |
| Loss 50% and late by 300 ms | safe | safe | crash in 1.5% of runs, up to 6 m/s |
| Outage from the moment braking starts: 0.5 s | safe | safe | safe |
| ... 1 s | safe | safe | one touch at 0.7 m/s |
| ... 2 s | safe | safe | one crash at 10 m/s |
| Fallback (link down beforehand, pair at 1.5 s) | safe | safe | safe |

Followers brake weaker than the leader (6 against 9 m/s^2):

| Case | Sensing lag 0.3 s | 0.5 s | 1.0 s |
| --- | --- | --- | --- |
| Sensors only | 2 cars crash, up to 10 m/s | 3 cars, up to 13 m/s | 7 cars, up to 23 m/s |
| Perfect link | first follower touches at 0.7 m/s | same | same |
| Link late by 200 / 300 ms | first follower hits at 5 / 7 m/s | same | same |
| Any random loss, 10% and up | first follower hits in every run, 8.5 to 10.5 m/s | 8.7 to 12.7 m/s | 8.7 to 21 m/s |
| Outage 0.5 to 2 s from the start of braking | 1 to 2 cars, about 10 m/s | 11 to 13 m/s | 11 to 14 m/s |
| Fallback (pair at 1.5 s) | safe | safe | one crash at 9 m/s |

### Reading

1. With equal brakes the link tolerates a lot: up to 50% random loss and 300 ms of latency with no crash in 200
   runs, even for a car whose own sensing takes a full second. It stops being safe near 70% loss, or when the link
   is silent for 1 to 2 s exactly as the braking starts.
2. The fallback covers the outage it can see coming: a pair that already lost its link is at 1.5 s and safe. It
   cannot cover an outage that begins with the braking; no rule can widen a gap in zero time. The exposure is the
   pairs whose link fails in the same second as a hard stop ahead.
3. The larger risk is not the radio. If the follower brakes weaker than the leader (6 against 9 m/s^2), a 0.8 s gap
   at 65 mph is short of the stopping-distance difference: even a perfect link ends in a touch, and any lost or late
   message makes it a 5 to 10 m/s hit. The 0.8 s gap is only defensible between cars with matched braking, which
   the uniform AV has by assumption and a real mixed fleet does not.
4. Limits as above: one deterministic braking model, loss independent per message, no sensor noise, no cut-ins.
