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
