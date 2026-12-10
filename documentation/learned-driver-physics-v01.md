# Learned driver in physics: record v01

December 10, 2026. Branch `2026-12-03-isaac-live-test`.

The user, after problem stop 2 of the learned-driver goal: "once that's done. try doing tests with the actual
physics loop to make sure it actually works with physics and we're not wasting time". This is the test of
goal-file sections 14 and 18 (`documentation/learned-driver-goal-v01.md`). It is not part of the SUMO goal: the
SUMO pass mark was not met on a confirmation set, and nothing here changes that.

## Short answer

At the four LA ramps, one development seed each, the learned network `d10-wide` drives PhysX cars about as its
teacher (the rule driver `rule:hivemind-v20-ramp`) does: every run finished its 180 s with no collision, no body
contact, no stalled car, and PhysX followed the network's commands as closely as the rule driver's. So the
imitation work carries over to physics at the ramps.

Three things to know with that:

1. **One failure that exists only in physics.** At Pasadena a network car braked from 38 mph to a full stop in
   3.7 s after one forced hard-braking step. A rear wheel locked, PhysX braked harder than commanded, and every
   layer builds the next command from the measured braking, so the command could not climb back. The rule driver's
   own recorded request in those moments was the same, so this is a fault of the car model and the command rule
   that the network meets more often (it has more forced-braking moments), not a fault of the network alone.
2. **The physics scene had to be repaired first, in the runner only.** The stock physics scene has not started
   since December 7 (one keyword it was never taught), and its put-backs are the old ones, which by themselves
   make every car slow at the merge with no physics involved.
3. **It is four ramps, one seed, 180 s.** That shows "works" or "breaks", not rates. The whole LA loop has no
   PhysX scene yet; the user has asked for that test next.

## What was run

PHYSICS runs: the 24 policy cars are PhysX vehicles on the rounded copy of the 3D LA road, tracked by the physics
server's C3 controller; SUMO moves every other car; 1,500 cars in the scene; decisions stay 2D, as in SUMO.
Runner: `experiments/learned_driver_physics.py`. Seed 873 (a development seed), 180 s, merge node and SUMO driver
settings of the SUMO scene the network was fitted in, put-backs of the SUMO scene (`--put-backs sumo`).

Code checks (`--controller ideal`): the same scene with exact commands and no Isaac. These are SUMO only, not
physics, and are labelled so in their results.

"Acceptable" in the user's earlier sentence and "2D" are my reading: the test was run with the best network
although the pass mark was not met, and "2D" means the environment's guard, the rule driver's cooperative layer
and the network see lanes and positions along them, never the 3D pose.

## Results at the four ramps (PhysX, seed 873, 180 s)

Passes are trips through the merge area, counted whole (see "Measures"). Flags are decisions where the measured
acceleration missed the command by more than 0.05 m/s². The guard column is the share of decisions where the
environment changed the command.

| Ramp | Driver | Finished 180 s | Collisions | Stalls | Flags | Guard | Passes | Lost 10 mph+ | Lost 20 mph+ | Hard-brake steps | Policy cars, mph | Closest bodies |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Adams | rule | yes | 0 | 0 | 58 (0.15%) | 0.00% | 52 | 0 | 0 | 0 | 49.8 | 1.43 m |
| Adams | network | yes | 0 | 0 | 80 (0.21%) | 0.02% | 52 | 0 | 0 | 0 | 49.5 | 1.38 m |
| Centre | rule | yes | 0 | 0 | 25 (0.06%) | 0.00% | 46 | 0 | 0 | 0 | 54.0 | 1.38 m |
| Centre | network | yes | 0 | 0 | 79 (0.19%) | 0.01% | 39 | 0 | 0 | 0 | 53.1 | 1.38 m |
| Pasadena | rule | yes | 0 | 0 | 287 (0.67%) | 0.00% | 44 | 10 | 3 | 27 | 51.2 | 1.41 m |
| Pasadena | network | yes | 0 | 0 | 397 (0.93%) | 0.30% | 43 | 15 | 4 | 121 | 50.7 | 1.39 m |
| NW loop | rule | yes | 0 | 0 | 427 (1.13%) | 0.00% | 45 | 0 | 0 | 0 | 53.0 | 1.37 m |
| NW loop | network | yes | 0 | 0 | 645 (1.74%) | 0.11% | 43 | 0 | 0 | 6 | 52.8 | 1.36 m |

The same seed in SUMO (kinematic), for scale: Adams 53 passes and none slowed with either driver; Pasadena rule
driver 15 passes lost 10 mph or more and the network 3; NW loop none with either. So at Pasadena the two drivers
swap places between SUMO and physics on this one seed (15 and 3 in SUMO, 10 and 15 in physics): one seed does not
rank them there.

How closely PhysX followed the commands (all decisions of the 24 cars):

| Ramp | Driver | Miss between measured and commanded acceleration: median, 99th percentile | Command change per decision, mean | Side error, 99th percentile | Hard-braking episodes | Ended in a stop |
|---|---|---|---|---|---|---|
| Adams | rule | 0.004, 0.035 m/s² | 0.011 m/s² | 0.07 m | 0 | 0 |
| Adams | network | 0.005, 0.037 | 0.025 | 0.07 m | 0 | 0 |
| Centre | rule | 0.002, 0.036 | 0.020 | 0.11 m | 0 | 0 |
| Centre | network | 0.003, 0.039 | 0.040 | 0.11 m | 0 | 0 |
| Pasadena | rule | 0.003, 0.043 | 0.020 | 0.14 m | 2 | 0 |
| Pasadena | network | 0.004, 0.046 | 0.037 | 0.13 m | 7 | 1 |
| NW loop | rule | 0.002, 0.057 | 0.030 | 0.19 m | 0 | 0 |
| NW loop | network | 0.004, 0.061 | 0.044 | 0.19 m | 1 | 0 |

Read: the network changes its command about twice as much from one decision to the next as the rule driver, and
PhysX still follows it to within a few hundredths of a m/s². Its flag share is higher at every ramp (0.19 to
1.74% against 0.06 to 1.13%). The earlier physics records used "under 1%" as the line; the NW loop is over it with
both drivers (flags there are the road, as in the earlier records: no stall this time, against 30 and 71 stalls
with the older driver).

No collision was reported by SUMO, and the body-to-body measure (PhysX body 5.0 x 2.21 m, every pair with a
policy car, after the warm-up) never came under 1.36 m. SUMO's own cars have no colliders in PhysX, which is why
that measure was added.

## The one physics-only failure: braking to a stop after a locked wheel

Pasadena, network run, policy car `agent_7`, t = 168.1 s (measured, from `physics-cars.jsonl` and the run's
samples):

- The car is on the ramp at 37.7 mph, 26 m before the merge point. A car merges 23 m ahead and the environment's
  ceiling forces one step of -4.5 m/s² (the forced-braking moment known from the SUMO record, section 15).
- In SUMO that moment costs about 8 mph, because the request rises 0.3 m/s² a decision.
- In PhysX the rear wheels lock at the second -4.5 step (slip -0.99, wheel speed 0) and the car brakes at 5.3 to
  4.5 m/s², up to 0.8 m/s² harder than commanded.
- The rule driver keeps its request within 0.3 m/s² of the measured acceleration, the network adds its output to
  the measured acceleration, and the environment's comfort limit is recorded on the same steps (cause
  `comfort_rate_limit`; that it also ties the command to the measured value is my reading of the log). With the measured braking 0.4 to
  0.8 beyond the command, none of them can ask for less braking than about the last command. The command creeps
  from -4.5 to -4.15 over 3.5 s and the car stops (34 locked-wheel steps), then pulls away at once.
- The rule driver's own request, recorded at every one of those steps, was -4.5 to -4.2: the teacher would have
  asked the same. In the same seconds its terms wanted +1.8.

So the latch is in the car model (a rear wheel that locks at -4.5 m/s², already found in the physics plan's
tire work) together with the "stay near the measured acceleration" rule. It was triggered once in eight ramp
runs. The network makes it more likely because it has more forced-braking moments: 7 hard-braking episodes at
Pasadena against the rule driver's 2 (6 of the 7 recovered in 1.0 to 1.9 s without a locked wheel, losing 6 to
14 mph, like the rule driver's two).

Inferred, not tested: the rule driver would stop the same way if a wheel locked under it. Not tried: a command
rule that releases the brake when a wheel is locked, or a tire change (both need the user's yes; the tire is the
road session's open item).

## What had to be fixed before any run

Found by a read-only pre-flight (five readers, each suspected fault checked by a second reader), then confirmed by
running:

1. The physics scene was never updated for the zipper merge of December 7 (`d37c1c9`). `LaPolicyLoop.restart`
   passes `entries_from`, and `LivePhysicsLoop.__init__` does not take it. **The stock physics scene
   (`la_physics_loop_class`, `scripts/live_physics_smoke.py`, the live server's physics mode) fails the same way
   at construction.** Not fixed: `traffic/live_physics.py` is not edited. The fix there would be one keyword.
2. With the keyword passed, `declare_ramp_entries` could not rebuild the physics lane graph.
3. With that fixed, the Isaac server refused the zipper copy of the network: the rounded road's manifest is
   pinned to the network as cut. Only the merge node's type differs between the two, and the server uses the
   network file for that check alone.

`experiments/learned_driver_physics.py` carries the three fixes in its own classes. It also checks, after the
scene is built, that the driver is `rule:hivemind-v20-ramp`, that the yield entries are declared and that the
put-backs are the ones asked for.

## The physics scene's put-backs, not physics, slow the merge

The physics scene kept the put-backs from before December 8 (no wait for room, no timed ramp entry). At Adams,
seed 873, rule driver:

| Run | Put-backs | Passes | Lost 10 mph+ | Policy cars, mph |
|---|---|---|---|---|
| PhysX | physics scene's | 58 | 57 | 47.2 |
| Exact commands, no Isaac | physics scene's | 47 | 44 | 42.9 |
| Exact commands, no Isaac | SUMO scene's | 53 | 0 | 49.9 |
| PhysX | SUMO scene's | 52 | 0 | 49.8 |
| SUMO twin (kinematic) | SUMO scene's | 53 | 0 | 50.1 |

With the old put-backs the right lane drops to about 23 mph at the merge with or without PhysX, and PhysX follows
those commands exactly. With the SUMO scene's put-backs (the runner's `--put-backs sumo`, a new env subclass,
nothing under `traffic/` edited) the PhysX run matches the SUMO twin. All eight ramp runs above use them. The
network was also driven once with the old put-backs at Adams: 180 s, no collision, no stall, flags 0.30%
(rule driver 0.18%), 57 of 62 passes slow against 57 of 58.

## Measures

- `passes`, `lost_N_mph` in `result.json` are the SUMO measure unchanged. It drops a pass when a 0.1 s sample
  lands on a 0.3 m junction lane inside the area (about 3 passes in 10 at Adams, in SUMO runs too; found by the
  second review). The tables here count passes whole (`*_whole` keys from schema v03, or
  `outputs/learned-driver/jobs/phystable.py` for the earlier runs).
- `guard_share` is counted from the environment's own per-decision record and leaves out PhysX tracking flags;
  `override_share` is both together.
- `clearance` is the least body-to-body distance after the warm-up; `clearance_whole_run` covers the whole run
  (schema v03, so the Adams runs have only the first).
- Shares cover the whole run; trips and speeds are after the 30 s warm-up.

## Runs and cost

| Runs | Count | Wall time |
|---|---|---|
| PhysX, SUMO scene's put-backs: 4 ramps x 2 drivers | 8 | 4,743.8 s |
| PhysX, physics scene's put-backs: Adams x 2 drivers | 2 | 1,434.2 s |
| Exact commands, no Isaac (code checks and controls) | 5 | 708.6 s |
| Total | 15 | 6,886.6 s |

A PhysX run of 180 s took 496 to 744 s (0.24 to 0.36 of real time). None of this is charged to the SUMO cap
(197,048.4 s of 197,000 s, unchanged). Run folders: `outputs/learned-driver/physics/` (untracked). One clip was
looked at and sent: `outputs/learned-driver/clips/physics-adams-s873-d10.mp4` (PHYSICS, drawn from above, rule
driver over network, Adams, run seconds 30 to 90).

Helpers (untracked, `outputs/learned-driver/jobs/`): `phystable.py` (the tables), `physcmp.py` (tracking),
`hardbrake.py` (hard-braking episodes), `physics-chain.sh` (the queue).

## What this does not show

- Rates. One seed a ramp cannot rank the drivers (Pasadena's slow trips swap between SUMO and physics).
- The LA loop. No PhysX scene exists for it; the user asked on December 10 to test there too ("once ready, make
  sure you also test on the simulation loop we were using before"), which is the next step.
- Standing starts beyond the one stop, lane changes under load, more than 24 PhysX cars, the road as built
  (only the rounded copy), other seeds.

## Waiting on the user

- Fix the stock physics scene (one keyword in `traffic/live_physics.py`, plus two small changes for the zipper
  merge), or leave it broken and keep the fixes in the runner.
- The locked-wheel stop: test a brake-release rule or wait for the road session's tire work.
