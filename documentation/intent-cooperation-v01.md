# Intent cooperation v01: hivemind cars make room for each other's route lane changes (rules, no learning)

December 11, 2026 (America/Los_Angeles). Branch `claude/project-thread-uicn80`, built on the travel-time-to-goal
backend (`claude/project-thread-todnd7`, PR 115) merged with the route layer (`claude/project-thread-7oe3cz`).
Kinematic SUMO, not physics. Nothing was trained. **Status: built, safe in smoke runs, plugged into the metric
backend; not yet shown to help, and on SUMO-driven cars it makes missed splits worse (below).**

## Asked

The user: cars in the wrong lane with their exit near "would be able to chart an optimal path to the exit then the
other surrounding cars would be able to see that path and try to help make space", by "speeding up to make space
behind or slowing to make space in front"; "it shouldnt be like everything changes at once"; cars "form a sort of
priority queue based on importance". Then: "deadline is tomorrow. rl isn't necessary but hivemind cooperation is",
and "we dont need to get the actual metrics tomorrow we need the policy and simulaation to be ready for metrics to
be ran at a later time". The full design is the Claude Doc "Hivemind intent negotiation: design plan v01"; this is
its smallest working version.

## What was built

`traffic/intent_coop.py`, a behaviour layer for `experiments/goal_legs_run.py`:

- **Window** (the broadcast intent): a hivemind car whose lane does not lead on along its route knows how many lane
  changes it needs, which way, and how many metres it has left. `slack_s` = time left at its speed minus 3 s per
  change.
- **Priority** (`need_s`, seconds): `miss_cost_s x clamp(1 - slack / slack_full_s)`. Zero far from the split, full
  at it. Every listener computes it from the broadcast window; nothing is self-declared.
- **Ask** only when a neighbour blocks the change now and need is above `cost_s`.
- **Queue**: highest need first (then less slack, then car id). One job per car. One manoeuvre at a time into the
  same lane within `zone_m` (80 m).
- **Anchor, hole, pull**: the anchor is the car in the wanted lane that the asker will be behind once it is in. The
  **rear helper** (the hivemind car behind that place) opens a hole ahead of itself: it eases off at 1 m/s^2 at
  most, to at most 3 m/s under the car ahead of it, until the room holds a car with a time gap either side. The
  **front helper** (the anchor, if it is a hivemind car) pulls ahead at 0.8 m/s^2 at most, to at most 5 mph over its
  speed and never over the limit. The **asker** goes to its place behind the anchor; its lane change stays its
  driver's.
- **Who does not help**: a regular car (never), a car out of radio reach (250 m), a car with a lane change of its own
  to make, a rear helper with a regular car close behind it (1.5 s), a busy car.
- **End**: the asker changed lane (`changed`), its plan changed (`window_gone`), 30 s passed, or the cars are 90 m
  apart. The helper's speed goes back to its driver at once.
- **Safety**: on SUMO-driven cars every wish goes through `setSpeed`, which SUMO caps at its safe speed, and every
  lane change is SUMO's own, checked by SUMO. On policy cars a wish only bounds the driver's acceleration request;
  the environment's guard, rate limit, lane-change mask (1.5 s gaps) and safety override act on the result.

`tests/test_intent_coop.py`: 13 tests (priority, queue, the three speed wishes and their bounds, regular cars never
help, radio off means no help, a helper with its own lane change refuses, the job ends and hands speed back).

## How to run it

Every car SUMO's own driver (fast: about 0.1 s a step at 2,000 cars):

    python experiments/goal_legs_run.py --share 30 --seed 1 --behaviour none --out outputs/intent/off-s1
    python experiments/goal_legs_run.py --share 30 --seed 1 --behaviour traffic.intent_coop:IntentCoopSilent --out outputs/intent/silent-s1
    python experiments/goal_legs_run.py --share 30 --seed 1 --behaviour traffic.intent_coop:IntentCoop --out outputs/intent/on-s1

The sandbox's policy cars with the route layer (slow: about 0.5 s a step at 600 cars, 120 of them policy cars):

    python experiments/goal_legs_run.py --driver policy --driver-hook traffic.intent_coop:install --total 600 --share 50 \
        --seed 1 --behaviour none --out outputs/intent/route-only-s1          # the route layer alone (the baseline)
    python experiments/goal_legs_run.py --driver policy --driver-hook traffic.intent_coop:install --total 600 --share 50 \
        --seed 1 --behaviour traffic.intent_coop:IntentCoopPolicy --out outputs/intent/route-coop-s1
    # communication off: --behaviour traffic.intent_coop:IntentCoopPolicySilent

| Arm | `--behaviour` | What the hivemind cars do |
| --- | --- | --- |
| off | `none` | drive to their goals; no layer |
| comms off | `traffic.intent_coop:IntentCoopSilent` (`...PolicySilent`) | windows, needs and asks are counted; nobody hears, nobody helps. Drives as off |
| on | `traffic.intent_coop:IntentCoop` (`...Policy`) | the layer |
| ablations | `...:IntentCoopHoleOnly`, `...:IntentCoopHoleSlot` | rear helper only; rear helper and the asker's place, no pull |

Each run writes the backend's files (`legs.csv`, `cars.csv`, `samples.csv.gz`, `run.json`) and the layer's:
`intent_coop.json` (counts: asks, agreed, refusals by reason, ends by reason), `intent_coop_log.csv` (every job's
agree and end) and `intent_coop_trace.csv` (every job every 0.5 s: gaps and speeds, to look at one job). The paired
report is the backend's: `python experiments/goal_legs_report.py` on an off and an on folder of the same seed.
Requests made and received are on each leg row.

## Smoke runs (not results: 5 measured minutes, 1 to 3 seeds)

All on the LA sandbox, 2,000 cars, 600 of them hivemind (30%), every car SUMO's own driver, 1-minute warm-up then
5 minutes, in the cloud container. Missed splits and lost time are whole-run totals from `run.json` and `cars.csv`.

| Arm | Seed 1 | Seed 2 | Seed 3 | Collisions, teleports |
| --- | --- | --- | --- | --- |
| off (`none`): missed splits | 11 | 16 | 8 | 0, 0 |
| noise check (`NullNudge`: one car 0.3 m/s slower for one step) | 14 | | 9 | 0, 0 |
| **on, v4 (the default)** | **19** | **18** | **17** | 0, 0 |
| on, rear helper only (`IntentCoopHoleOnly`) | 22 | | 12 | 0, 0 |
| on, rear helper and asker's place (`IntentCoopHoleSlot`) | | | 18 | 0, 0 |
| earlier: v3 (hole, pull, asker left to SUMO) | 26 | 22 | | 0, 0 |
| earlier: v2 (asker held at its speed) | 24 | 31 | 34 | 0, 0 |

Lost time, hivemind cars / regular cars, seconds summed over the 5 minutes: off 47,068 / 82,335, 42,714 / 81,650 and
47,018 / 88,572 (seeds 1 to 3); on (v4) 48,794 / 85,116, 44,724 / 84,185 and 51,234 / 92,168. That is 4 to 9% more
for hivemind cars and 3 to 4% more for regular cars with the layer on.

What the layer did in a v4 run (seed 1): 327 asks, 177 jobs agreed, 79 ended with the asker having changed lane the
way it asked, 64 with its plan changed, 13 timed out; 230 times a car was too slow to ask.

**Pass marks (set by the project chat):**

| Mark | Result |
| --- | --- |
| No collisions | **met**: 0 collisions and 0 teleports in all 23 SUMO-driven smoke runs and in the policy-car run |
| Communication off drives as off | **met**: the same arrivals, missed splits and lost time to the second |
| Gaps are opened and used | **met as a count**: 75 to 86 askers per 5 minutes changed lane during a job (v4). Not shown that they would not have changed without it |
| Missed splits not worse than off | **not met on SUMO-driven cars**: 17 to 19 against 8 to 16, more in every paired run, and beyond the noise check on seed 3 |
| A delay reduction | **not met, and not measured properly**: lost time is 3 to 9% higher in these 5 minutes |

**Why, as far as it was traced.** SUMO's lane-change model already plans a car's route lane changes, already moves
its speed to find a gap, and already has the cars around it make room. A speed wish from outside works against it:
in v1 the helper followed the asker's speed down while SUMO slowed the asker to drop behind the helper. In v3, of 24
legs with a miss, 12 were askers in a job and 6 were helpers that missed their own split while helping. v4 measures
everything to one anchor car and refuses helpers that have a lane change of their own; that cut the misses from 22
to 34 down to 17 to 19, still above off. A hole also makes no new room in a lane: the cars behind the helper close
up, and the next asker upstream meets a denser lane. Not traced further.

**Policy cars with the route layer** (`IntentCoopPolicy`): one 2-minute run at 600 cars, 120 of them policy cars:
0 collisions, 0 teleports, 19 asks, 4 jobs agreed (926 refusals because the neighbour was a regular car: at a 20%
share few neighbours are hivemind). The route layer alone misses many splits for want of a 1.5 s gap (the route
thread's finding), so this is where the layer has the most to give. POLICY_PAIR_PLACEHOLDER

## Limits

- Smoke runs only: 5 minutes after a 1-minute warm-up, 1 to 3 seeds. No paired delay report was run; the backend's
  write-up says 10 minutes count only about 10% of legs.
- `miss_cost_s` is a constant (90 s), not the detour from the map. Messages arrive at once within reach: no loss,
  delay or relay. No lane preference for far-goal cars, no chains, nothing learned. The plan has all of these.
- A car slower than 5 m/s does not ask: a moving hole is no use to a car that stands.
- The coordination master (`TRAINING_COORDINATION.md`) has the plan's entry; nothing ran on the workstation.
