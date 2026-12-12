# Intent cooperation v01: hivemind cars make room for each other's route lane changes (rules, no learning)

December 11, 2026 (America/Los_Angeles). Branch `claude/project-thread-uicn80`, built on the travel-time-to-goal
backend (`claude/project-thread-todnd7`, PR 115) merged with the route layer (`claude/project-thread-7oe3cz`).
Kinematic SUMO, not physics. Nothing was trained. **Status: built for the sandbox's policy cars (the rule driver
with the route layer), safe in smoke runs, plugged into the metric backend with on / off / communication-off arms.
In a test scene of 20 policy cars it cuts the wait for a gap by 37% and missed splits from 31 to 18 (10 seeds);
on the whole model at an 80% and 100% share the wait is about halved (one seed each). Below.**

**Who is a hivemind car.** Only the policy-controlled cars: the sandbox's rule driver with the route layer
(`traffic/route_guard.py`). SUMO's own cars are regular traffic: they never ask, never help and never hear (the
user, December 11: "sumo cars shouldn't be using the hivemind stuff. it should only be the policy controlled one").

## Asked

The user: cars in the wrong lane with their exit near "would be able to chart an optimal path to the exit then the
other surrounding cars would be able to see that path and try to help make space", by "speeding up to make space
behind or slowing to make space in front"; "it shouldnt be like everything changes at once"; cars "form a sort of
priority queue based on importance". Then: "deadline is tomorrow. rl isn't necessary but hivemind cooperation is",
and "we dont need to get the actual metrics tomorrow we need the policy and simulaation to be ready for metrics to
be ran at a later time". The full design is the Claude Doc "Hivemind intent negotiation: design plan v01"; this is
its smallest working version.

## What was built

`traffic/intent_coop.py`, a behaviour layer for `experiments/goal_legs_run.py` (`IntentCoopPolicy`; the queue and
the manoeuvre are in its base class `IntentCoop`):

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
- **Who does not help**: a regular car (never), a car out of radio reach (250 m), a car whose own lane change is as urgent
  as the asker's or more (it helps only one that needs it 3 s more), a rear helper with a regular car close behind it (1.5 s), a busy car.
- **End**: the asker changed lane (`changed`), its plan changed (`window_gone`), 30 s passed, or the cars are 90 m
  apart. The helper's speed goes back to its driver at once.
- **How a wish reaches a car** (`IntentCoopPolicy`, `CoopDriver`): the layer never drives. The driver hook wraps the
  policy driver, and a helper's wish only bounds that driver's acceleration request: a rear helper's request is
  capped (it eases off at most 1 m/s^2 for the layer's sake), a front helper's is raised (at most 0.8 m/s^2, never
  above the environment's ceiling). The asker's speed and lane command stay the route layer's, which already seeks
  the gap. The environment's guard, rate limit, lane-change mask (1.5 s gaps) and safety override act on the result
  as on any request.
- **Window and blocking** come from the route layer and the environment: `RouteLanes.need` on the car's goal plan,
  from the distance at which the route layer starts to command the change, and the environment's own lane-change
  mask says whether the change is blocked now. The hole a rear helper opens is sized for the 1.5 s rule (1.8 s
  either side of the asker).

`tests/test_intent_coop.py`: 13 tests (priority, queue, the three speed wishes and their bounds, regular cars never
help, radio off means no help, a helper with its own lane change refuses, the job ends and hands speed back).

## How to run it

The hivemind cars are the sandbox's policy cars (`--driver policy`), and the driver hook puts the route layer and the
cooperation bound on their driver. `--behaviour` chooses the arm. The route layer is on in every arm, so "off" is
the route layer alone: the baseline the cooperation is judged against.

    # off: the route layer alone
    python experiments/goal_legs_run.py --driver policy --driver-hook traffic.intent_coop:install --total 600 --share 50 \
        --seed 1 --behaviour none --out outputs/intent/off-s1
    # communication off: windows, needs and asks are counted; nobody hears, nobody helps
    python experiments/goal_legs_run.py --driver policy --driver-hook traffic.intent_coop:install --total 600 --share 50 \
        --seed 1 --behaviour traffic.intent_coop:IntentCoopPolicySilent --out outputs/intent/silent-s1
    # on
    python experiments/goal_legs_run.py --driver policy --driver-hook traffic.intent_coop:install --total 600 --share 50 \
        --seed 1 --behaviour traffic.intent_coop:IntentCoopPolicy --out outputs/intent/on-s1

| Arm | `--behaviour` | What the hivemind (policy) cars do |
| --- | --- | --- |
| off | `none` | the rule driver with the route layer; no cooperation |
| communication off | `traffic.intent_coop:IntentCoopPolicySilent` | the same; windows, needs and asks are counted, nobody helps |
| on | `traffic.intent_coop:IntentCoopPolicy` | the cooperation layer |

Speed: a policy car costs far more than a SUMO car. In the cloud container, 600 cars with 300 policy cars take about
1.5 s a step (two runs side by side), so 3 minutes of traffic take about 45 minutes. Metric runs belong on the
16-core workstation.

Each run writes the backend's files (`legs.csv`, `cars.csv`, `samples.csv.gz`, `run.json`) and the layer's:
`intent_coop.json` (counts: asks, agreed, refusals by reason, ends by reason), `intent_coop_log.csv` (every job's
agree and end) and `intent_coop_trace.csv` (every job every 0.5 s: gaps and speeds, to look at one job). The paired
report is the backend's: `python experiments/goal_legs_report.py` on an off and an on folder of the same seed.
Requests made and received are on each leg row.

## The section scene: where cooperation is tested and tuned (not a result)

`experiments/coop_section.py`: 20 cars, **all policy cars**, started 400 to 600 m before a 5-lane split
(`w9000000001`, the first of `--list`), so nearly every refused lane change is refused behind another hivemind car.
It is `goal_legs_run.py` with the start places limited to that zone; a run of 60 s takes under a minute.

    python experiments/coop_section.py --list
    python experiments/coop_section.py --arm on --seed 1 --out outputs/intent/section/on-s1
    python experiments/coop_section.py --arms --seeds 1 2 3 4 5 6 7 8 9 10 --out outputs/intent/section/final

10 seeds, 60 s each, the layer as it is now (route layer at 4067916):

| | off | communication off | on |
| --- | --- | --- | --- |
| collisions / teleports | 0 / 0 | 0 / 0 | 0 / 0 |
| missed splits | 31 | 31 | 18 |
| seconds a needed change waited for a gap | not counted | 1,467.5 | 930.5 |
| asks / jobs / asker changed lane during the job | | 178 / 0 / 0 | 161 / 161 / 123 |

The wait is lower with the layer on in all 10 seeds (by 4 to 48%), missed splits are lower in 8 and equal in 2. Off
and communication off miss the same splits in every seed (they drive alike).

**Re-check on the route layer at 853b188** (merged later; seeds 1 to 6): 0 collisions; the wait 884.5 s with
communication off, 640.5 s on (28% less); missed splits 21 and 19; hard-braking car-steps 579 and 520. The wait
still falls; the gain in missed splits is smaller than on 4067916 (14 and 10 on the same six seeds). That route
layer has a tie-break of its own for two level cars that each need the other's lane; it and this layer's priority
order both decided who yields there.

**One rule for who yields** (`CoopDriver._who_yields`, `goes_first`): with communication on, of two level hivemind
cars the one whose change is needed more pulls ahead and the other eases off (by name only when they need it
alike), and a level car in the asker's job eases off behind an asker that goes first. With communication off, and
with the layer off, the route layer's rule by name applies untouched; `traffic/route_guard.py` is not edited. Same
six seeds, on: 0 collisions, the wait 635.5 s, missed splits 18, 63 askers changed lane during a job (54 before).
No worse and one rule; the difference to before is within what six seeds show.

### What was wrong, and the fix (the engineering read)

- **Symptom.** In this scene the first version cut the wait by 11% (668 s to 596 s, 5 seeds). Two rounds of
  settings (queue zone 80, 40, 20, 0 m; easing 1.0 or 1.5 m/s^2; pull 0.8 or 1.2 m/s^2; the helper margin) moved it
  between 553 and 625 s: nothing.
- **Evidence.** 70% of the waiting (400 of 567 s) passed while the car was in a job, so who is asked was not the
  limit; what helpers do was. Read from the environment's own gap checks during jobs (two seeds): of the moments
  the car ahead refused the change, it was the job's front helper in 35 to 38%; of the moments the car behind
  refused it, it was the job's rear helper in 31 to 40%, and in 36 to 39% it was the job's FRONT helper.
- **Root cause.** Roles were given once, at the ask, from the positions at that moment. The asker's own route layer
  then moves it against its neighbours (it eases off behind a car beside it, or pulls ahead of the car behind), so
  half a second later the "car ahead" is often behind. A front helper that is behind and still pulling ahead closes
  the gap it was to open. The protocol was sound; the controller acted on stale geometry.
- **Fix.** `IntentCoopPolicy._update_job`: at every decision (0.5 s) the helpers are chosen again from who is in the
  way now: the car whose gap ahead refuses the change pulls ahead, the car behind in the wanted lane eases off under
  the asker's speed until it is 1.8 s behind. Both agree with what the route layer has the asker do. The queue zone
  is 20 m when every car is ours (80 m left a third of the waiting in the queue).
- **A bug of mine on the way.** One edit dropped the policy cars' `_command`, so for three runs helper wishes went
  to SUMO's `setSpeed` and not to the driver's bound; two runs with different settings gave identical numbers, which
  is how it showed. Restored, with a test (`test_a_policy_car_wish_goes_to_the_driver_bound_and_never_to_sumo`).
  Those three runs are not in the table.
### What helping costs (the same 10 seeds, measured by the layer in every arm)

| all 20 cars, 93,444 car-steps | communication off | on |
| --- | --- | --- |
| car-steps braking harder than 3 m/s^2 | 754 | 667 |
| car-steps with jerk over 10 m/s^3 | 265 | 186 |

| per help (on) | rear helper (eases off) | front helper (pulls ahead) |
| --- | --- | --- |
| helps | 109 | 135 |
| position lost, mean / typical seed's median (m) | 15.8 / 10.2 | 1.1 / -0.6 |
| largest (m) | 104 | 111 |
| seconds helping, mean | 4.5 | 4.1 |
| helps with a step braking harder than 3 m/s^2 | 3 | 5 |
| helps with jerk over 10 m/s^3 | 2 | 11 |

Braking and jerk are lower with the layer on, not higher: cars that get their gap stop easing and holding beside
it. The layer never asks a helper for more than 1 m/s^2 of easing; the 8 helps with hard braking are the driver's
or the environment's own (a car ahead), during a help. Position lost is against holding the speed the helper had
when the help began, counted until it is back at that speed (10 s at most after release), so it also counts
slowing for any other reason: an upper bound, and the large values are that. About 16 m is about one second of
travel. Nothing was tuned down. Written per run to `intent_coop.json` (`help_costs`, and `hard_brake_steps`,
`jerk_over_10_steps`, `car_steps` in `counts`).

## The whole model at an 80% and 100% share, regular cars mixed in (smoke runs: one seed, 2 minutes)

LA sandbox, 300 cars, seed 1, warm-up 0, route layer at 4067916, the layer as it is now.
`python experiments/goal_legs_run.py --driver policy --driver-hook traffic.intent_coop:install --total 300 --share 80
--seed 1 --minutes 2 --warmup 0 --behaviour traffic.intent_coop:IntentCoopPolicy` (and `...Silent`, and `--share 100`).

| | 80%: comm. off | 80%: on | 100%: comm. off | 100%: on |
| --- | --- | --- | --- | --- |
| policy / regular cars | 240 / 60 | 240 / 60 | 300 / 0 | 300 / 0 |
| collisions / teleports | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| missed splits | 9 | 8 | 16 | 13 |
| arrivals | 8 | 8 | 11 | 11 |
| seconds a needed change waited for a gap | 195 | 91 | 203 | 112 |
| lost time, hivemind / regular (s) | 6,476 / 420 | 6,497 / 421 | 8,384 / 0 | 8,456 / 0 |
| asks / jobs / asker changed lane during the job | 19 / 0 / 0 | 18 / 17 / 14 | 24 / 0 / 0 | 25 / 24 / 18 |

The wait for a gap is about halved with regular cars in the traffic and without; missed splits are 1 and 3 lower;
lost time is the same within 1%. One seed each: the direction agrees with the section scene's 10 seeds, the sizes
are not established. The paired delay report over seeds and shares is the share sweep's
(`experiments/share_sweep.py`, another branch), not run here.

**Pass marks now:** 0 collisions: met in every run. Missed splits not worse: met (lower or equal in every pair
since the fix). Visibly opening gaps: met in the section scene (10 of 10 seeds) and in both whole-model pairs.
Missed splits clearly below the route layer alone: met in the section scene (31 to 18); on the whole model the two
pairs point the same way but one seed does not show it.

## Earlier policy-car smoke runs on the whole model at a 50% share (before the fix above)

Smoke runs, not results: one seed, minutes long, warm-up 0, in the cloud container. LA sandbox, policy cars
(`rule:hivemind-v20-ramp`) with the route layer as hivemind cars at a 50% share, SUMO's cars as regular traffic.

**Run 2, the layer as it is now** (400 cars, 200 hivemind, 3 minutes, seed 1, route layer at 96a5080):

| | communication off | on |
| --- | --- | --- |
| collisions / teleports | 0 / 0 | 0 / 0 |
| arrivals | 20 | 20 |
| missed splits | 45 | 45 |
| lost time, hivemind / regular (s) | 9,718 / 2,805 | 9,701 / 2,784 |
| decisions with a route change refused for a gap (each 0.5 s) | 444 | 383 |
| of the cars in the way: hivemind | 131 | 62 |
| of the cars in the way: regular | 437 | 418 |
| asks / agreed | 18 / 0 | 19 / 8 |
| jobs ended: asker changed lane / window gone / moved apart / timeout | | 4 / 1 / 2 / 1 |

**Run 1, before the fixes below** (600 cars, 300 hivemind, 3 minutes, seed 1, route layer at 2453b6f): route layer
alone 72 missed splits, with cooperation 73; 0 collisions and 0 teleports both; 52 asks, 28 agreed.

**Pass marks (set by the project chat), on this configuration:**

| Pass mark | Met? |
| --- | --- |
| No collisions (0 contacts) | **Yes**: 0 collisions, 0 teleports in every policy-car run (5 runs) |
| Missed splits not worse | **Yes, and no better**: 45 and 45; 72 and 73 |
| Missed splits clearly below the route layer alone | **No** |
| Visibly opening gaps | **In part**: 4 of 8 helped cars changed lane during the help; the time a change waited behind a hivemind car fell from 131 to 62 decisions, behind a regular car it did not move (437, 418). One seed and 8 jobs: a direction, not a size |

**Why missed splits do not move** (a traced 1-minute run, 400 cars, each car's last 20 s kept): of 15 missed splits,
13 came from cars whose route layer was not asking for a lane change at any decision in the 20 s before, so there was
nothing for a neighbour to help with; 2 were refused for a gap, mostly behind regular cars. In the same run 5,071 of
6,119 asking decisions were refused for a gap, and in run 2 about three in four cars in the way were regular cars,
which never help. So at this share, in this scene, the layer can reach a small part of the waiting and almost none
of the misses. The 13 were passed to the route-following thread. Missed splits are a blunt measure of cooperation
here; the direct one is the time a route change waits for a gap (`blocked_decisions`, `blocked_by_hivemind` in
`intent_coop.json`, counted alike with communication off), next to the backend's delay per leg.

**Found and fixed between run 1 and run 2:**

- A policy car's lane change takes several steps; the window closes when it starts, so run 1 logged every
  successful change as `window_gone` (0 `changed`). A change under way now ends the job as `changed`.
- "Blocked" was the environment's mask alone, which also refuses for the cool-down and the runway; no neighbour can
  help with those. It is now a refusal for the car ahead or behind in the wanted lane (`maneuver_gap_evidence`,
  as the route layer reads it), and the two neighbours are the environment's own.
- A helper with any lane change of its own refused. With the route layer commanding changes from 1,500 m, most cars
  have one. Now the priority order decides: it helps an asker whose need is at least 3 s greater than its own
  (`help_margin_s`), and stops when that turns.
- A rear helper that was alone in the asker's way did nothing (the hole was measured to its own leader, far ahead).
  It now eases off under the asker's speed until it is 1.8 s behind, while the route layer has the asker pull ahead.

## Development runs on SUMO-driven cars (not a hivemind configuration, kept as the record)

Before the user's correction the layer was first developed with a seeded 30% of SUMO's own cars as the hivemind cars
(the base class `IntentCoop`, through `setSpeed`). That is no longer a configuration: SUMO's cars are regular
traffic. The runs are kept because they are where the manoeuvre's design came from, and because they failed a pass
mark. LA sandbox, 2,000 cars, 600 of them the stand-in hivemind cars, 1-minute warm-up then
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

On these cars: 0 collisions and 0 teleports in all 23 runs; communication off drove exactly as off; 75 to 86
askers per 5 minutes changed lane during a job; and **missed splits were higher with the layer on in every paired
run** (beyond the noise check on seed 3), with lost time 3 to 9% higher.

**Why, as far as it was traced.** SUMO's lane-change model already plans a car's route lane changes, already moves
its speed to find a gap, and already has the cars around it make room. A speed wish from outside works against it:
in v1 the helper followed the asker's speed down while SUMO slowed the asker to drop behind the helper. In v3, of 24
legs with a miss, 12 were askers in a job and 6 were helpers that missed their own split while helping. v4 measures
everything to one anchor car and refuses helpers that have a lane change of their own; that cut the misses from 22
to 34 down to 17 to 19, still above off. A hole also makes no new room in a lane: the cars behind the helper close
up, and the next asker upstream meets a denser lane. Not traced further.

That lesson carries over: a helper's speed must not work against the asker's own gap seeking. On policy cars the
asker's gap seeking is the route layer's, in this repository, and can be read and matched.

## Limits

- Smoke runs only, minutes long, one seed on policy cars. No paired delay report was run; the backend's write-up
  says 10 minutes count only about 10% of legs.
- `miss_cost_s` is a constant (90 s), not the detour from the map. Messages arrive at once within reach: no loss,
  delay or relay. No lane preference for far-goal cars, no chains, nothing learned. The plan has all of these.
- A car slower than 5 m/s does not ask: a moving hole is no use to a car that stands.
- The coordination master (`TRAINING_COORDINATION.md`) has the plan's entry; nothing ran on the workstation.
