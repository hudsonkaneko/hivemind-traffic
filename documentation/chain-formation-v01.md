# Chain formation, rule baseline v01, and the RL headroom check on the join decision

December 10 to 11, 2026. Branch `claude/project-thread-6zbm11`, built on `2026-12-03-la-live-loop` (the LA sandbox).
Kinematic SUMO, not physics. Nothing was trained.

## What was asked

The user: "essentially i want the sumo cars to be moving like regular traffic then the hivemind vehicles should tend
to try and get near similar hivemind vehicles so they can follow each other in a sort of chain". The agreed plan:
opportunistic joining only (no chasing), four radio roles, rules first, measure against a no-chaining baseline over a
10% to 50% hivemind share, then check whether RL has headroom on the join decision. Later: "check feasability of the
chain join decision" (an RL headroom check with no training, like the RL picker's Stage 0).

## What was built

- `traffic/chain_formation.py`: the layer. Every car is one of SUMO's own drivers (the sandbox's per-car drivers);
  a hivemind car is steered through TraCI only while it approaches a peer, follows one, or leaves a chain. With the
  layer off, the same cars are the no-chaining baseline.
  - **Looking**: SUMO drives. Every second the car compares broadcasts. A peer is taken only if it is at most 300 m
    ahead along the car's own route, in the same or the next lane, catchable within 120 s at no more than flow speed
    + 5 mph, with routes shared for the catch plus 1.5 km, no other car between them in that lane, and a line of
    fewer than 8. Of those, the soonest caught.
  - **Approaching**: the driver's wished speed is raised to flow + 5 mph and SUMO's own car-following closes the
    gap. One lane change at most. Given up after 30 s without closing 10 m, or 150 s.
  - **In chain**: within 2 s of the peer, the hive-mind gap table (`traffic/hivemind_gaps.py`, 0.6 s, the peer's
    planned acceleration over the radio) drives the car behind a `FollowController` interface, where the RL
    close-following controller plugs in later. SUMO's safe speed stays on underneath with its time gap lowered to
    0.4 s. Normal 1.5 s gap within 400 m of an on-ramp join and with a regular car close behind, opened at 1 m/s^2
    at most. When the peer changes lane, the follower follows it into that lane (regroup, 8 s).
  - **Leaving**: when the routes part within 600 m, the gap reopens gently and SUMO takes the car back. The car's
    own time gap returns over about 12 s, not at once.
- `experiments/chain_formation_run.py`, `experiments/chain_formation_sweep.py`: one run, and the sweep.
- `experiments/chain_formation_video.py`: the top-down video.
- `experiments/chain_join_headroom.py`, `experiments/chain_join_headroom_report.py`: the headroom check.
- `tests/test_chain_formation.py`: the join check, route arithmetic and the follow controller (5 tests).
- `traffic/la_sandbox.py`: one change. Cars listed in `env.committed` keep the routes the layer plans, instead of
  SUMO's split choice by lane. Nothing changes when the list is empty.

## Results: the sweep (2,000 cars, the whole LA model, 2 min warm-up then 10 min measured, seeds 1 and 2)

Final rules (`a` in the sweep; now the default). Means of the two seeds:

| Hivemind share | Hivemind cars in a chain | Mean chain length | Median / mean link life | Regular mph (no chaining) | Regular hard brakes per car-hour (no chaining) | Regular time stopped (no chaining) | Hivemind mph (no chaining) | Collisions |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 10% | 12.8% | 2.17 | 15 s / 40 s | 42.93 (42.71) | 16.3 (16.0) | 0.10% (0.14%) | 42.28 (41.83) | 0 |
| 30% | 22.2% | 2.44 | 15 s / 39 s | 42.66 (42.83) | 19.7 (19.0) | 0.30% (0.36%) | 40.65 (41.18) | 0 |
| 50% | 25.4% | 2.56 | 12 s / 34 s | 42.08 (42.50) | 22.8 (22.0) | 1.05% (0.40%) | 38.72 (41.12) | 1 event, 2 cars |

"In a chain": linked to a hivemind car directly ahead or behind at a time gap of 1 s or less, at 5 m/s or more,
measured the same way with the layer off (0.0 to 0.1% there). Hard brake: -3 m/s^2 or harder.

What this says, plainly:

- **At 10% and 30% the chains cost regular traffic nothing measurable.** Speed within 0.5%, hard braking within 4%,
  both inside the seed-to-seed spread.
- **At 50% there is a cost.** Seed 1 lost 1.0 mph of regular speed (2.3%) with a standing queue at one funnel
  (`w9000000012`). Seed 2 lost nothing. One collision (two cars, a hivemind car in a chain role) in seed 2.
- **Chains are short and short-lived.** Mean 2.2 to 2.6 cars, a median link of 12 to 15 s. The LA model splits and
  joins every few hundred metres, so routes and lanes part often.
- **The hivemind cars pay a little themselves**: 0.5 mph slower at 30% and 2.4 mph at 50%, and they change lanes
  about 1.5 times as often (approach and regroup changes).
- The ceiling on the share in chains (about 25%) comes from the opportunistic rule: most candidate peers fail on
  speed (the peer is already faster than flow + 5 mph), lane, or route.

The road there (kept, because it is the part a reviewer will ask about):

| Version | What changed | 30% share, seed 1 (3 min probes, then 10 min) | Verdict |
| --- | --- | --- | --- |
| v1 | Chase with SUMO's safe speed off in chains | regular 43.6 to 39.3 mph, hard brakes x1.8, 1 collision | chasing hurts traffic |
| v2 to v5 | Clear-path check, SUMO safety kept in chains, gentle approach through the wished speed, gap released slowly, ramp courtesy gap | regular speed within 1.5%, hard brakes still +40 to 60% | better |
| v6 to v8 | Breaks traced: 98% are lane changes at splits, not cut-ins. Regroup added | regular speed ≈ baseline in 3 min probes | ... |
| sweep v01 (v8, 10 min) | | jams: regular stopped 0.8 to 2.2% vs 0.15%, speed -2.8% at 20% | stopped the sweep |
| `c` | no regroup, SUMO's lane-change speed adaptation | 30%: stopped 1.1%; 50%: regular 37.8 mph (-11%) | rejected |
| **`a` (final)** | lane changes only into a safe gap, never slowing down to make one | table above | kept |

The cause of the jams was SUMO's "adapt speed to make a TraCI lane change": a car told to change lane slowed down in
its lane until a gap opened, and at 30 to 50% hivemind share enough cars did it to start queues.

Outputs: `outputs/chain-formation/sweep-v02/` (`table.md`, `results.json`, `sweep.png`, one folder per run). The
partial first sweep is in `outputs/chain-formation/sweep-v01/`. Video: `chains_30pct.mp4` (60 s of the 30%
scene at 2x, camera on one chain).

## Results: is there RL headroom on the join decision?

Method (`experiments/chain_join_headroom.py`). On fixed seeds, at six decision times per run, the process is
forked once per alternative. libsumo runs in the process, so every fork starts from an exact copy (two forks of
the rule's own choice give identical results, checked). SUMO's own save and load was tried first and dropped:
restored worlds lost 10 to 20% of regular distance and had collisions the straight run did not. Up to 12 decision
cars per time, at least 1 km apart, have alternatives forced at once:

- looking cars the rule sends after a peer: `never` (no join), `delay15`, `second` (the second-best peer);
- looking cars the rule holds back: `chase` (the nearest peer within 450 m that fails only on speed, time or range,
  with up to 10 mph over flow);
- approaching cars: `abandon` now, `patient` (no give-up limit);
- every car: `null`, the rule's choice with the car 0.3 m/s slower for one step, the noise of a trivial change.

Outcome over 60 s, on the cars within 300 m of the decision car: chain car-seconds of hivemind cars, regular cars'
hard-brake onsets, regular cars' distance. Score = chain car-s - 10 x hard brakes + 50 x regular km (stated
weights, a choice). An alternative "beats" the rule when its score gain is above the 90th percentile of the null's
absolute change.

At 30% share (82 decisions, 167 forced alternatives, 2 seeds): **16 of 167 alternatives (10%) beat the rule**,
in 8 of 82 decisions. That is about the rate a trivial perturbation crosses the same line by chance, since the
threshold is the null's own 90th percentile (the null itself: 5 of 82). Per decision type:

| Decision | Alternative | n | Beats rule | Worse than rule | Pareto-better | Mean change in chain car-s | Own chain s | Regular hard brakes | Regular km | Score |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| looking | chase | 68 | 5 (7%) | 7 (10%) | 6 | +0.5 | -0.4 | +0.28 | +0.006 | -2.0 |
| looking | delay15 | 22 | 3 (14%) | 2 (9%) | 3 | -2.7 | -0.7 | -1.23 | -0.009 | +9.1 |
| looking | never | 22 | 3 (14%) | 2 (9%) | 4 | -0.8 | -0.2 | -1.23 | -0.015 | +10.8 |
| looking | null | 70 | 4 (6%) | 3 (4%) | 5 | -0.2 | +0.1 | -0.27 | +0.037 | +4.4 |
| looking | second | 31 | 2 (6%) | 4 (13%) | 1 | +1.3 | -0.3 | +1.29 | -0.035 | -13.4 |
| approaching | abandon | 12 | 2 (17%) | 2 (17%) | 1 | -7.4 | +1.8 | -1.33 | -0.039 | +3.9 |
| approaching | null | 12 | 1 (8%) | 0 (0%) | 1 | -1.0 | +0.0 | -1.58 | +0.015 | +15.6 |
| approaching | patient | 12 | 1 (8%) | 0 (0%) | 2 | -0.8 | -0.2 | -1.67 | +0.043 | +18.0 |

At 50% share, where the rules do cost regular traffic (69 decisions, 158 forced alternatives, 2 seeds): **15 of 158
(9%) beat the rule**, in 6 of 69 decisions. Across both shares: 35 of 325 (11%), in 16 of 151 decisions.

| Decision | Alternative | n | Beats rule | Worse than rule | Pareto-better | Mean change in chain car-s | Own chain s | Regular hard brakes | Regular km | Score |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| looking | chase | 62 | 4 (6%) | 5 (8%) | 8 | -1.5 | +0.1 | +0.52 | -0.019 | -7.6 |
| looking | delay15 | 27 | 4 (15%) | 5 (19%) | 7 | -4.0 | +2.1 | +0.48 | -0.012 | -9.4 |
| looking | never | 27 | 4 (15%) | 3 (11%) | 6 | -4.0 | -1.0 | +0.07 | -0.009 | -5.2 |
| looking | null | 64 | 1 (2%) | 5 (8%) | 4 | -2.1 | -0.1 | +0.59 | +0.005 | -7.8 |
| looking | second | 32 | 3 (9%) | 5 (16%) | 8 | -0.8 | -1.0 | +1.00 | +0.026 | -9.6 |
| approaching | abandon | 5 | 0 (0%) | 0 (0%) | 0 | +0.4 | +0.0 | -0.60 | +0.018 | +7.3 |
| approaching | null | 5 | 0 (0%) | 0 (0%) | 0 | -3.2 | -0.6 | +0.00 | +0.001 | -3.1 |
| approaching | patient | 5 | 0 (0%) | 0 (0%) | 1 | +6.2 | +0.2 | +0.00 | -0.001 | +6.2 |

**Verdict: little headroom.** No decision dimension stands out. Chasing (the most RL-shaped choice) beats the
rule in 7% of cases and loses in 10%. At 30%, not joining or waiting 15 s is slightly better for regular traffic, with
about one hard brake fewer in 60 s, and slightly worse for chains; at 50% even that edge is gone. That is a trade-off the rule's thresholds
already set, not a decision the rule gets wrong. This mirrors the gap-choice result from the RL picker's Stage 0.

If RL is still wanted for the paper, the defensible framing is a learned **join gate** trading chain time against
regular-traffic cost at high shares, where the rules do cost something:

- action: per looking car and per broadcast (1 Hz), choose one of {no join, the rule's peer, the second peer, the
  nearest relaxed peer} and an approach margin of {+0, +5, +10 mph}; for approaching cars {continue, abandon};
- observation: own speed, lane, flow speed on the way, up to 4 candidate peers (distance, lane offset, speed
  difference, shared route, chain place), on-ramp distance, regular cars within 100 m;
- reward per car over 60 s: chain car-seconds nearby - 10 x regular hard brakes nearby + 50 x regular km nearby,
  minus a lane-change cost; a large penalty for any collision;
- the bar to beat: the rule's score in the forked comparison above, on seeds the policy never saw.

Given this check, I would not expect RL to beat the rule by more than seed noise at 10 to 30% share.

## Limits

- Two seeds per cell. The traffic is chaotic: the same rules gave 0.3% and 3.8% regular stop time on two seeds at
  50% in the rejected variant. The 50% cost of the final rules rests on one seed.
- One network (the LA model), one car count (2,000), one controller (gap table at 0.6 s). No packet loss.
- The coordination master (`TRAINING_COORDINATION.md` on the maintainer's workstation) could not be read or updated
  from the cloud session that did this work. No training was run.
