# Share sweep v01: the research atlas's experiment on the LA sandbox (pipeline, not results)

December 11, 2026. Branch `claude/project-thread-f67q1t`, built on the travel-time-to-goal backend
(PR 115, `claude/project-thread-todnd7` at 337ce49). **Nothing here is a result.** It is the runner and the
scoring, smoke-tested, ready for the sweep to be run later.

## What was asked

The research atlas (research-atlas.html, RM-1, 4 November 2026) measures whole-traffic burden as the policy share
goes from 0 to 100%, with comparison arms that separate cooperation from automation. The user (December 11): the
deadline is tomorrow; RL is not needed, hivemind cooperation is; "we need the policy and simulation to be ready
for metrics to be ran at a later time". Scope agreed in the project: LA sandbox only; shares 0/25/50/100; arms
rule-only, hivemind cooperation, cooperation with radios off; fixed-window J; about 10 seeds per cell. The single
I-110 merge scene was dropped from this round.

## What a cell is

`experiments/share_sweep.py cell --seed S --share P --arm A` runs one LA sandbox scene:

- **Cohort.** `--total` cars placed from the seed. Places are drawn with no policy cars, so they are the same at
  every share. Every car, whoever drives it, gets the seed's goal sequence (traffic/goal_legs.py), drawn by its
  **place** (`sandbox_k`), not its id (ids are `agent_i` or `sumo_k` and change with the share). Its trip is its
  first `--legs` goals (default 3).
- **Share.** Nested random assignment as the atlas specifies: the places that can take a policy car (lanes that go
  on around the model) are sorted, permuted once per seed, and the first k = floor(pN + .5) are treated, N the
  whole cohort. Every car treated at 25% is treated at 50%. If fewer places can take a policy car than k, all are
  treated and the actual share is reported (`treated_share`).
- **Arms.**

| Arm | Treated cars | Radio |
| --- | --- | --- |
| `rule` | the sandbox's rule driver, cooperative layer off (no calls, no close following) | not used |
| `hive` | the sandbox's hivemind driver as it is (merge calls, 0.6 s close following behind talking cars) + `--behaviour` | on |
| `hive-quiet` | the same driver and `--behaviour` | every call and status message lost; `env.hive_radio_off = True` |

  Share 0 is one run per seed, shared by all arms. `run.json` → `radio` records message counts, calls and
  close-following decisions, so each cell shows its arm did what it says.
- **Share means policy cars.** Hivemind cars are always policy cars. SUMO's cars are always regular traffic: they
  never cooperate and never use a radio; they only get a destination so their trips count in J. At 0% every car
  is a regular SUMO car.
- **Routing.** Untreated cars are SUMO's drivers routed to their goals by the fastest way (the route teacher).
  Treated cars keep routes along their lanes; a car whose lane takes it off its goal route has missed a split and
  is routed back (counted per leg, as in the backend).

## The score: fixed-window J (traffic/window_burden.py)

The atlas's definition, unchanged: b_i(H) = min(c_i, H) − max(r_i, 0), J = Σ b_i, B = Σ (H − max(r_i, 0)),
D = (J₀ − J_p)/N seconds per request, x = (J₀ − J_p)/B. Positive means less outstanding time.

- r_i = 0 for every car (all are placed at t = 0). H = `--minutes` from t = 0.
- c_i = when the car reaches its last trip goal. Unfinished at H: counted to H. A place SUMO refused is still a
  request: never entered, counted to H ('waiting'), never dropped. A trip with a teleport is not a completion.
- Accounting is `traffic/trip_accounting.TripLedger`'s (the atlas asks for that ledger's logic to be kept).
- **Per-car ledger** `trips.csv`, the source of truth (not TripInfo): place, id, treated, arm, share, requested,
  entered, origin, goal, state (exactly one of finished, on_road, waiting_to_enter, removed), finished time, b_i.
  `close` raises unless requested = finished + outstanding, J equals the per-car sum and the ledger's, every b_i is
  in [0, H] and every unfinished car is counted through H.
- **Paired inputs.** `burden.json` carries hashes of the network, the places, the start states, every car's trip
  goals, the window, the seed and the events (none), and `assignment.json` the full saved ranking. `report`
  refuses a pair whose inputs differ.
- **Window.** `window` picks H from share-0 runs alone (the first minute by which 90% of trips are done in every
  seed). `report --alt` rescores every cell at a second window from the same ledger (`burden_at`), no rerun. The goal-leg log of the backend (`legs.csv`, `cars.csv`) is written too.

`report` pairs every cell with its seed's share 0 (refusing a pair whose cohort hash or H differs) and gives, per
seed:
D, x, percent, median and p90 of b_i, the same-car paired change (median, p90), the share of cars worse off by more
than 0.5 s, and the same for untreated cars only (did the treated cars gain at others' expense?). `summary.csv`
gives the mean, SD and median of D over seeds for each (share, arm). The seed is the unit: nothing pools cars across
seeds.

Added December 11 (readiness check): `worse_off` split four ways (`treated_worse_off`, `untreated_worse_off`, and by
where the car started, `ramp_worse_off` / `mainline_worse_off`, from each cell's `groups.json`: a ramp lane is one
that gives way at a merge, or leads only to one), and in `summary.csv` a 95% Student-t interval of D with the seed
as the unit (`D_ci95_low/high`) and the mean p90 of b_i. Presets take `--seeds` (the atlas's pilot is 20) and
`--total` (cars in the cohort, i.e. the demand level; each level gets its own tag, e.g. `pilot-800cars`). The `full`
preset now includes 80%.

Still not in the report: helpers vs helped (needs per-car counts from the cooperation layer; `legs.csv` has
requests_made/received where a layer counts them).

## How to run it later

**One command each** (after the merge below): `python experiments/share_sweep.py pilot` or `... full`
(`--jobs N`, `--dry-run` to print the steps and cost only). Each runs the share-0 window runs, picks H (90% of trips
done in every seed), runs every cell at H with the route layer and intent cooperation, and writes the report with a
second window at 0.75 H. The steps by hand:

Needs the route layer and the cooperation layer in the checkout (branches `claude/project-thread-7oe3cz` and
PR 116, `claude/project-thread-uicn80`, which contains both). Then:

```
# 1. the window, from share-0 runs only (run long; no treated car is involved)
python experiments/share_sweep.py run    --tag window --shares 0 --seeds 10 --total 600 --minutes 30 --legs 1 --jobs 4
python experiments/share_sweep.py window --tag window --finished 0.9          # -> H_minutes
# 2. the sweep at H (plan prints cells and CPU before anything runs)
python experiments/share_sweep.py plan   --seeds 10 --shares 0 25 50 100 --total 600 --minutes <H> --legs 1 --jobs 4
python experiments/share_sweep.py run    --tag v01 --seeds 10 --shares 0 25 50 100 --total 600 --minutes <H> --legs 1 \
       --jobs 4 --driver-hook traffic.intent_coop:install --behaviour traffic.intent_coop:IntentCoopPolicy
# 3. paired report, with a second window for the sensitivity check (at most H)
python experiments/share_sweep.py report --tag v01 --alt <0.75 x H>
```

The arms then are: `rule` = rule driver + route layer, no cooperation; `hive` = + merge calls, close following and
intent cooperation; `hive-quiet` = the same code with every radio off (intent cooperation's `comm = False`).

`run` skips cells that already have `run.json`, so it can be stopped and resumed. Outputs:
`outputs/share-sweep/<tag>/seed-NN/pSSS/<arm>/`. A cooperation layer plugs in exactly as in
`experiments/goal_legs_run.py` (`module:Class`, built as `Class(env, legs, seed)`, `tick()` every step); it runs in
`hive` and `hive-quiet` only, and in `hive-quiet` it must drop its own messages when `env.hive_radio_off` is True.

## Smoke test (December 11, cloud container, 4 cores)

All at 600 cars, seed 1, 4 cores shared by 3 to 4 runs at a time (so per-core numbers).

| Run | Result |
| --- | --- |
| Share 0, 6 min, 1-leg trips | 568 of 600 trips finished, 32 on the road at H; J = 139,650 s; ledger reconciles; 19 ms a step |
| 25%, each arm, 1 min | same cohort hash in all four runs (`dbe5ab996aee2b90`); 150 policy cars, actual share 0.25 |
| 25% `hive`, 30 s | 34 merge calls, 11,474 radio messages, 8,107 close-following decisions at the short gap |
| 100%, 30 s | only 533 of 600 places can take a policy car: "100%" is 88.8% actual, reported as such |
| Unit tests | `tests/test_share_sweep.py`: nested assignment, J with unfinished and never-entered cars, reconcile, second window, refused pairs |

**With the route layer and cooperation** (a scratch merge of PR 116's branch, `claude/project-thread-uicn80`,
58f0f42, which contains the route layer; 25%, 1 minute, `--driver-hook traffic.intent_coop:install --behaviour
traffic.intent_coop:IntentCoopPolicy`). Same inputs hash (`cfb7b6d4a504ac1e`) in all three; ledger reconciles.

| Arm | Merge calls | Close following (short / silent leader) | Intent cooperation | Missed splits |
| --- | ---: | --- | --- | ---: |
| `rule` | 0 | off | off | 17 |
| `hive` | 95 | 14,145 / 24 | 23 asks, 25 agreed, 32 helpers | 15 |
| `hive-quiet` | 0 | 0 / 11,826 | 26 asks, 923 refused unheard, none helped | 17 |

Those counts came from 58f0f42, before the cooperation layer's role fix (9611732): they show the arms are wired, not how much cooperation happens. With PR 116 at 356e63f or later, `hive-quiet` runs `IntentCoopPolicySilent` and each cell keeps the layer's `intent_coop.json` (blocked time, hard braking, helper costs); compare those counts against `hive-quiet`, since `rule` writes none. One minute is not a result: nobody finishes a 2 km trip in it.

## Cost, and what limits the sweep

Measured ms per 0.1 s step at 600 cars: share 0: 19; 25% (150 policy cars): 630; 100% (533): 2,690. 50% is
about 1,300 by interpolation. Policy cars cost about 4 to 5 ms each per step; SUMO's own cars almost nothing.

Profile (25%, cProfile): about 60% of a step is the environment's gap planning for each policy car
(`highway_flow_rl_v14_rewards.gap_plan` → `crossing_deficit`, 1.15 million calls in 15 simulated seconds), which
the rule driver's speed target needs; 10% is the driver itself; the rest is observations and contexts.

| Plan (600 cars, 1-leg trips, fast crossing) | CPU hours | Wall on 4 cores | Wall on 16 cores |
| --- | ---: | ---: | ---: |
| `pilot` (0/25/50, 3 arms, 10 seeds), H = 10 min | ~90 | ~23 h | ~6 h |
| `pilot`, H = 20 min | ~180 | ~45 h | ~11 h |
| `full` (0/25/50/100), H = 10 min | ~210 | ~53 h | ~13 h |
| `full`, H = 30 min | ~630 | ~6.6 days | ~40 h |

2,000 cars cost about 3.3 times more per run. H comes from the share-0 runs (`window`), so it is known only after
that cheap first step (about 1 CPU hour); the presets print both 10 and 20 minute costs up front.

**Done (December 11, night): a faster `crossing_deficit`** (`traffic/fast_crossing.py`): the same arithmetic in the
same order with the calls inlined and the constant terms worked out once. Bit-identical on 20,000 random and edge
inputs (`tests/test_fast_crossing.py`), and whole runs are byte-identical (seeds 1 and 2, 25%, 30 s, every car every
0.1 s: samples, trips and legs files equal). It is on by default; `--exact-crossing` restores the original.
**Gain: only 11 to 12% a step** (seed 1: 679 → 599 ms; seed 2: 758 → 672 ms). cProfile had overstated this
function; a low-overhead sampling profile (py-spy) shows the time is spread out:

| Share of a step (25%, 600 cars, py-spy) | |
| --- | ---: |
| observations, mostly each policy car's flow context (`flow_context`) | 35% |
| the speed target's gap plan (`_reward_target` → `gap_plan`) | 22% |
| the environment's merge bookkeeping (`_update_merge_metrics`) | 12% |
| the driver's own decisions | 12% |
| SUMO itself | ~2% |

So no single fix gives a big gain. Ranked:

1. **Run cells in parallel** (`--jobs`). Throughput scales with cores. No validity cost.
2. **Smaller design**: the `pilot` preset, H from `window`, 100% later or with fewer seeds. 3x to 7x. Cost: fewer
   conditions, stated in the paper.
3. **Flow contexts shared between observations, the driver and the target** (35% of a step). Possibly 1.3x to 1.5x,
   but it means restructuring the environment's step, with the same byte-identical check. Not started.
4. **The sandbox's helper processes** (`--workers 2`): 1.4x per cell using 3 processes, so no throughput gain;
   driving not identical. Only for one urgent cell.
5. **Deciding every 0.2 s**: about 1.8x, but it changes the driver. Not recommended for the paper.

Tried and dropped: skipping the reward's copy of the gap plan after each step. Driving was identical (samples and
trips byte-equal) but nothing was saved: the plan is cached and the driver's target recomputes it next step. The
switch stays in (`--exact-rewards` restores the original) because it is harmless.

## Known limits

- Treated cars do not yet steer to the lanes their goals need (the route-aware driver is other threads' work), so
  part of any treated car's delay is missed splits. This hits all three policy arms alike, so `hive` vs `rule` vs
  `hive-quiet` at the same share is fair; any arm vs share 0 includes it. Report `missed_splits` beside J.
- At 100% the places that can take a policy car may be fewer than N; the actual share is reported, not assumed.
- SUMO cars' own traits (speed factor, tau, accel, decel) are drawn by seed and place (`la_sandbox.sumo_driver`), so
  they are the same at every share. SUMO's own random stream (lane-change draws) is shared by seed but is consumed
  differently when fewer SUMO cars are on the road: the atlas's "policy-dependent RNG consumption", inherent.
- The atlas's pilot is 20 seeds and 3 demand levels; this round is about 10 seeds at one density.
- No I-110 single-merge scene in this round.
