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
- Writes `burden.json` (J, B, counts by state, J for treated and untreated cars, a cohort hash) and `trips.csv` (one
  row per request). The goal-leg log of the backend (`legs.csv`, `cars.csv`) is written too.

`report` pairs every cell with its seed's share 0 (refusing a pair whose cohort hash or H differs) and gives, per
seed:
D, x, percent, median and p90 of b_i, the same-car paired change (median, p90), the share of cars worse off by more
than 0.5 s, and the same for untreated cars only (did the treated cars gain at others' expense?). `summary.csv`
gives the mean, SD and median of D over seeds for each (share, arm). The seed is the unit: nothing pools cars across
seeds.

## How to run it later

```
python experiments/share_sweep.py plan  --seeds 10 --total 600 --minutes 30 --cpu-per-sim-min <measured>
python experiments/share_sweep.py run   --seeds 10 --total 600 --minutes 30 --jobs 4 --tag v01 \
       --behaviour <module:Class of the cooperation layer, when it lands>
python experiments/share_sweep.py report --tag v01
```

`run` skips cells that already have `run.json`, so it can be stopped and resumed. Outputs:
`outputs/share-sweep/<tag>/seed-NN/pSSS/<arm>/`. A cooperation layer plugs in exactly as in
`experiments/goal_legs_run.py` (`module:Class`, built as `Class(env, legs, seed)`, `tick()` every step); it runs in
`hive` and `hive-quiet` only, and in `hive-quiet` it must drop its own messages when `env.hive_radio_off` is True.

## Smoke test (December 11, cloud container, 4 cores)

SMOKE_RESULTS

## Cost, and what limits the sweep

COST_RESULTS

## Known limits

- Treated cars do not yet steer to the lanes their goals need (the route-aware driver is other threads' work), so
  part of any treated car's delay is missed splits. This hits all three policy arms alike, so `hive` vs `rule` vs
  `hive-quiet` at the same share is fair; any arm vs share 0 includes it. Report `missed_splits` beside J.
- At 100% the places that can take a policy car may be fewer than N; the actual share is reported, not assumed.
- Different shares change which ids SUMO draws speed factors for (the atlas's "policy-dependent RNG consumption").
- The atlas's pilot is 20 seeds and 3 demand levels; this round is about 10 seeds at one density.
- No I-110 single-merge scene in this round.
