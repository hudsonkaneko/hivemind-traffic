# Release v1: the hivemind sim and the share sweep (December 11, 2026)

What this release is: a working, tested LA sandbox simulation with a rule-based policy driver, a route layer (GPS)
and a cooperation layer (hivemind), plus the research atlas's share-sweep runner and scoring, ready to collect data.
**No sweep has been run yet; nothing here is a result.** RL training code is still in the repository but is not
used by anything below (see "What is parked").

## The simulation loop, end to end

One cell = one SUMO run of the whole LA I-10/I-110 model (`traffic/la_sandbox.py`), stepped at 0.1 s:

1. **Cohort.** `--total` cars (default 600) placed at t = 0 from the seed, with no policy cars, so the places, the
   SUMO cars' traits (`la_sandbox.sumo_driver`, drawn by seed and place) and every car's trip goals
   (`traffic/goal_legs.py`, drawn by place) are identical at every share.
2. **Share.** A nested random ranking of the places that can take a policy car (`experiments/share_sweep.py`,
   `nested_treated`); the first k = floor(pN + .5) are policy (hivemind-capable) cars. Everything else is plain SUMO
   traffic that never cooperates.
3. **Driver.** Policy cars run the sandbox's rule driver (`traffic/hivemind_driver.py` via `traffic/live_loop.py`).
4. **Route layer** (`traffic/route_guard.py`, installed by `traffic/intent_coop:install`): steers each policy car
   to the lanes its goal needs, with the softer following bound behind a faster car that moved in
   (`traffic/opening_gap.py`, on by default).
5. **Cooperation layer** (`traffic/intent_coop.py`): intent messages, merge calls and 0.6 s close following behind
   talking cars. Off in the `rule` arm; radios dropped in `hive-quiet`.
6. **Scoring** (`traffic/window_burden.py`): the atlas's fixed-window burden J, with every car's request, entry and
   finish time in `trips.csv`; safety and comfort of every car (`traffic/sweep_safety.py`).

## How to run it

Setup (Windows workstation, Python 3.11 or later):

    py -3.11 -m venv .venv
    .venv\Scripts\python.exe -m pip install -r requirements-ci.txt

`torch` is required even for the rule-based sim (the sandbox's driver settings import through the RL runner
modules). On Linux, `pip install eclipse-sumo libsumo` and set `SUMO_HOME` to the `sumo` package folder.

| Step | Command | What it does |
| --- | --- | --- |
| Smoke check | `python experiments/share_sweep.py smoke` | 1 seed, 300 cars, 3 min, shares 0/25/50, every arm; then `check` (records add up, 0 collisions, 0 teleports). About 30 min on 4 cores |
| Cost first | `python experiments/share_sweep.py pilot --dry-run --jobs 4` | prints cells and CPU hours, runs nothing |
| Pilot | `python experiments/share_sweep.py pilot --jobs 4` | share-0 window runs, picks H, runs 0/25/50 x 3 arms x 10 seeds at 600 cars, report with a second window at 0.75 H |
| Full | `python experiments/share_sweep.py full --jobs 4` | the same with 80% and 100% (100% is what the places allow, 89% at 600 cars) |
| More seeds | `... pilot --seeds 20` | the atlas's pilot size |
| Demand levels | `... pilot --total 400`, `--total 600`, `--total 800` | each level its own tag (`pilot-400cars`, ...) |
| Safety table | `python experiments/share_sweep.py check --tag pilot` | `checks.csv`: collisions, teleports, hard braking and jerk per 1,000 car-steps, hivemind vs regular |

Outputs: `outputs/share-sweep/<tag>/seed-NN/pSSS/<arm>/` (`trips.csv`, `burden.json`, `assignment.json`,
`groups.json`, `run.json`), and per tag `cells.csv` (per seed, paired with share 0) and `summary.csv` (mean, SD and
95% interval of D over seeds). `run` skips finished cells, so a stopped sweep resumes.

## Arms

| Arm | Policy cars | Radio |
| --- | --- | --- |
| `rule` | rule driver + route layer, cooperation off | not used |
| `hive` | + merge calls, close following, intent cooperation | on |
| `hive-quiet` | same code as `hive` | every message lost |
| `plain` (smoke only) | the rule driver as shipped, no layers | not used |

## Readiness against the research atlas

See `documentation/readiness-v1.md` for the requirement-by-requirement checklist with file and line evidence and
the final smoke numbers.

## What is parked

- **RL (MAPPO) training**: `experiments/run_highway_flow_rl_v*.py`, `policies/`, `configs/`. Not run by the sweep;
  nothing trains unless you run those scripts yourself.
- **Isaac Sim viewer and physics** (`scripts/live_isaac_viewer.py`, `highway_usd/`, `isaacsim-research/`): for
  demos, not data.
- **Single I-110 merge scene**: not built (see the readiness checklist for an estimate).
- **Rule-based CACC close following** (tight gaps behind hivemind leaders): a later idea.
