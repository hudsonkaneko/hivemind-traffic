# Cooperative planner, phases 0 and 1: build spec (December 3, 2026)

Branch `2026-12-03-hivemind-planner`, cut from `2026-11-29-hivemind-mappo` at `758f2fc`. The plan is
`documentation/cooperative-planner-plan-v01.md` on branch `2026-11-17-policy-candidate`. This file is the working
spec for the build; results go in their own document when there are any.

**The user (December 3, 2026):** "start 0 and 1 but also i want the projected path to be visualized as well.", then
"make sure to use subagents and other branches if necesdsary".

## Rules for everyone building this

- **No decision of any driver changes.** The watch driver is `rule:hivemind-v05` with a planner riding beside it, as
  `experiments/hivemind_room.Probe` is v05 with a log. Its trace must equal v05's on every row.
- **New files only,** except the lines listed under "Lines in existing files". Do not edit `traffic/hivemind_driver.py`,
  `traffic/hivemind_gaps.py` or any expert (`traffic/v15_rule_expert.py`, `traffic/v16_rule_expert_*.py`).
- **No SUMO, TraCI or Isaac Sim run** by a build agent, charged or not. Offline work and `pytest` on your own test
  files only. The main session does every simulator run through `TRAINING_COORDINATION.md`.
- **No held-out data.** Saved runs you may read: `hivemind-val` rows of step `p0-01` (the probe's `room.jsonl`) and
  anything under `hivemind-train` or `hivemind-p1`. Never `p4-*` or `hivemind-held-out`, `hivemind-val2`,
  `hivemind-confirm-i110`.
- **Saved runs live in another worktree, read-only:**
  `C:\Users\hudso\Documents\highwaysim\outputs\worktrees\claude-mappo-2026-11-29\outputs\hivemind-mappo\`. Never
  write there. Take that folder as a command-line argument; do not hard-code it as the only source.
- **Python:** `C:\Users\hudso\Documents\highwaysim\.venv-traffic\Scripts\python.exe` (Pillow and sumolib are there;
  matplotlib is not). Tests: `python -m pytest tests/<your file> -q`.
- **Never invent a number.** A value comes from the code, from SUMO's own settings, or from the data, and the place
  is cited in a comment. If something is not known, record `None` and say so.
- **Do not commit.** Leave the work in the tree and report what you made, what you verified and what you did not.
- No "claude" in any file name, identifier or text.

## Modules

| File | What | Phase |
|---|---|---|
| `traffic/hivemind_predict.py` | Lane paths and the forward model (constant speed and IDM), plain Python | 0 |
| `experiments/hivemind_predict_check.py` | The offline check of the forward model against saved `room.jsonl` | 0 |
| `traffic/hivemind_planner.py` | Candidate gaps, speed profiles, checks, cost: plain Python, no simulator | 1 |
| `experiments/hivemind_planner_watch.py` | `Watch(H.RuleExpert)`: v05 plus the planner's records (`planner.jsonl`) | 1 |
| `experiments/hivemind_planner_view.py` | The planner screen: stills and a clip from `planner.jsonl` and the network | 1 |
| `tests/test_hivemind_predict.py`, `test_hivemind_planner.py`, `test_hivemind_planner_view.py` | Tests | 0, 1 |

## The forward model (`traffic/hivemind_predict.py`)

- **A car:** `dict(id, ours, lane, pos, speed, length, path)`. `path` is the car's lanes ahead in order,
  `[(lane_id, start_m, length_m, limit_m_s)]`, where `start_m` is the distance from the car's front to that lane's
  start along its route (zero or negative for the lane it is on).
- **`rollout(cars, model, horizon_s=10., step_s=.5, plans=None)`** returns, per car id, its travelled metres and
  speed at each step (21 values for 10 s at 0.5 s), integrating at 0.1 s inside.
  - `model='constant'`: every car keeps its speed.
  - `model=dict(...)`: IDM. A car's leader at each inner step is the nearest car ahead of it on its own path (a car
    on one of the path's lanes, at a later place), out to 200 m (the experts' IDM range,
    `traffic/v15_rule_expert.py:99-100`). The desired speed is the lane's limit times a factor, capped as the model
    says.
  - `plans={id: [(t, travelled_m)]}`: a car with a plan follows it instead of the model (our cars, later modes).
  - A car injected from outside (`extra=[...]`, a car that enters a lane at a time and place) lets the planner ask
    what a merge would cost the cars behind.
- **`band(cars, settings, ...)`** runs the model with three settings (cautious, nominal, eager) and returns `lo`,
  `mid`, `hi` travelled metres per car per step.
- **SUMO's own driver settings** for its background cars are in the code (`lane_change_ok` cites IDM 2.0 / 4.5 /
  1.75 s / 2.5 m at `traffic/v15_rule_expert.py:127-129`; check the vehicle types the route files are written with).
  Nominal is those. Cautious and eager are fixed by phase 0 from the data.
- **Paths:** `paths_from_net(net_file)` builds lane lengths, limits and successors from a SUMO network with sumolib
  (internal lanes included). `path_for(lane, pos, lanes_ahead, reach_m)` follows a given order of lanes. Offline the
  order comes from the car's own later track; in the watch driver it comes from the driver's `_distances(env, vid)`.

## Phase 0: the offline check (`experiments/hivemind_predict_check.py`)

- **Input:** every `room.jsonl` under a saved step (`p0-01`: 31 files, `hivemind-val`), with the `network.net.xml`
  beside each. `tick` lines (every 0.5 s) hold every car: `[ours, lane_id, lane_pos, speed, length, x, y]`.
- **For each tick** (every 2 s is enough), predict every human car 10 s ahead with each model, and compare with what
  the car then did (metres travelled, from its later ticks).
- **Report**, per model: the error at 1, 3, 5 and 10 s (median, 90th percentile, largest), split by road
  (Pasadena, Adams, I-110) and by where the car is (on a ramp or a lane that ends, or on the through lanes).
  - Our cars are reported separately, as a reference only: the planner will know their plans.
- **Fix the three settings** on half of the episodes (even seeds), so that the band holds 90% of human cars at 3 s
  if a band can; report the cover on the other half. Say plainly if no band of IDM settings reaches it and why.
- **Output:** `documentation/evidence/hivemind-planner/predict-check.json` (numbers, settings, the files read with
  their sha256) and a short table printed. No simulation.

## The planner record (`planner.jsonl`, schema `hivemind_planner_v01`)

One JSON object per line, in the episode folder, written by the watch driver.

| `kind` | When | Fields |
|---|---|---|
| `head` | Once | `schema`, `driver`, `every` (decisions between plans, 5), `horizon_s`, `step_s`, `seen_m` (120), `settings` (the band's three) |
| `frame` | Every decision (0.1 s) | `t`, `cars`: `{id: [ours, lane_id, lane_pos, speed, length, x, y, angle]}` for every car |
| `predict` | Every 0.5 s | `t`, `seen` (ids of human cars within `seen_m` of any of our cars), `paths`: `{id: [[lane_id, start_m, length_m], ...]}`, `band`: `{id: {lo: [...], mid: [...], hi: [...]}}` in travelled metres per step |
| `plan` | Every 0.5 s, per car of ours that has to merge | `t`, `agent`, `task` (`yield` or `lane_end`), `target_lane`, `to_point_m`, `stop_line_m` (yield only), `path` (the agent's own lanes, through the merge), `candidates`, `feasible`, `chosen` (below, or null), `refused`: `{check name: count}`, `v05`: what v05's own record says at this decision (`committed`, `go_s`, `arrive_s`, `entry_m_s`, `waited_for`) |
| `msg` | When a message is sent | `t`, `from`, `to`, `what` |

`chosen`: `front`, `rear` (ids of the gap's two cars, or null at an open end), `cross_s` (time to the merge point or
to the start of the lane change), `cross_m_s`, `shape`, `profile`: `[[t, travelled_m, speed], ...]` at 0.5 s,
`lane_change_s` (lane-end task), `cost`: `{own_s, others_s, comfort, total}`, `checks`: each check's value.

**Fixed after the view was built** (the writer of `planner.jsonl` keeps to these; the view already reads them so):
- **Times inside a plan are seconds after the plan's `t`:** `chosen.profile[k][0]`, `chosen.cross_s`,
  `chosen.lane_change_s`, and `v05.go_s` / `v05.arrive_s`.
- **A band has 21 values:** index 0 is the prediction time (0 m travelled), then every 0.5 s to 10 s.
- **`predict` covers every car the planner uses:** the seen human cars and all of our cars (`ours`: their ids). In
  watch mode our cars are predicted with the same model, since no plan is shared yet. So the gap's two cars always
  have a path, and the gap can be measured along it.
- **`head.car_width_m`** is written from the simulator's vehicle width.
- **Lane-end task:** `path` lists the car's own lanes first, then the target lanes from the first `target_lane`
  entry on, each `start_m` measured to that lane's start. `to_point_m` is the distance to the end of the car's own
  lane (where it must have left it).
- **`msg.to`** is one id, or a list of ids for a message to a group.
- **`head.fixture: true`** marks a made-up record for checking the drawing; the view prints it on the frame.

## The planner (`traffic/hivemind_planner.py`), watch mode

Phase 1 plans for the merging car only. Helpers are planned in a later phase; a gap that would need one is recorded
as refused with the check that failed.

- **Candidates:** the gaps between the predicted cars of the lane the car must enter, three ahead and three behind
  its natural arrival; for each, crossing times every 0.5 s; for each, three shapes (steady, late and quick, wait
  then run up).
- **Profiles** keep to: jerk 3 m/s³, acceleration under the drive ceiling the driver has for that car, comfort
  braking 2.0 m/s², the speed cap the driver has (free road and curve).
- **Checks,** each against the worst side of the band, with the value recorded:
  - at a yield line: the car behind the gap brakes at most 2.0 m/s²; the car crosses at least 1.0 s after the car
    ahead (v3's `select_gap`, `traffic/v15_rule_expert.py:208-237`);
  - at a lane change: the new rear car at most 1.5 m/s², the environment's gap on both sides, the 3.1 s change
    finished before the runway ends (`environments/i110_merge_env.py:223-238`,
    `environments/highway_environment_v05.py:331-366`);
  - after the merge: headway at least 1.5 s, time to collision at least 3 s;
  - no stop longer than 1 s;
  - the merge gate's speed match, using the gate's own reference code if it can be called without a simulator
    (`experiments/v15_regrade.py:24-53`, `environments/highway_flow_rl_v14_env.py:43-52`). If it cannot, record
    `null` and say so; do not approximate it silently.
- **Cost:** the car's own time to merge, plus the time the cars behind lose (a second rollout with the car
  injected), plus a comfort term. The lowest total among the candidates that pass every check is `chosen`.

## The watch driver (`experiments/hivemind_planner_watch.py`)

- `class Watch(H.RuleExpert)`, the probe's pattern: `_start`, `_begin_tick`, `decide` call the parent first and
  return its result untouched. It reads only what the probe reads (`env.states`, `flow_context`, `self._distances`,
  `env._context`, the car's own record). It never calls `_junction`, `projections` or anything that writes driver
  state, and makes no TraCI call the parent does not make.
- The message log wraps the channel's send after `super()._start()`, records, and calls through. It draws no random
  number.
- Id `rule:hivemind-v07-watch`, settings `dict(_V05)`.

## Lines in existing files (the main session adds these, not the build agents)

- `experiments/hivemind_pool.py`: the id, its `DRIVERS` entry and the `_driver` special case, as for the probe.
- `experiments/hivemind_benchmark.py`: the sources list, and a phase with its allowance and the user's words, when a
  charged step is set up.

## The planner screen (`experiments/hivemind_planner_view.py`)

- **Input:** one episode folder: `planner.jsonl` and `network.net.xml`. Nothing else.
- **Draws,** top-down with the network's real lane shapes (sumolib), following one car or a fixed window:
  - every car as a box at its place and angle: human grey, ours cyan, the followed car orange;
  - each seen human car's predicted path 5 s ahead, a grey line fading, with its band;
  - the planner's projected path for the followed car: blue, **marked "planned, not driven"** in watch mode;
  - the path the car actually drove: its trail behind it, and, in a different style, where it actually went next;
  - the target gap as a green box between its two cars, with its length in metres;
  - messages as a short pulse between two cars with the kind (ASK, OK, ...);
  - a panel: time, the car's speed, the plan's state, v05's own state;
  - on every frame: "SUMO motion replayed; plans as recorded by the planner; watch-only mode: the car drives as
    v05".
- **Output:** PNG stills at chosen times, and an MP4 at 10 fps (ffmpeg, as `experiments/hivemind_film.py` finds it).
- Dark background, 1280×720. The look follows `documentation/evidence/cooperative-planner-v01/concept.png` on
  branch `2026-11-17-policy-candidate`.
