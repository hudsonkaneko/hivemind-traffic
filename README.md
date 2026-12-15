# Hivemind Traffic

A SUMO simulation of the LA I-10/I-110 interchange. Each run gives a share of the cars one automated driving setup
(an *arm*) and leaves the rest as human drivers. In the hivemind arms the automated cars are linked; in the latest
(v7) they follow each other at short gaps, form lines, reroute on road speeds they share, brake as soon as the hivemind car ahead brakes,
and open gaps for human cars merging in. The sweep runner measures the whole fleet against plain automated cars and
an all-human run on the same traffic; a live 3D view in Isaac Sim draws a running scene.

**Current release: v7** ([GitHub Releases](https://github.com/hudsonkaneko/hivemind-traffic/releases)).

## Start here

- **[Handoff guide](documentation/handoff.md)**: install, check the machine, run a sweep, which arm is which, what
  the output columns mean, known issues.
- Release guides, newest first: [v7](documentation/release-v7.md), [v6](documentation/release-v6.md),
  [v5](documentation/release-v5.md), [v4](documentation/release-v4.md), [v3](documentation/release-v3.md) (the
  simulation, every arm and every output file), [v2](documentation/release-v2.md).
- [Change log](documentation/CHANGELOG.md).

## How a car is driven

**The road.** One SUMO network built from the LA road model's lane graph: `la-sandbox-net-04`, frozen on December 12,
2026, with no lane changes inside the junctions where one lane feeds two ways and posted speed limits
([posted limits](documentation/posted-limits-v01.md)). Every car stays on it for the whole run; each time it reaches
a goal it gets the next one, routed the fastest free-flow way, with enough road before the next split to get into
lane.

**Level 1: SUMO drives every car.** One SUMO process, stepped through libsumo every 0.1 s. Human cars use the
`baseline-v4` driver set (`traffic/driver_traits.py`: human traits fitted to trajectory data, with perception
errors). The automated cars of an arm all use one uniform AV type (1.5 s time gap). SUMO's car following, lane
changing and safe-speed check run for every car in every arm. Since v6 every car also gets the junction lane hold
(`traffic/la_sandbox.py`): close to one of those junctions it keeps its lane, so no lane change ends inside it.

**Level 2: hivemind layers, on hivemind cars only.** Python classes ticked after each SUMO step, in the order the arm
lists them. They read the cars' state from SUMO and can only change SUMO's own settings for a hivemind car: its time
gap, its speed factor, a lower speed, or its route. They never drive a car themselves, and SUMO's safe-speed check
stays on. An arm is the AV type plus a `+`-joined list of `module:Class` layers (`ARMS` in
`experiments/sumo_sweep.py`); `av-off` is the AV type with no layer.

The v7 arm (`av-v7`), layer by layer:

| Layer (in `traffic/`) | What it changes | What the hivemind car does | Added in |
| --- | --- | --- | --- |
| `sumo_follow:TightFollow` | time gap | takes a 0.4 s setting behind another hivemind car, its own gap behind anyone else | v4 (v3 used `CloseFollow`, 0.8 s) |
| `sumo_reroute:RerouteSolo` | route | takes another route when the travel times the hivemind cars share show it is clearly faster | v3 |
| `sumo_chain:ChainFormEase` | speed factor | at the head of a line, eases to 92% of its speed until the hivemind car behind has caught up | v4 |
| `sumo_link:LinkBrakeEase` | a lower speed | brakes the step the hivemind car ahead brakes (v5), closes up on it slowly (v6), and has the link's braking eased off instead of dropped at once (v7) | v5, v6, v7 |
| `sumo_room:MergeRoom` | time gap | opens its gap for a blocked human car that wants into its lane | v5 |

**Limits.** The link is modelled as ideal in v5 to v7: instant and never lost. Link outages were tested only on v3's
close following (`av-hive-out10`, `av-hive-out30`). The no-link controls (`av-gap-app` for v3, `av-tight-app` for
v4 to v7) give the automated cars the same short gap setting, behind any car, and app-style rerouting, with no
link; report one beside every hivemind arm.

## Quick commands

Python 3.11, from the project folder:

    py -3.11 -m venv .venv-traffic
    .venv-traffic\Scripts\python.exe -m pip install -r requirements-ci.txt
    python experiments/sumo_sweep.py smoke                  # the machine check: every release arm, strict check
    python tools/sweep_launcher/selftest.py                 # the launcher's own check
    sweep-launcher.cmd                                      # the launcher window (Windows)
    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 --arms av-off av-hive av-v6 av-v7 av-tight-app --tag my-sweep

The live 3D view needs Isaac Sim (Windows, GPU). Without `--behaviour` it shows the v3 layers; this shows v7's:

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sumo-hive --launch-server --view free --vehicle proxy --out outputs/live-loop/sumo-hive --behaviour traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrakeEase+traffic.sumo_room:MergeRoom

## The sweep and the live view

Both build the same SUMO scene (`traffic/la_sandbox.py`) with the same driver sets and the same layer classes. The
sweep (`experiments/sumo_sweep.py`) picks the hivemind cars by a seeded draw, gives goals under a strict notice rule,
measures after a warm-up and writes `cells.csv`. The live view (`traffic/live_sumo_hive.py`, served by
`experiments/live_traffic_server.py` and drawn by `scripts/live_isaac_viewer.py`) keeps its own order of cars so the
share slider can add hivemind cars without a new scene, gives goals without the strict rule, starts at 600 cars and
50%, and writes no results. Use it to watch the behaviour, not for results. The server and viewer still list scenes from
before the SUMO build (`la`, `la-sandbox`, `la-integrated`, `la-sumo`, `i110`); they are not part of the release.

## The sweep launcher: what each choice means

`sweep-launcher.cmd` opens a window that fills in and starts `experiments/sumo_sweep.py run`. Every sweep also runs
the all-human base (share 0, arm `none`) and plain AVs (arm `av-off`) on the same traffic. The arm names below are
the ones in `cells.csv`; the [handoff guide](documentation/handoff.md) (section 4) has the full arm table.

**Presets** ("Fill in for me"). All of them use 40-minute runs, a 1,200 s warm-up, 14 parallel jobs and the
`baseline-v4` human drivers.

| Preset | Traffic | Arms | Runs, time on the 16-core PC |
| --- | --- | --- | --- |
| Recommended test | 1,000 cars, 80% AVs, 3 seeds | `none`, `av-off`, `av-hive` | 9, about 30 min |
| Atlas pilot | 600, 1,000 and 1,400 cars; 10, 25, 50, 75 and 100% AVs; 20 seeds | `none`, `av-off`, `av-hive` | 660, about 25 h |
| Dense v4 test | 2,000 cars, 80% AVs, 3 seeds | `none`, `av-off`, `av-hive`, `av-tight-chain` | 12, about 1.3 h |
| Dense v5 test | same | the v4 test + `av-tight-brake-room` | 15, about 1.3 h |
| Dense v6 test | same | the v5 test + `av-v6` | 18, about 1.6 h |
| Dense v7 test | same | the v6 test + `av-v7` | 21, about 1.9 h |

**Hivemind boxes** (under "More options"). Each box adds an arm beside the others, on identical traffic.

| Box | Arm in `cells.csv` | Release | What the hivemind cars do |
| --- | --- | --- | --- |
| Compare hivemind ON vs OFF | `av-off` (and `none`) | all | off: plain AVs only, 1.5 s gap, no cooperation |
| Close following + Rerouting (both ticked) | `av-hive` | v3 | 0.8 s behind another hivemind car, and route around jams on road speeds they share |
| Close following or Rerouting alone | `av-hive` (that layer only) | parts of v3 | one of the two; the launcher passes the stack with `--arm-spec` |
| Tight following (v4) | `av-tight-chain` | v4 | 0.4 s setting behind a hivemind car, rerouting, and lines that close up |
| Link braking (v5) | `av-tight-brake-room` | v5 | v4, plus a car brakes as soon as the hivemind car ahead brakes, and opens a gap for a human merging in |
| Slow close-up (v6) | `av-v6` | v6 | v5, plus a linked car closes in on its hivemind leader slowly |
| Eased let-off (v7) | `av-v7` | v7 (latest) | v6, plus the link's braking is eased off instead of dropped at once |
| Chain forming (old) | adds chains to `av-hive` | none | the first chain experiment (catching up over the limit); measured worse, not v4 |
| Link outages 10% / 30% | `av-hive-out10` / `av-hive-out30` | test | `av-hive` with the close-following link down that share of the time |
| Each feature alone | `av-follow`, `av-reroute`, `av-chain` | test | when two or more of close following, rerouting and chains are ticked: one extra arm per feature, to see what each adds |

**Run settings.** Driver set: how the human cars drive (`baseline-v4` is the approved baseline; `baseline-v3` is the
older one; `baseline-v3h` adds slow human reaction times, a sensitivity variant). Minutes per run includes the
warm-up; the warm-up is the time not measured while traffic fills up. Parallel jobs is how many runs go at once.

**Command line only.** The no-link controls are not in the window: `av-gap-app` (0.8 s behind anyone plus a
navigation app, the control for v3) and `av-tight-app` (0.4 s behind anyone plus a navigation app, the control for
v4 to v7). Report one beside every hivemind arm. The other side arms (`av-follow`, `av-app`, `av-gap`, `av-tight`,
`av-tight-brake`, `av-tight-room`, ...) are listed in `ARMS` in `experiments/sumo_sweep.py` and in the release guides.
Example:

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 --arms av-off av-hive av-v7 av-gap-app av-tight-app --tag v7-vs-controls

## What is in the repository

| Folder | What it holds |
| --- | --- |
| `experiments/` | `sumo_sweep.py` (run, smoke, collect, check, plan, bench), `live_traffic_server.py` (traffic side of the live view), `shared_brake_test.py` (the braking model behind the safety claim) and the sweep's helpers |
| `traffic/` | the LA sandbox (`la_sandbox.py`), the hivemind layers (`sumo_follow`, `sumo_reroute`, `sumo_chain`, `sumo_link`, `sumo_room`, `sumo_queue`, ...), drivers, goals, ledgers and scoring |
| `tools/sweep_launcher/` | the launcher window, and `sweep-launcher.cmd` at the top to open it |
| `scripts/` | the live Isaac view (`live_isaac_viewer.py`) and its helpers, plus older build scripts the sandbox imports |
| `highway_usd/la_10_110/` | the LA road model (OpenUSD and lane graph); licence and sources in its [README](highway_usd/la_10_110/README.md) |
| `tests/` | the tests (`python -m pytest -q`) |
| `documentation/` | the release guides, the handoff guide and the design notes they cite |
| `tools/repo_audit.py` | the repository check (below); `tools/removed-paths.txt` lists what the cleanup removed |

`environments/`, `policies/`, `usd/`, `configs/training/` and part of `traffic/`, `experiments/` and `scripts/` are
older code that the LA sandbox is still built on: its network, demand and stepping come from the earlier rule-driver
environment. The Python rule driver itself is still there too (`traffic/la_sandbox.py`, `traffic/live_loop.py`); the
sweep places none of its cars (`ours=0`). The sandbox's set-up imports `experiments/hivemind_pool.py` and the
`run_highway_flow_rl_v1*` modules, which import PyTorch: that is the only reason PyTorch is installed. No learned
policy runs, and nothing in this older code is a release feature.

## Tried and dropped

What was built and set aside, and where it lives now:

- **Learned merge policies** (October to November 2026): MAPPO-trained policies, then a policy trained by imitating a
  rule-based expert, on cut corridors of the LA model. Plans and logs on
  [`archive/pre-cleanup-main`](https://github.com/hudsonkaneko/hivemind-traffic/tree/archive/pre-cleanup-main/documentation)
  (`highway-merge-training-plan-v14.md` to `-v16.md`) and the `archive/hivemind-mappo` and `archive/policy-candidate`
  branches.
- **The Python rule driver as the driver for results**: replaced by SUMO's own driver on December 11, 2026
  ([decision record, PR 126](https://github.com/hudsonkaneko/hivemind-traffic/pull/126)). Its code stays for the
  sandbox's set-up (above).
- **A link controller that drove the car itself** (the leader's acceleration in, SUMO's safe-speed check off): it
  had rear-end collisions, so v5 to v7 only let the link brake earlier. Branch `archive/tight-link-following-v4`.
- **The first hivemind layer, gap requests** (`traffic/sumo_hive.py`, arm `av-hive-v01`): kept for old tags only.
- **Chain forming over the speed limit** (`sumo_chain:ChainForm`, the launcher's "Chain forming (old)").
- **The zipper merge and the route guard** (`traffic/sumo_zipper.py`, `traffic/route_guard.py`): collisions after
  the lane drop.
- **Wave smoothing**: branch `archive/sumo-wave-smoothing`.

## Checks

    python -m pytest -q                 # the tests
    python tools/repo_audit.py          # nothing unreferenced, no dangling import, path or link, no removed path back

CI runs both on Windows for every push and pull request. Work that is not part of the release (reinforcement
learning, the Python rule driver's benchmarks, physics cars, perception, most older scenes) was removed on
December 15, 2026; it is in commit
[`17ea4e4`](https://github.com/hudsonkaneko/hivemind-traffic/tree/17ea4e4), kept as branch
[`archive/pre-cleanup-main`](https://github.com/hudsonkaneko/hivemind-traffic/tree/archive/pre-cleanup-main), and on the
older `archive/` branches.
