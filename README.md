# Hivemind Traffic

A SUMO simulation of the LA I-10/I-110 interchange in which a share of the cars are automated and some of those
are linked into a "hivemind": they follow each other closely, reroute on road speeds they share, form lines, and
brake together over the link. The sweep runner measures the whole fleet against plain automated cars and an
all-human run; a live 3D view draws a running scene in Isaac Sim.

**Current release: v7** ([GitHub Releases](https://github.com/hudsonkaneko/hivemind-traffic/releases)).

## Start here

- **[Handoff guide](documentation/handoff.md)**: install, check the machine, run a sweep, which arm is which, what
  the output columns mean, known issues.
- Release guides, newest first: [v7](documentation/release-v7.md), [v6](documentation/release-v6.md),
  [v5](documentation/release-v5.md), [v4](documentation/release-v4.md), [v3](documentation/release-v3.md) (the
  simulation, every arm and every output file), [v2](documentation/release-v2.md).
- [Change log](documentation/CHANGELOG.md).

## Quick commands

Python 3.11, from the project folder:

    py -3.11 -m venv .venv-traffic
    .venv-traffic\Scripts\python.exe -m pip install -r requirements-ci.txt
    python experiments/sumo_sweep.py smoke                  # the machine check: every release arm, strict check
    python tools/sweep_launcher/selftest.py                 # the launcher's own check
    sweep-launcher.cmd                                      # the launcher window (Windows)
    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 --arms av-off av-hive av-v6 av-v7 av-tight-app --tag my-sweep

The live 3D view needs Isaac Sim (Windows, GPU):

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sumo-hive --launch-server --view free --vehicle proxy --out outputs/live-loop/sumo-hive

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
older code that the LA sandbox is still built on (its network, demand and stepping come from the earlier
rule-driver environment). The sweep imports them but runs no learned policy; nothing there is a release feature.

## Checks

    python -m pytest -q                 # the tests
    python tools/repo_audit.py          # nothing unreferenced, no dangling import, path or link, no removed path back

CI runs both on Windows for every push and pull request. Work that is not part of the release (reinforcement
learning, the Python rule driver and its benchmarks, physics cars, perception, older scenes) was removed on
December 15, 2026; it is in commit
[`17ea4e4`](https://github.com/hudsonkaneko/hivemind-traffic/tree/17ea4e4), kept as branch
[`archive/pre-cleanup-main`](https://github.com/hudsonkaneko/hivemind-traffic/tree/archive/pre-cleanup-main), and on the
older `archive/` branches.
