# Hivemind Traffic

A SUMO simulation of the LA I-10/I-110 interchange in which a share of the cars are automated and some of those
are linked into a "hivemind": they follow each other closely, reroute on road speeds they share, form lines, and
brake together over the link. The sweep runner measures the whole fleet against plain automated cars and an
all-human run; a live 3D view draws a running scene in Isaac Sim.

![The live 3D view of release v8: the stacked I-10/I-110 interchange with lines of yellow hivemind block cars joined by cyan and violet links, and red and green pins over cars asking for or opening a gap on a flyover](documentation/media/live-view-v8.gif)

*The live 3D view, release v8, eight minutes into a run: 1,000 cars, 80% of them hivemind, drawn as block cars on
the textured city model (9 s, real time). Yellow cars are hivemind, white cars are human drivers. A cyan line joins
a car to the hivemind car it follows closely, a violet line one it is closing up on, and a line turns red while the
leader brakes. A red pin marks a hivemind car asking for a gap, green pins the hivemind cars opening one for it. Map
data © OpenStreetMap contributors (ODbL).*

**Current release: v8** ([what is new in v8](documentation/release-v8.md)): the tag `v8` and its entry on the
[Releases page](https://github.com/hudsonkaneko/hivemind-traffic/releases). `main` can be newer; the
[change log](documentation/CHANGELOG.md) lists what changed since.

## Start here

- **[Handoff guide](documentation/handoff.md)**: install, check the machine, run a sweep, which arm is which, what
  the output columns mean, known issues.
- Release guides, newest first: [v8](documentation/release-v8.md), [v7.2](documentation/release-v7.2.md),
  [v7.1](documentation/release-v7.1.md), [v7](documentation/release-v7.md), [v6](documentation/release-v6.md),
  [v5](documentation/release-v5.md), [v4](documentation/release-v4.md), [v3](documentation/release-v3.md) (the
  simulation, every arm and every output file), [v2](documentation/release-v2.md).
- [Change log](documentation/CHANGELOG.md).

## Quick commands

Python 3.11, from the project folder. After the first two lines, `python` stands for
`.venv-traffic\Scripts\python.exe`: the system's own Python does not have the packages.

    py -3.11 -m venv .venv-traffic
    .venv-traffic\Scripts\python.exe -m pip install -r requirements-ci.txt
    python experiments/sumo_sweep.py smoke                  # the machine check: every release arm, strict check
    python tools/sweep_launcher/selftest.py                 # the launcher's own check
    sweep-launcher.cmd                                      # the launcher window (Windows)
    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 40 --measure-from 1200 --arms av-off av-hive av-v7 av-v8 av-tight-app --tag my-sweep

The live 3D view needs Isaac Sim (Windows, GPU). `view-launcher.cmd` opens a window that runs the latest release:
choose the cars, the hivemind share and the map (a **City model** tick box), then press Start.
`python tools/view_launcher/launcher.py --print` prints its command. By hand (without `--behaviour`, the v3 layers):

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sumo-hive --launch-server --view free --vehicle proxy --out outputs/live-loop/sumo-hive

Add `--road-model city` to draw the textured city model (`highway_usd/la_10_110_city/`: the same roads and lanes,
with textures, a textured sky, buildings, sidewalks and street props).

## What is in the repository

| Folder | What it holds |
| --- | --- |
| `experiments/` | `sumo_sweep.py` (run, smoke, collect, check, plan, bench), `live_traffic_server.py` (traffic side of the live view), `shared_brake_test.py` (the braking model behind the safety claim) and the sweep's helpers |
| `traffic/` | the LA sandbox (`la_sandbox.py`), the hivemind layers (`sumo_follow`, `sumo_reroute`, `sumo_chain`, `sumo_link`, `sumo_room`, `sumo_queue`, ...), drivers, goals, ledgers and scoring |
| `tools/sweep_launcher/` | the launcher window, and `sweep-launcher.cmd` at the top to open it |
| `tools/view_launcher/` | the 3D view launcher window, and `view-launcher.cmd` at the top to open it |
| `scripts/` | the live Isaac view (`live_isaac_viewer.py`) and its helpers, plus older build scripts the sandbox imports |
| `highway_usd/la_10_110/` | the LA road model (OpenUSD and lane graph); licence and sources in its [README](highway_usd/la_10_110/README.md) |
| `highway_usd/la_10_110_city/` | the same model with the textured city around it, drawn by the live view's `--road-model city`; what was checked in its [PROVENANCE](highway_usd/la_10_110_city/PROVENANCE.md) |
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
