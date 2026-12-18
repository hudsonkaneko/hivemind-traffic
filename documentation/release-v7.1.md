# Release v7.1: the textured city in the 3D view, and a 3D view launcher (December 17, 2026)

What this release is: release v7 ([release-v7.md](release-v7.md)) plus changes to the live 3D view, the install and
the repository. **No driving code changed.** Every arm, the junction hold and repeatable runs are those of v7, so v7
cells and v7.1 cells of the same arm and seed are comparable, and nothing needs to be run again.

Start from the [handoff guide](handoff.md); this page only covers what is new since v7.

## 1. What changed

| Change | Where | Effect on the sweep |
| --- | --- | --- |
| A 3D view launcher: a window that starts the live view, with a **City model** tick box | `view-launcher.cmd`, `tools/view_launcher/` | none |
| The textured city model, for the 3D view only | `highway_usd/la_10_110_city/`, `--road-model city` | none: SUMO, the sweep and the traffic server use `highway_usd/la_10_110` |
| The 3D view's links drawn as roof nodes, brake lights on every car, sharper moving cars | `scripts/live_isaac_viewer.py`, `traffic/hive_links.py` | none: the links only read SUMO |
| A clean install that runs (`libsumo` pinned, its DLLs found on Windows), and the handoff guide | `requirements-ci.txt`, `traffic/__init__.py`, `documentation/handoff.md` | none |
| The repository keeps only what the releases use, with an audit that keeps it that way | `tools/repo_audit.py`, `tools/removed-paths.txt` | none: cells identical to v7 in every result column |

### The 3D view launcher

`view-launcher.cmd`, at the top of the project, opens a small window. It is separate from the sweep launcher
(`sweep-launcher.cmd`), which still only runs sweeps.

- **Scene:** hivemind on SUMO (`la-sumo-hive`: a share of the cars with the release layers), SUMO only (`la-sumo`:
  every car one of SUMO's drivers), or the older sandbox (`la-sandbox`).
- **Hivemind layers:** v7 (the default), v6, v5, v4, v3 or none. These are the layers of the sweep's `av-v7`,
  `av-v6`, `av-tight-brake-room`, `av-tight-chain`, `av-hive` and `av-off` arms; a test fails if the two lists ever
  differ.
- **Cars in the scene:** 600 (the default), 1,000, 1,400 or 2,000. **Hivemind share:** 0 to 100% (50% by default;
  the view's own slider changes it while it runs).
- **City model** (ticked by default): the textured city. Unticked: the standard model, as in v7.
- **Detailed car models:** greyed out when the prepared car models are not on the PC
  (`scripts/prepare_traffic_models.py`); the cars are then drawn as blocks.
- **Camera at the start**, and the path to Isaac Sim's `python.bat` (`isaac_root` in `hivemind.local.json`, else
  `C:\isaacsim`).

The window shows the exact command it will run; **Copy command** copies it. **Start** opens Isaac Sim's log in its
own console, and the view's own window opens about a minute later. The launcher will not start a second view while
one is running (ports 47110 and 47111 in use), and warns when a sweep from the sweep launcher is running (the view
slows it). It remembers the last choices in `outputs/live-loop/view-launcher-last.json`.
`python tools/view_launcher/launcher.py --print` prints the command for given choices without opening the window.

The view is a kinematic replay of SUMO, not physics, and writes no results.

### The textured city model

`highway_usd/la_10_110_city/` is a teammate's environment build of the LA model: the same road decks, lane paint,
lane graph, spawn points, signs, origin and units as `highway_usd/la_10_110`, with textures, a textured sky,
detailed buildings, landscaping, sidewalks, street paint and about 10,000 trees, lights, signals and street
furniture. `PROVENANCE.md` in that folder lists the source, what was left out and the checks.
`tests/test_road_model_city.py` fails if the two models' lanes, signs, origin, units or decks ever differ.

### The 3D view's links, brake lights and render settings

- **Links** (`--link-style nodes`, the new default): a white node on each linked hivemind car's roof and one thin
  straight segment per link, coloured by what the link does: cyan tight, violet closing, red braking, green
  speeding up. A link that the link-braking layer (v5 and later) is braking stays red for 0.5 s. Segments longer
  than 60 m are not drawn. The older styles are `lines`, `ribbon` and `beads`.
- **Brake lights on every car** (`--brake-lights on|off`): lit while slowing or standing, brighter after a hard
  brake, held long enough that SUMO's on and off steps show as one brake.
- **Render defaults:** DLAA anti-aliasing with the denoiser on, so moving cars are drawn cleanly. `--antialias`,
  `--denoiser`, `--render-mode`, `--dlss-mode` and `--jpeg-quality` change them.

## 2. How to run it

Sweeps: as in v7 (handoff guide, section 3).

Live 3D view, on a Windows PC with Isaac Sim and a GPU: open `view-launcher.cmd`, choose, press Start. The command
it runs with the default choices is:

    C:\isaacsim\python.bat scripts/live_isaac_viewer.py --scene la-sumo-hive --launch-server --view free ^
        --vehicle full --road-model city --total 600 --share 50 ^
        --behaviour traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrakeEase+traffic.sumo_room:MergeRoom ^
        --out outputs/live-loop/view-<time>

Without `--behaviour` the viewer itself still runs the v3 layers, and without `--road-model` the standard model.

## 3. Known limits (read before writing a claim)

Every limit in the v3 to v7 guides still applies. New in v7.1:

1. **No sweep was run again for this release**, because no driving code changed. The repository cleanup's own
   checks found the same cells as v7 in every result column (its change log entry).
2. **The city model adds about 94 MB** to the repository. Its frame rate was measured at 600 cars only (57.1 frames
   per second against 57.2 with the standard model, v3 layers, on the PC's RTX 5070), not at 1,400 or 2,000. `--light dusk`
   dims only the view's own sun with it; the model's textured sky stays at day strength.
3. **The launcher was checked on one PC** (Windows 11, Isaac Sim 6.0.1, RTX 5070), not on a fresh clone. It runs
   with the sweep's Python (`.venv-traffic`), so that must be installed first.
4. **In the 3D view, hard stops at the zipper merge n35 (8 to 9 m/s²) remain**, in every arm, as in v7.

## 4. Checks for this release

All on the 16-core PC (Windows 11, Isaac Sim 6.0.1, RTX 5070), December 17:

- `tests/test_view_launcher.py` (7 tests) and the whole suite with `.venv-traffic`: 219 passed, 17 skipped.
  Repository audit clean.
- The launcher window opened: every choice drawn, and the command it shows is the one `--print` gives.
- The launcher's default command run headless, with fixed cameras added (`--no-window-process --test`): the city
  model drawn, 600 cars on the road of which 300 hivemind cars with the v7 layers (as the traffic server reported
  them), 75 s of traffic, 0 collisions, 0 teleports, 44.6 frames per second on average (lowest 38.5) with the
  detailed car models.
- Windows CI (the repository's CI job: clean clone, audit, whole suite) passed on the pull request.
