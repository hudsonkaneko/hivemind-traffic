# Release v7.2: a green dot on lone hivemind cars in the 3D view (December 17, 2026)

What this release is: release v7.1 ([release-v7.1.md](release-v7.1.md)) plus one change to the live 3D view.
**No driving code changed.** Every arm, the junction hold and repeatable runs are those of v7, so v7, v7.1 and v7.2
cells of the same arm and seed are comparable, and nothing needs to be run again.

Start from the [handoff guide](handoff.md); this page only covers what is new since v7.1.

## 1. What changed

| Change | Where | Effect on the sweep |
| --- | --- | --- |
| A small glowing green dot over each hivemind car that has no link drawn, fading out while one of its links is drawn | `scripts/live_isaac_viewer.py`, `scripts/live_window.py` | none: the dots only read the frames the view already draws |

### The lone-car dots

In the 3D view, hivemind cars that have no link drawn looked much like the grey SUMO cars. Each of them now carries
a small glowing green dot hovering over its roof. A dot is one hivemind car on its own; lines between roof nodes
are hivemind cars working together.

- **When a dot shows:** over a hivemind car none of whose links is drawn. A car counts as linked by the same rule
  that draws its white roof node: a link that is not a report, between two cars on the road, shorter than 60 m.
  With `--links off`, every hivemind car has a dot. SUMO's own cars never have one.
- **The fade:** once one of the car's links is drawn, its dot shrinks away over 0.4 s; when the car is on its own
  again, the dot grows back over 0.4 s. A link drawn for a single frame barely dents the dot.
- **Size:** 0.25 m radius, the same at every distance. Up close it is plain; in the widest shots, hundreds of
  metres away, it is too small to see.
- **Switching it:** the panel's **Lone-car dots: on / off** button (in the view's window and in Isaac Sim's own
  panel). `--lone-dots on|off` sets how the view starts (on by default, so the 3D view launcher's command shows
  them). The panel text gives how many hivemind cars have a dot.

The view is a kinematic replay of SUMO, not physics, and writes no results.

## 2. How to run it

Sweeps: as in v7 (handoff guide, section 3).

Live 3D view: as in v7.1, with `view-launcher.cmd` (the dots are on). From the command line, add
`--lone-dots off` to start without them.

## 3. Known limits (read before writing a claim)

Every limit in the v3 to v7.1 guides still applies. New in v7.2:

1. **No sweep was run again for this release**, because no driving code changed.
2. **At a fixed size the dots cannot be seen in the widest shots.** This was chosen over a dot that grows with
   distance, which drew far dots as balloons floating over the cars.
3. **The fade was checked by a test and by the view's log** (dots counted part way through a fade), not caught on
   camera.
4. **Frame rate:** the dots cost between about 2% and 11% of the frame rate in two back-to-back pairs of runs, both
   measured while other programs were using the GPU. Not measured on an idle PC, or at 1,400 or 2,000 cars.
5. **Checked on one PC** (Windows 11, Isaac Sim 6.0.1, RTX 5070), not on a fresh clone.

## 4. Checks for this release

All on the 16-core PC (Windows 11, Isaac Sim 6.0.1, RTX 5070), December 17:

- `tests/test_hive_links.py` (dots only over unlinked hivemind cars, the fade out and back in, the switch, the panel
  button) and the whole suite with `.venv-traffic`: 221 passed, 18 skipped. The USD tests, skipped without `pxr`,
  pass with it. Repository audit clean.
- The 3D view launcher's default command run headless with fixed cameras (`--no-window-process --test`): city
  model, 600 cars of which 300 hivemind cars with the v7 layers, about 70 s each run, 0 collisions, 0 teleports. At
  each log line 118 to 196 hivemind cars had a dot, and 1 to 5 dots were part way through a fade.
- Frame rate, with the detailed car models, while other programs were using the GPU (95% busy with no Isaac Sim
  running): dots on 37.7 and dots off 38.4 frames per second, run back to back; in a second pair, v7.1 at 29.0 and
  v7.2 at 25.8. v7.1's own check, earlier the same day, gave 44.6.
- Windows CI (the repository's CI job: clean clone, audit, whole suite) passed on the dot's pull request (160), on
  both of its commits.
