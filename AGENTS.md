# Highway Sim workspace scope

Use the root of the current Git checkout (containing this file) as the project
root. On the maintainer's workstation, the canonical checkout remains
`C:\Users\hudso\Documents\highwaysim`. Other contributors use their own clone's
path; do not create that maintainer path on their machine. Temporary clean-clone
validation sandboxes may live under this checkout's ignored `outputs/` directory;
they are disposable test inputs, not competing active development workspaces.

**ONLY use this directory as the active project workspace.** Before any project
command or edit, verify the working directory resolves to this root or one of
its children. If a chat opens in a legacy folder, explicitly select this root
instead; do not infer the working folder from the GitHub repository name.
This rule supersedes older project-location notes. Do not read recovery archives
as current implementation or use them for new work; consult them only for an
explicit recovery/audit task. User-provided source assets may be read/copied from
elsewhere, but all prepared assets and project outputs belong under this root.

- Create and modify project code, assets, documentation, logs, checkpoints, and generated outputs only inside this folder.
- Do not use `C:\Users\hudso\Documents\ChatGPT\Highway Sim` as a project root. It is retired, not an active compatibility workspace.
- `C:\isaacsim` and `C:\Users\hudso\Documents\IsaacLab` are external runtime dependencies. Read or execute them when needed, but do not relocate or modify them as part of ordinary Highway Sim work.
- Record meaningful implementation, training, asset, and parameter changes in `documentation/`.
- Put trained policies and evaluation artifacts in `outputs/`, and runtime logs in `logs/`.

## Consolidated workspace (2026-10-02)

- This local folder is the checkout of `https://github.com/hudsonkaneko/hivemind-traffic`.
- `C:\Users\hudso\Documents\expired_highwaysim` contains recovery archives only. Do not run, edit, or publish from those copies.
- The former `Documents\hivemind-traffic` and `Documents\ChatGPT\Highway Sim` locations are retired. Do not recreate competing workspaces there.
- Vehicle preparation belongs in `vehicles/sim_ready/<vehicle-name>/source` and sequential `v01`, `v02`, etc. folders. Keep version-specific documentation, evidence, and logs in their normal top-level directories.
- Historical manifests and evidence from before 2026-12-15 are on branch `archive/pre-cleanup-main`; their old absolute paths describe where those runs happened, not the current workspace.
- Keep the traffic (SUMO) and Isaac runtime dependencies isolated: the traffic environment from `requirements-ci.txt` (see `documentation/handoff.md`), Isaac's own `python.bat` for the live view; never install the traffic requirements into Isaac's Python.
- Commit and push tested meaningful changes. Do not commit local configuration, installed runtimes, generated scans, or checkpoints accidentally.

## What `main` holds (since 2026-12-15)

`main` holds only what the current release runs or documents: the SUMO sweep and its arms, the launcher, the live
Isaac view and its traffic server, the LA road model, their tests, the release guides, the handoff guide and the
notes they cite. Everything else from before the cleanup (reinforcement learning, the Python rule driver, Isaac
Lab and physics cars, lidar and cameras, showcases, the old `demo.cmd` / `python -m hivemind demo` launcher, older
road models, frozen evidence) is on branch `archive/pre-cleanup-main` (commit `17ea4e4`). Read it there for history
or recovery; do not copy it back to `main` without the user's go.

- Run `python tools/repo_audit.py` before committing to a branch that will merge into `main`; CI runs it too. Every
  new file must be reached from the release: imported by release code or a test, or linked from a release guide,
  the handoff guide or README. A probe or study that will not ship stays on its own branch.
- `python tools/repo_audit.py --why PATH` shows what keeps a file. Paths in `tools/removed-paths.txt` must not come
  back; to restore one on purpose, delete its line in the same change.

## Development continuity

- User preference (2026-11-08): use descriptive branch names without a `codex/`
  prefix. Rename branches while preserving their commits; this is not permission
  to delete development work. Check open pull requests first: GitHub closes a
  pull request when its head branch is renamed. Account for that migration effect
  and preserve existing review history.
- Follow `documentation/workflow.md`: feature branches, code/tests/documentation
  together, tested GitHub checkpoints, and pull-request review before merging.
- Current work is the SUMO hivemind releases: README, `documentation/handoff.md`, the release guides
  (`documentation/release-v*.md`) and the CHANGELOG. The earlier overall plan (`documentation/hybrid-roadmap.md`)
  is on `archive/pre-cleanup-main`; preserve experiment evidence rather than rewriting its meaning.
- Update `documentation/CHANGELOG.md` and the relevant release guide or note for
  each meaningful milestone. Keep the Google engineering guide aligned when
  authorized and connected; report sync status honestly.
- The demo is the live Isaac view (`scripts/live_isaac_viewer.py`, see `documentation/release-v3.md`). The older
  SUMO-motion demos and the physical-car foundation (`documentation/physics-vehicle-foundation.md`) are on
  `archive/pre-cleanup-main`.
- User preference (2026-10-04): involve the user directly when reaching Isaac Lab
  policy training. Explain and agree on observations, actions, rewards, algorithm,
  training budget and evaluation before launching training. Scripted controllers,
  environment plumbing and bounded validation may proceed now; do not interpret
  that authorization as permission to begin unattended training.

## Sensor-driven training plan (archived)

User preference (2026-11-02): `documentation/sensor-driven-training-roadmap.md` is the living plan for structured
driving, imperfect observations, and camera/LiDAR policy integration. That work is paused and the roadmap is on
`archive/pre-cleanup-main`. If it resumes, restore the roadmap (and `documentation/hybrid-roadmap.md`) from there
and keep it as before: update its status, next action, evidence links, decisions and append-only progress history
alongside the relevant note and CHANGELOG; preserve prior results and acceptance criteria; distinguish proposed
work from verified capability.

This is project memory maintained during project work, not a background watcher.
Keep the engineering guide synchronized using the procedure below. Record pending
sync honestly if a service is unavailable. A roadmap or proposed budget does not
authorize training; present the resolved configuration before a new launch.

## Connected engineering guide

User preference (2026-10-22): the Google engineering guide and its GitHub Markdown
copy must stay aligned whenever the guide is updated from this project chat.
The binding is `documentation/engineering-guide.sync.json`; the readable copy is
`documentation/engineering-guide.md`. Follow the **Chat-managed Markdown mirror**
procedure in `documentation/learning-guide-sync.md` for each guide update.

- Use the connected Google Drive tools to read the current full document, make
  revision-guarded scoped edits, and verify the native readback. Preserve all tabs
  and historical evidence. Refresh the Markdown from that verified full read with
  `scripts/sync_engineering_guide.py`, then commit/push the mirror and manifest
  alongside the related documentation change. This standing user authorization
  covers guide synchronization; it does not authorize new training or messaging.
- Do not hand-edit the generated mirror or discard divergent Markdown edits.
  Reconcile differences first. If either service is unavailable, record which
  copy is pending and report it honestly; do not claim both are synchronized.
- This is a chat-managed workflow, not an unattended watcher. Direct edits in
  Google Docs or GitHub outside this workflow require a fresh read/reconciliation.

## Required OpenUSD authoring discipline

User requirement (2026-10-06): always maintain a clean, clearly named scene
hierarchy and standard OpenUSD/Omniverse composition workflows, including during
prototyping. Follow `usd/SCENE_STRUCTURE.md` before creating or changing stages,
asset generators, importers, exporters, vehicle packages, or viewer scenes.

- Separate Environment, Vehicles, Lighting, Cameras, Physics and Debug concerns.
  Use stable vehicle identities and descriptive component names; avoid anonymous
  mesh dumps, incidental creation-order names, and scattered hardcoded prim paths.
- Reference reusable vehicle/environment/prop assets. Use payloads for heavy,
  selectively loadable content, not indiscriminately on every small prim.
- Keep asset geometry/materials, physics/sensor configuration, scene assembly,
  and live/replay/debug opinions in appropriate separate layers. Keep published
  sources immutable during simulation. Preserve composition in authored stages;
  flattened diagnostic snapshots are explicitly labeled exceptions.
- Use valid defaultPrim, units/axes, model kinds and portable asset paths. Do not
  blindly instance mutable physics, wheel, joint or sensor hierarchies. Required
  collision and sensing content must stay loaded while a simulation is active.
- Existing prim paths are integration contracts: migrate relationships, runtime
  handles, sensor mounts, ID mappings and tests together. Do not rearrange prims
  in a running physics stage or rewrite historical results for cosmetic cleanup.
- Inspect the composed hierarchy AND layer/composition structure before calling
  a scene finished; add appropriate structure/regression checks with each scene
  implementation. Document runtime-owned namespace exceptions explicitly.

## Shared assistant training coordination

The one editable coordination document is `TRAINING_COORDINATION.md` in the
parent directory of Git's common directory. Resolve
`git rev-parse --path-format=absolute --git-common-dir`, take its parent, and
read/update that parent's `TRAINING_COORDINATION.md`. On this workstation it is
`C:\Users\hudso\Documents\highwaysim\TRAINING_COORDINATION.md`.

Read the latest full master before related training, evaluation or overlapping
edits. Update that same master at task milestones, re-read immediately before
scoped changes, and reconcile concurrent edits instead of overwriting them.
Follow the recorded worktree ownership and completion/failure-only handoff;
preserve active run inputs. `documentation/shared-training-plan.md` is a
generated publication snapshot, not an independently editable plan. Refresh and
publish it from the master through the assigned documentation worktree. No
background LLM watcher or new training is authorized by this project memory.
