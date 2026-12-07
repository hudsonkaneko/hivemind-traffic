# Merge drive: staged merges a person drives with two pedals (v01)

December 6, 2026. Branch `2026-12-03-isaac-live-test`. Everything here is a SUMO run (kinematic, not physics) of
staged scenes on the LA model's Adams on-ramp. No benchmark row was run, no gate or environment rule changed, and
nothing was trained. No person has driven yet: the numbers below are the drivers alone.

**Correction, December 7, 2026.** The `live` background's numbers below were measured with the ramp driver's merge
plan off: the zipper copy of the corridor had no yield entry in the lane graph, so v09-ramp drove the ramp on its
side-by-side rule alone, as the live scene itself had since 3ab376c. They describe the scene as it ran, and the speed
floor what-if was measured in that state too. The entries are now declared and the `live` background is driven by
`rule:hivemind-v14-ramp`; `--no-ramp-entries --driver rule:hivemind-v09-ramp` reproduces the numbers below. The fix,
the new driver and its results are in `documentation/ramp-zipper-driver-v01.md`. (Later the same day the `live`
background's driver became `rule:hivemind-v15-ramp`, which drives these staged scenes as v14-ramp does:
`documentation/ramp-commit-driver-v01.md`.)

## What the user asked

> ok what if you make basically a simulator of merges that vary in type. like they come at the same time or one is
> staggered. then give me only accelerate and brake control to get a baseline of behavior that should be the target
> for training. don't do anything once we get the data but give me your opinion on this idea

> ok but looking at the actual cars moving. there's a lot of pausing slowing down and just overall not merging like
> people would in real life. how can we combine this approach to rule out those breaking issues and slowing down

> how can we fix sample size issue

> ok let's work on that. why don't u think we should do 4 and 5

"That" is the combination proposed in answer to the sample-size question: short scenes chosen on a grid, a few
fitted numbers in place of a cloned network, and taking over from the driver only where it goes wrong. Judging clips
(4) and letting reinforcement learning supply the volume (5) are not built: both are steps that train something,
and the instruction is to do nothing once the data is in. They also need what this build produces first: clips of
good merges to compare against, and a target to train toward.

## What was built

| File | What it is |
|---|---|
| `traffic/merge_drive.py` | The scenes, where their cars are placed, the pedals, the guard switch, one drive's record and its summary |
| `experiments/merge_drive.py` | The local page's server, and `--auto` (a driver alone through a scene list) |
| `experiments/merge_drive_page.html` | The page: road from above with the driven car's heading up, pedals, result card |
| `experiments/merge_drive_fit.py` | A session's drives as a few numbers with intervals; reads files, runs nothing |
| `tests/test_merge_drive.py` | 29 tests; one drives a real scene in SUMO and is skipped without the LA corridors |

To drive:

```
.venv-traffic\Scripts\python.exe experiments/merge_drive.py --out outputs/merge-drive/session-01
```

(`.venv-traffic` is at the main checkout's root; from a worktree give its full path. Run it from the worktree's
root, so the drives land in that worktree's `outputs/`.)

Then open `http://127.0.0.1:47130/`. Up arrow or W accelerates, down arrow or S brakes, Space brakes hard, no key
holds the speed; a game controller's triggers work too. Enter starts the next scene. A scene lasts about 20 s.

### The environment is the benchmark's

A scene runs in `environments/hivemind_env.HivemindEnv`, the class every hive-mind step runs, on the Adams corridor
(hivemind-train row 20's case). The driven car's acceleration goes through the environment's own step, so the same
limits and the same guard apply to a person as to a driver, and the environment's own merge checks grade both.
Only the traffic is this module's: cars placed by rule in place of the row's seeded traffic.

### A scene

| Setting | Values | Meaning |
|---|---|---|
| role | ramp, main | The driven car is the ramp car, or the right-lane car that meets a ramp car of ours |
| speed | slow, medium, fast | The right lane runs at 55%, 75% or 95% of its 60 mph limit (33, 45, 57 mph) |
| gap | 1.0, 1.4, 2.0, 3.0 s (live); 1.5, 2.0, 3.0 s (benchmark) | Time gap between two right-lane cars, bumper to bumper, on top of 2.5 m |
| offset | 0, 0.25, 0.5, 0.75 | 0: a right-lane car reaches the merge point when the ramp car would. 0.5: the ramp car would arrive mid-gap |
| background | live, benchmark | SUMO's cars and merge node as in the live scene (zipper node, 1.0 to 1.3 s followers) or as in the benchmark (priority node, 1.5 to 2.0 s followers) |

The ramp car starts 9 s from the merge point at 34 mph (75% of the ramp's 45 mph limit). "Would arrive" is a
steady approach: 1 m/s² toward the lower of the ramp's limit and the lane's speed. SUMO's cars hold their lane's
speed and keep their lane, so the gap a scene offers is the gap the driven car meets. The `starter` list is the slow
and medium lanes, every gap, offsets 0 and 0.5, each twice (32 scenes with the live background); `grid` is every
combination once (48).

### Three ways to drive, and the guard switch

- **I drive.** The person's pedals are the car's request at every step.
- **The driver drives, I take over.** The driver (`rule:hivemind-v09-ramp`, the live scene's) decides until a pedal
  is pressed; while one is down the person decides. Each step records who decided.
- **The driver alone.** For comparison, in the page or with `--auto`.

With the guard off, the driven car is not held by the environment's following and lane-end bounds (its speed limit
and its drive limit stay), and what the guard would have allowed is recorded. A person can then collide; a
collision ends the scene and is counted.

The pedals: accelerate asks for 2.0 m/s², the environment's most; brake for -2.5; hard brake for -4.5, its limit. A
pedal moves the request at the environment's comfort rate (4 m/s³), and a pedal held at the speed limit holds the
limit, so a held key is not counted against the person as a guard intervention.

### What a drive records

Every 0.1 s: the driven car's 121-number observation, the person's pedals and request, the driver's own request for
the same state (in every mode), what the environment applied, each bound of the guard, and every car's lane,
position, speed and acceleration. One file per drive under `<session>/drives/` and one line in
`<session>/drives.jsonl` with the summary: time to the merge point against the steady approach, lowest speed,
stops, hard braking, the gaps ahead and behind at the merge, how hard the car behind braked, how long the guard
held the car and by which bound, and the environment's stable-merge and merge-quality checks.

### The fit

`experiments/merge_drive_fit.py <session folders>` gives, per driver and role: the gap taken and refused (and the
gap at which taking is as likely as refusing, when both happened), the gaps on either side at the merge, lowest
speed, pedals used, following distance, each with a 90% interval from resampling the drives. For scenes driven
twice it says how far apart the two drives are; that is the measure of how many drives are enough. For scenes
driven by a person and a driver it puts them side by side. For slowdowns it says whether the guard was holding the
car or the request was the driver's own.

## First results: the drivers alone on the starter scenes

`--auto starter`, uncharged development runs, about one second of machine time per scene. A driver repeats itself
exactly on the second seed (only the other lanes' cars move, and they keep their lanes), so the counts are distinct
scenes.

| Driver, role, background | Scenes | Merged | Collisions | Fell under 60% of the lane's speed | Braked at -3 m/s² or harder | Lowest speed | Guard held the car | Merge quality passed |
|---|---|---|---|---|---|---|---|---|
| v09-ramp, ramp car, live | 16 | 16 | 0 | 5 | 12 | 7 mph | 0 | 2 |
| expert v12, ramp car, live | 16 | 15 | 1 | 1 | 9 | 18 mph | 0 | 3 |
| v09-ramp, ramp car, benchmark | 12 | 8 | 0 | 8 | 5 | stopped | 2 | 1 |
| v09-ramp, right-lane car, live | 16 | 16 | 0 | 9 | 10 | 5 mph | 0 | 2 |

What they show:

- **The slowing is the driver's own request.** With the live background the guard held the driven car in none of
  the 16 scenes, in either role. Every slowdown was asked for by the driver.
- **How it slows** (v09-ramp, slow lane, 3.0 s gaps, mid-gap offset, `ramp-live-slow-gap30-off50`): it accelerates
  down the ramp to 43 mph against a 33 mph lane, reaches the merge point 1.4 s early and beside the car it should
  follow, brakes at the environment's limit (-4.5 m/s²) from the merge point on, and crosses the junction at 9 mph.
  The right-lane car behind slows from 32 to 20 mph for it. The same pattern at 45 mph with 1.4 s gaps
  (`ramp-live-medium-gap14-off50`): 16 mph in the junction.
- **Expert v12 slows less and collided once**: slow lane, 2.0 s gaps, same-time offset. It entered the junction at
  40 mph beside a right-lane car doing 30 mph and met it where the two junction lanes join. This is a staged scene
  with the live background, which v12 was not built for; it is not a benchmark result.
- **With the benchmark's background the ramp car waits.** In the four scenes with 1.5 s gaps it had not merged
  after 45 s. Two of them stood still for 8 to 9 s.
- **As the right-lane car** the driver fell under 60% of the lane's speed in 9 of 16 scenes, lowest 5 mph.
- **Merge quality** (the benchmark's rolling check) passed in 1 to 3 scenes per row. Its speed-match part compares
  the car with the environment's own target speed.

Two things the environment's rules imply for a person's drives, read from the code, not yet seen in a drive:

- The guard's following bound keeps 1.5 s behind the car ahead (`environments/highway_stage1_env.
  acceleration_constraints`). With the guard on, a person cannot follow closer than that after merging.
- The stable-merge check fails a merge whose headway in the 8 s after it falls under 1.5 s or whose time to
  collision falls under 3 s (`traffic/highway_v05_metrics.PostMergeTracker`). A person who merges closer than that,
  as people do, fails the check however smooth the merge is.

## A what-if: a speed floor under the driver

The user, December 6, 2026: "what if we just don't allow them to go under a certain speed on the merge".

Tested the same evening as an option of the driver-alone runs (`--auto starter --floor 0.6`, with `--no-guard` to
lift the following and lane-end bounds). It is a what-if on the staged scenes, not a driver: the driver's request
passes through `floor_request` in `traffic/merge_drive.py`, which lets the car brake only as far as the floor (a
share of the lane's speed) and asks a car under the floor to speed up. No driver, gate or environment rule is
changed, and the live scene does not use it. SUMO only (kinematic), uncharged development runs, distinct scenes.

| v09-ramp as the ramp car | Scenes | Merged | Collisions | Lowest speed | Scenes with braking at -3 m/s^2 or harder | Followed closer than 1.0 s | Car behind braked at -3 m/s^2 or harder |
|---|---|---|---|---|---|---|---|
| Live traffic, no floor | 16 | 16 | 0 | 7 mph | 12 | 0 | 2 |
| Live traffic, floor 60% | 16 | 16 | 0 | 19 mph | 12 | 0 | 2 |
| Live traffic, floor 80% | 16 | 15 | 1 | 14 mph | 11 | 3 | 2 |
| Benchmark traffic, no floor | 12 | 8 | 0 | stopped (17.7 s in all) | 5 | 0 | 2 |
| Benchmark traffic, floor 60% | 12 | 12 | 0 | 13 mph | 5 | 0 | 4 |

- **A 60% floor ends the crawling.** With the live traffic the lowest speed goes from 7 to 19 mph and every scene
  still merges without a collision; the floor acted in 6 of the 16 scenes and the other 10 are step for step the
  same. With the benchmark's traffic the four scenes that never merged (1.5 s gaps) now merge, with no stop.
- **It does not end the hard braking.** The car still brakes at -3 m/s^2 or harder in 12 of 16 scenes (145 steps
  before, 108 with the floor): it arrives beside a car as before and the floor only ends the braking sooner. The
  cause is the timing of the approach, which a floor does not touch.
- **Somebody else pays in the benchmark's traffic.** In one of the four scenes that now merge, the SUMO car behind
  brakes at 9.0 m/s^2 (SUMO's emergency braking), and in a scene that merged before it now brakes at 6.0 where it
  braked at 1.6. The benchmark's merge quality check allows -3; the car behind breaks that in 4 of 12 scenes with
  the floor and 2 without.
- **The level matters.** At 80% the car collides in one scene (in the junction, with the car it should have
  followed) and follows at 0.5 to 0.8 s in three others; the environment's following bound held it in 51 steps and
  pulled it under the floor anyway (lowest 14 mph). With that bound lifted it follows as close as 0.3 s.
- **The floor is not a hard line.** Four of the 16 live scenes still dip under 60% (to 57%), because the
  environment releases a brake at 4 m/s^3 and the car is still braking as it reaches the floor.
- **Lifting the guard changed nothing at 60% with the live traffic** (the two runs are step for step the same):
  the following bound never held the car there.

Read: a floor near 60% is a cheap net under the worst behaviour, not the fix. The level should come from a
person's drives (the fit's `lowest_speed_share`), which do not exist yet.

## What is not done

- No person has driven. The page was checked by driving it with scripted key presses in the app's browser pane.
- No drive was used for anything. Nothing is trained, and no driver was changed.
- The fast lane, the 0.25 and 0.75 offsets and the full grid have not been run with any driver.
- SUMO's cars keep their lane in these scenes. In the live scene they may change lanes, so a scene here is a
  controlled test, not a copy of the live scene.
- Outputs are under `outputs/merge-drive/` (not in Git): `policy-01` (v09-ramp), `policy-v12-01`, `policy-bench-01`,
  `policy-main-01`, each with `drives.jsonl` and `fit.json`.
