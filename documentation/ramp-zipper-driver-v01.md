# Ramp driver v14-ramp: planning for SUMO's zipper merge (v01)

December 7, 2026. Branch `2026-12-03-isaac-live-test`. Everything here is a SUMO run (kinematic, not physics) on the
LA model's Adams on-ramp: the merge drive's staged scenes and the live scene with 2,000 cars. No benchmark row was
run, no gate, grade or environment rule changed, nothing was trained, and no person has driven. The physics scene is
unchanged.

## What the user asked

> ok i'm down to work on that give me instructions. but also question what if we just don't allow them to go under
> a certain speed on the merge

> ok so like if it collides, then cant we just have it learn to slow down very little like 5 mph max? actually
> research any papers that study merging and how humans end up doing it so smoothly

> keep amking changes until you get reasonable improvement in both visual and statistics

The first two were answered in `documentation/merge-drive-v01.md` (the speed floor what-if) and
`documentation/merge-literature-v01.md`. This note is the third: changes to the ramp driver, measured after each one,
until the merges were better in the numbers and on screen.

## A correction first: the live scene's ramp planner was off

Since the zipper merge node went into the live scene (3ab376c, December 6) the ramp driver's merge plan never ran
there. The lane graph reads a ramp's yield entry from a SUMO connection of state `m`; a zipper node compiles that
connection as `Z`, so the zipper copy of the corridor had no entry, the environment's merge context was off for the
ramp, and driver v09-ramp, whose plan starts from that context, drove the ramp on its side-by-side rule alone. A ramp
car then had no plan at any decision and braked at 4.5 m/s² at the merge point.

So every "live" number measured between 3ab376c and this note was measured in that state: the December 6 recording
"after the merge fix", the merge drive's first results for the live background, and the speed floor what-if
(`documentation/merge-drive-v01.md`). They describe the scene as it ran, not the driver as it was designed.

The fix is `traffic/la_live.declare_ramp_entries`: the zipper copy's lane graph is given the yield entries of the
corridor as cut (only the node's type differs between the two networks; the lanes are checked to be the same), each
marked `zipper`. `traffic/live_loop.LiveLoop` calls it when the scene uses the zipper copy, and
`traffic/merge_drive.DriveSession` does the same for the `live` background.

With the entries back, v09-ramp was worse, not better: its plan wants a whole gap (about 2.5 s) and the live
scene's SUMO drivers follow at 1.0 to 1.3 s, so in 12 of 16 staged scenes the ramp car slowed to 3 mph and let three
to eight cars by. That is why a new driver was needed, and why "before" below means the scene as it actually ran
(v09-ramp, planner off).

## What changed

Driver `rule:hivemind-v14-ramp` (`traffic/ramp_driver.RampMergeV14`, settings `RAMP_V14`) is v12-ramp with planning
for SUMO's zipper rule. All of it is off for drivers v09-ramp to v13-ramp, whose results are unchanged (checked: the
16 starter scenes give the same totals for v09-ramp and v12-ramp before and after the change).

| Change | Setting | Why |
|---|---|---|
| A place by position, not by a whole gap | `zip_rear_s`, `zip_front_s`, `zip_zone_m`, `zip_order_m` | At a zipper node a main-road car follows a ramp car that is nearer the junction than it is, from about 100 m out. So the plan takes the place it has when the main-road car comes within that zone: 3 m or more ahead of it to merge ahead, 3 m or more behind to merge behind |
| A place once taken is kept | `zip_keep_m` | One slow-lane scene crawled at 4.5 mph because the plan gave its place up when the car behind drew within 3 m, although SUMO already had that car following |
| Arrive little faster than the car ahead | `over_front_m_s` (2 m/s) | v12-ramp planned to reach 46 mph beside a 28 mph lane, was held at 30 mph by the environment's following bound, and braked at 3.6 m/s² for the next gap |
| Run up to the ramp's speed early | `run_up_m_s2` | The smooth profile reached the ramp's 45 mph only at the line; beside a 56 mph lane the car behind, closing at 15 mph, braked at 4.3 m/s² |
| Count the braking asked of the car behind | `zip_brake_weight` (`rear_brake`) | The cost of a plan includes what an IDM driver would brake at behind it |
| Ask less of our own main-road cars | `give_max_s` 2.0 (v12: 3.0) | In the live scene a main-road car of ours asked for up to 3 s held the right lane at 21 to 23 mph for one ramp car after another |

(Later on December 7 the live SUMO scene moved on to `rule:hivemind-v15-ramp`:
`documentation/ramp-commit-driver-v01.md`.)
The live SUMO scene now uses it (`traffic/live_loop.ZIPPER_DRIVER`, chosen when the merge node is a zipper); the
physics scene keeps its priority node and v09-ramp (`live_loop.DRIVER`). The merge drive's `live` background uses the
same driver as the live scene (`traffic/merge_drive.live_driver`).

Other files: `experiments/hivemind_pool.py` registers the driver; `traffic/merge_drive.py` caps a fast lane's start
speed at what its slowest SUMO driver may do (SUMO had refused the fast scenes' first car, so those 16 scenes had
never run); `experiments/merge_drive.py` takes `--no-ramp-entries` to reproduce the scene as it ran;
`experiments/live_merge_check.py` runs the live scene without a viewer and draws the chart below.

## Staged merges: 48 scenes, the driver alone

Three lane speeds (about 33, 45 and 56 mph), four time gaps (1.0, 1.4, 2.0 and 3.0 s), four timings; live background,
seed 1; one car of ours on the ramp, SUMO drivers in the lane.

    python experiments/merge_drive.py --out outputs/merge-drive/<name> --auto grid [--driver rule:hivemind-v09-ramp --no-ramp-entries]

| | Before (v09-ramp, planner off) | After (v14-ramp) |
|---|---|---|
| Merged / collisions | 48 / 0 | 48 / 0 |
| Lowest speed in any scene | 7.0 mph | 20.0 mph |
| Scenes where our car braked hard (3 m/s² or more) | 26 | 5 |
| Hard-braking steps by our car | 323 | 12 |
| Scenes where the car behind braked at 3 m/s² or more | 11 | 13 |
| Hard-braking steps by other cars | 150 | 200 |
| Time lost against a free merge, median / most | 0.2 s / 2.5 s | 1.1 s / 3.5 s |
| Scenes under 60% of the lane's speed | 16 | 17 |
| Environment's "merge quality" flag | 6 of 48 | 3 of 48 |

By lane speed (before → after): slow lane, our hard-braking steps 168 → 6 and lowest speed 7 → 20 mph; medium
lane, 109 → 0 and 16 → 26 mph; fast lane, 46 → 6 and 24 → 32 mph.

What got worse, plainly: the car behind brakes a little more often (13 scenes against 11, other cars' hard steps
200 against 150), a merge takes about a second longer, and the environment's quality flag passes in 3 scenes
instead of 6. In 16 of the 17 scenes "under 60%" the cause is the fast lane's scenes starting the ramp car at 34 mph
beside a 56 mph lane, not a slow-down.

## The live scene: 2,000 cars, 24 ours, eight seeds of 180 s

**Correcting note, December 7 (later):** the eight seeds below are the seeds v14-ramp's settings were chosen on,
so its "after" numbers overstate it. On 16 seeds it had not seen, 23 of 182 ramp passes fall under 11 mph (12.6%,
against 3 of 78 here) and our hard-braking steps are 120. What was found there is a jam in the lane the ramp
joins, started by a main-road car of ours giving way; driver v15-ramp, now the live scene's, follows from it:
`documentation/ramp-commit-driver-v01.md`.

    python experiments/live_merge_check.py run --name <before|after>-s<seed> --seed <seed> [--before]

Totals over seeds 1 to 8, the first 30 s of each left out:

| | Before | After |
|---|---|---|
| Collisions | 0 | 0 |
| Hard-braking steps by our cars (4.5 m/s² or more) | 185 | 51 |
| Steps at 3 m/s² or more by our cars | 1,252 | 550 |
| Hard-braking steps by SUMO cars on the corridor | 760 | 582 |
| Steps at 3 m/s² or more by SUMO cars | 1,517 | 1,108 |
| Ramp passes | 87 | 78 |
| Ramp passes that drop under 11 mph | 3 | 3 |
| Ramp passes that drop under 20 mph | 19 | 17 |
| Right lane before the merge, median speed per seed (mph) | 30.7, 40.4, 47.5, 43.7, 48.6, 46.4, 38.8, 26.7 | 37.5, 26.8, 48.7, 41.7, 48.6, 48.7, 27.2, 21.2 |
| Ramp's last 70 m, median speed per seed (mph) | 26.5, 26.8, 39.9, 40.0, 43.8, 36.9, 31.0, 26.7 | 32.9, 18.8, 43.0, 33.6, 44.8, 43.4, 21.9, 24.6 |

Read plainly: braking is much better (our hard-braking steps down by 72%, SUMO's by 23%), crawling is not (3 slow
passes either way), and nine fewer cars got through the ramp. Seeds 1, 3, 5 and 6 are as fast or faster at the
merge; seeds 2, 7 and 8 are slower. Outcomes differ a great deal from seed to seed, so only the totals are a result.

Within the ramp's last 70 m and the junction (the chart), our ramp cars brake hard on 40 steps before and 1 after.

## What a viewer sees

`outputs/live-loop/merge-check-2026-12-07/recording/` (not tracked):

- `ramp-passes-before-after.png`: every ramp pass over the eight seeds, speed against place, before beside after.
- `live-merge-before-after-seed1.mp4`: the live app's merge view, seed 1, before on top and after below, lined up
  on the scene's clock and played at real-time speed (two minutes, the scene's seconds 16 to 138). Both are SUMO
  traffic drawn on the LA model, not physics.

I watched it frame by frame. For the first 80 seconds the two look alike. From about 1:25 to 1:55 the old driver's
ramp cars bunch on the ramp (in the records: 9 to 18 mph, braking at up to 4.3 m/s²) while the new driver's keep
moving at 24 to 33 mph. The braking difference itself cannot be seen from that camera; the chart shows it.

## What was tried and not kept

- A larger weight on asking a car to give (2, 4) and changes to the weight on a slow arrival: no gain in total.
- A cost for planning inside the environment's following bound behind the slot's front car: less hard braking, but
  ramp cars slowed (seed 1 of the live scene: 7 of 13 ramp passes under 11 mph) and the grid got worse. Removed.
- Asking nothing, or at most 1 s, of our own main-road cars, and a higher weight on asking: each trades ramp speed
  against right-lane speed and flips from seed to seed (three seeds each).

## What is not solved

- **The car behind still brakes in fast and tight scenes.** The ramp's limit is 45 mph beside a 56 mph lane, the
  environment keeps our car 1.5 s behind the car ahead (so in a dense lane it runs at about 39 mph), and SUMO's
  main-road cars react to a zipper only about 100 m before it. The first two are environment rules; changing them
  is the user's decision.
- **Six of our own hard-braking steps remain** in one staged scene, from the environment's guard at the moment the
  car ahead changes from "projected" to "own leader".
- **Jams at some seeds of the live scene** (2, 7, 8): a ramp plan 0.8 s behind its front car is slowed by the
  following bound, and a main-road car of ours then gives way at low speed to several ramp cars in turn.
- **Not tested:** the other three LA corridors, the benchmark's competency rows, physics, and any person's drive.
  v14-ramp is a development driver for the live SUMO scene and nothing else.
