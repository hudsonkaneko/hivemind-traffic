# Live physics: a rounded road for the Adams corridor (v01, 2026-12-04)

**Result:** with 24 PhysX cars on the rounded road, the share of decisions flagged falls from **2.83% to 0.68%**
(406 to 97 of 14,334). The run used the same seed and traffic as the run before. No car collided or stalled, and no
wheel left the road. The original model `highway_usd/la_10_110/` is unchanged. The rounded road is a new copy, and
the physics server uses it only when asked (`--road smooth`). SUMO still plans with the original heights.

## What a flag is, and the starting point

A flag is `native_realization_changed`. It means the PhysX car's acceleration over one 0.1 s decision missed the
driver's command by more than 0.05 m/s². The task said "4.7%". That figure came from run la-24c at 13:50, made with
code from before the last commit. The committed code gives **2.83%**. It gave that exact figure twice
(smooth-before-01 and -02), because the run is deterministic. All comparisons below are against 2.83%.

## Method (`traffic/smooth_road.py`, `scripts/build_la_smooth_road.py`)

1. **Profile.** One height profile runs along the mainline middle lane, from way 148252682 through 113403566. The
   station s is 0 at J, the first vertex of the merge way 113403573. A slope break is a vertex where the grade
   changes by 1% or more. Eight breaks lie inside the window s = −460 to 425 m. The largest are −4.9% at −396 and
   −306, +4.5% at J, −7.0% at +13.7, −5.0% at +18.3 and −5.0% at +330.7.
2. **Rounding.** A linear program (HiGHS via scipy, run from Isaac's python) sets nodes at most 1 m apart and
   minimises the total height change, Σ|dz|. It has these constraints:
   - Where a node triple holds a break, the curvature may be at most 1/(K·100) per metre, with K = 16 m per 1%.
     Every other node keeps at most its own curvature, so no bend gets sharper.
   - The grade may not exceed 7.54%, the model's steepest.
   - The window ends stay fixed.
   - Clearance (step 4).
3. **Applying it.** The rounded profile is read **only at the existing vertices**: points move, and none are
   added. Every lane of a way gets the same dz at a vertex. The ramp (526743920, 123561870) gets the dz of the same
   s.
4. **Clearance.** The rule is 6.4 m to every other freeway deck or street deck above or below, or the model's own
   separation where it is already smaller. The check samples lane centres 0–2 and the ramp centre. It also samples
   outward from lanes 0 and 2 and from both ramp edges every 1 m, up to 8 m, while the point is still on the deck.
   Where another surface lies within 0.5 m vertically (side by side), the nodes are held at dz = 0 so that no step
   appears. The held surfaces:
   - deck **Adams_Boulevard_148356734** beside the ramp, s ≈ −151 to −58
   - **motorway_link_113403563**, s ≈ −206 to −164

   Worst margin: −0.1 mm at s = 340.4 (6.537 m in the model, 6.400 m rounded).
5. **The USD build.** `la_10_110_smooth.usda` sublayers `road_overrides.usda` over the original
   `../la_10_110/la_10_110_flat.usdc`. The over specs set `points` and `extent` on the corridor's Deck, Structure,
   Barrier, PaintWhite, PaintYellow and LightPoles meshes. Piers move only for points within 3 m of the deck.
   A deck check samples each lane centre every 0.25 m against the composed deck: every sample hits the deck, and
   the largest difference is 2.4 mm.

**First build error, found and fixed.** The first K16 build checked clearance at lane centres only. It raised the
ramp by up to about 1.3 m beside Adams_Boulevard_148356734 and made a step between the two decks. The deck-edge
sampling in step 4 was added because of it. Its run (0.80%) is invalid and is not used below.

### What moved (K = 16)

| way | vertices moved | largest raise | largest lowering |
|---|---|---|---|
| 113403566 (downstream of the hump) | 73 of 83 | **3.55 m** (s ≈ 120) | −0.37 m |
| 113403573 (merge way, J) | 9 of 9 | 1.13 m | −0.08 m |
| 113403574 | 24 of 25 | 0.83 m | −0.03 m |
| 113403570 | 14 of 52 | 0.55 m | 0 |
| 123561870 (ramp) | 12 of 32 | 0.55 m | 0 |
| 229633966 | 10 of 10 | 0.19 m | +0.01 m |
| 148252691 | 7 of 87 | 0.11 m | 0 |

- The largest step falls from 7.0% to 1.2% on the mainline; the ramp's is 0.70%, against 0.64% in the model.
- The steepest grade stays at 7.54%.
- s = −240 to −60 is held at 0 (side-by-side decks).
- The full record (inputs sha256, rule, moved runs, per-mesh counts, clearance list, node profile, output sha256)
  is in `highway_usd/la_10_110_smooth/build-manifest.json`.

### The merge overlap (second build, December 4 evening)

Before J the ramp's deck (way 123561870) lies over the main road's deck (way 113403570). In the model the two
surfaces differ there by up to 1.3 cm (the ramp lower), in the first rounded build by up to 1.45 cm. A PhysX car held
short of the conflict point and then crawling along the main deck's edge pressed a tyre against that lip and could
not move on (goal-ramp-12; `documentation/ramp-driver-v01.md`). The build now moves the ramp's points into the main
deck's plane over the overlap (`merge_overlap_dz`; weight 1 from 30 m before J, 0 from 40 m; the ramp's other meshes
take the nearest deck point's change, the ramp lane's heights the same rule): 47 of 192 ramp deck points move,
−0.13 to +4.8 cm (the most at the ramp's outer edge, whose cross-section is not square to the main road's). Largest
step between the two surfaces over the overlap, sampled every 0.25 m: model 1.27 cm, first build 1.45 cm, now
0.42 cm (at the taper's end). Lane graph against deck: within 2.9 mm. `--no-merge-overlap` builds the first version.

## Before and after (60 s, seed 1, 2,000 cars, 24 ours, all 24 PhysX; every other car SUMO)

| run | flags | share | wheel-off decisions | collisions | stalls | drive-limit decisions | largest accel miss | real-time factor |
|---|---|---|---|---|---|---|---|---|
| before (model road), smooth-before-01 | 406 | 2.83% | 0 | 0 | 0 | 10 | 0.374 m/s² | 0.321 |
| **after (`--road smooth`, K16), smooth-final-01** | **97** | **0.68%** | 0 | 0 | 0 | 41 | 0.085 m/s² | 0.286 |

The after run has one more override than flags: a v05 `comfort_rate_limit` from the driver, not from physics.
smooth-before-02 gave the same 406 flags. smooth-k16e-01, an earlier copy of this exact build in another folder,
gave the same 97 flags. The real-time factor varied from 0.286 to 0.332 between runs while another session used
SUMO on the machine.

### Where the flags sit (s from J; the ramp is s < −80)

| run | spawn start | A −440..−360 | B −360..−250 | C −250..−80 | J −80..0 | hump 0..80 | D 80..300 | E 300..350 | F 350..430 | ramp | total |
|---|---|---|---|---|---|---|---|---|---|---|---|
| before | 26 | 39 | 94 | 2 | 25 | 157 | 0 | 35 | 24 | 4 | 406 |
| **after, K16** | 26 | 12 | 13 | 1 | 0 | 7 | 7 | 0 | 27 | 4 | **97** |

### Variants tried (all with the deck-edge check, same seed)

| K (m per 1%) | flags | share | largest raise |
|---|---|---|---|
| 8 | 155 | 1.08% | 0.82 m |
| 12 | 122 | 0.85% | 2.17 m |
| **16 (chosen)** | **97** | **0.68%** | **3.55 m** |

Variants run before the deck-edge check was added are not valid geometry, but they show the same trend:

| variant | share |
|---|---|
| K4 | 1.55% |
| K8 | 1.14% |
| K8 with a 2% grade cap | 1.21% |
| K12, with a K6 region near J | 1.03% |

K = 12 also meets the target with 1.4 m less raise. Choose it if the raise matters more than the extra 0.17
percentage points (`--k 12`).

## What remains (97 flags) and why

- **About 30 spawn transients.** The first decisions after a car is (re)placed at the corridor start (s ≈ −445)
  and on the ramp start. The command is about −0.3 m/s², and the miss is about 0.06 m/s². This happens on every
  road, model or rounded.
- **About 27 in F (s = 350–430).** These are high commands (1.2–1.6 m/s²) at about 24 m/s with a small shortfall.
  They are not at the drive limit and there is no slope break there. The count is the same on every road, so it
  is not the road (about 25 in every run).
- **14 in the hump and D, all at the drive limit (700 N·m per wheel).** The rounding makes the uphill approach to
  the hump longer and steeper locally. SUMO's driver plans its acceleration with the original, less steep heights,
  so the command plus the grade can exceed what the drive can deliver (about 1.7–1.9 m/s²). For example, agent_0's
  7 flags at s = 17.7–24.3 (33 s in the run) are at the drive limit. This is also why drive-limit decisions rise
  from 10 to 41, and 34 of those 41 are not flagged.
- **About 25 in A and B.** These are small kinks left at vertices, where the rounded profile is read only every
  5 m.

Without the spawn and F flags (about 57, or 0.4%), the road-caused share is about 0.28%.

## Grade mismatch with SUMO (not changed, by rule)

The SUMO corridor network, its pinned files and the environment's RoadGrade still use the original lane graph.
`traffic/la_live.py` builds `RoadSurface()` with the default model and was not edited. On the rounded road, SUMO
therefore plans for grades that differ from the ones PhysX drives:

| place | dz |
|---|---|
| J | +0.55 m |
| downstream, s ≈ 120 | up to +3.55 m |

Those drive-limit flags come from this. The fix belongs to whoever owns la_live and the corridor network (pass the
rounded lane graph to `RoadSurface(path=...)`, or regrade the corridor). Neither is done here.

## The still (checked by eye)

smooth-final-stills: a 35 s run on the same seed, with stills at 32.5, 33.0 and 33.5 s of agent_0, a **PhysX** car
(Americano model). The car is 13.7–24.3 m past J at 9.9–11.5 m/s, where the model's +4.5% / −7.0% / −5.0% breaks
were. The log shows all four wheels on the ground at every decision there.

- `hump-chase.png`: the car on the bridge deck over the street opening. Deck, barrier and paint are continuous,
  with no visible step.
- `hump-side.png`: both visible wheels on the deck.
- `hump-chase-low.png`: the same crossing from behind and lower.

The box-shaped vehicles are **SUMO** cars drawn at SUMO poses. The other SUVs ahead use the policy-car model.
Which of them are PhysX was not checked car by car.

Files are in `outputs/live-physics/smooth-final-stills/corridor/physics/isaac/stills/`.

## Limits

- **Piers** move only where their points lie within 3 m of the deck, and the largest pier move is 2.09 m.
  Elsewhere, under the 3.55 m raise, the pier tops may now sit below the deck. This is visual only: piers are not
  in the ground set.
- `lanegraph.usda` curves and other display layers are not overridden.
- Raises of up to 3.55 m change the look of way 113403566. Each raise is inside the clearance rule.
- Until December 5 only the Adams corridor window was rounded. Since then the Pasadena, centre and NW-loop windows
  are rounded too, by the same method, one corridor after another in one build (`traffic/smooth_road.CORRIDORS`).
  Their results are in documentation/live-corridors-transfer-v01.md ("Rounded roads"). The Adams window is
  unchanged by that build.

## Commands

Build. Run with Isaac's python; the output is written into `highway_usd/la_10_110_smooth/`, never into the
original folder:

```
C:\isaacsim\python.bat scripts/build_la_smooth_road.py            # default --k 16, all four corridors
C:\isaacsim\python.bat scripts/build_la_smooth_road.py --k 12 --out outputs/live-physics-smooth/build-k12e
```

Runs (traffic venv, below-normal priority):

```
start /belownormal /b /wait .venv-traffic\Scripts\python.exe scripts/live_physics_smoke.py --out outputs/live-physics/smooth-before-01 --physics 24 --ours 24 --total 2000 --seconds 60 --road model
start /belownormal /b /wait .venv-traffic\Scripts\python.exe scripts/live_physics_smoke.py --out outputs/live-physics/smooth-final-01  --physics 24 --ours 24 --total 2000 --seconds 60 --road smooth
start /belownormal /b /wait .venv-traffic\Scripts\python.exe scripts/live_physics_smoke.py --out outputs/live-physics/smooth-final-stills --physics 24 --ours 24 --total 2000 --seconds 35 --road smooth --still 32.5:hump-chase:14:4:8:0 --still 33.0:hump-side:0:1.2:0:10 --still 33.5:hump-chase-low:10:1.5:6:0
```

To place the flags on the road:

```
.venv-traffic\Scripts\python.exe scripts/live_physics_flag_sites.py outputs/live-physics/smooth-final-01/corridor/physics-cars.jsonl
```

`--road` takes `model` (the default, unchanged behaviour), `smooth`, or a folder holding `la_10_110_smooth.usda`
and `corridors/<corridor>/corridor-manifest.json`.

Tests:

```
.venv-traffic\Scripts\python.exe -m pytest -q tests/test_smooth_road.py tests/test_live_carlog_surface.py
C:\isaacsim\python.bat -m pytest -q tests/test_smooth_road.py      # includes the scipy solve test
```
