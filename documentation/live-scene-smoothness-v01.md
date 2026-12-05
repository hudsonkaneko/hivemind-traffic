# Live LA scene: stopped cars, floating cars, errors, overrides (v01)

The user, December 4, 2026, after watching the live window: "why is one of the cars just stopped in the middle of the
road with no cars near it", "why the fuck are some of the cars just flying above the road", then the goal: "should be
using physics in the simulation. /goal work until no car is randomely stopping in the road and everything is moving
smoothly along with no errors and less than 1% safety overrides. log every polcy vehicles speed, acceleration, jerk,
and any relevant stats for analysis to be used in this run."

Everything here is SUMO (kinematic) unless it says physics. Seed 1, total 2,000 cars, 24 of ours, the scene the
user's window ran (`experiments/live_traffic_server.py --scene la`). Nothing here is a benchmark result.

## Status against the goal

| Part of the goal | Status |
|---|---|
| No car stopping on an empty road: background traffic | **Met for long stops**: stopped car-seconds in the first 300 s 2,259 → 270, stops of 30 s or more 10 → 0. Short waits in merge queues remain. |
| No car stopping: the policy's ramp (Adams) | **Mostly met** with driver v09-ramp (`documentation/ramp-driver-v01.md`): physics run goal-ramp-13 (300 s, 24 PhysX cars) has 0 stall decisions and 0.4 s in all of a car of ours stopped with a free road ahead (giving way on the junction). Cars still slow, and sometimes stop briefly, in queues on the ramp behind another car. |
| No errors | SUMO's six start-up errors are gone; floating cars 0; goal-ramp-13 ran 300 s with no error and no collision. Left: SUMO's own main-road cars brake at 9 m/s² behind a late merge of ours, 3 times in goal-ramp-13 (0-4 per SUMO-only run); "moved by TraCI" warnings where the corridor network has a 1.70 m height step at the end of `sb1` (benign, the pinned network). |
| Under 1% safety overrides | **Met.** Physics, goal-ramp-13: 231 of 71,744 decisions (0.32%), every one a realization flag (no guard intervention); goal-ramp-15, with the conflict point moved to 34 m after the visual check: 458 of 71,759 (0.64%). SUMO: 2 overrides in 148,048 car-steps (0.001%). |
| Visual check | Frames of run 13 (rerun, identical counts): SUMO cars passed ramp cars of ours holding near the conflict point with 0.01-0.41 m side clearance (looks like driving through them); fixed by moving the conflict point to 34 m (least 0.94 m in 7 SUMO runs). Background boxes were drawn on the median barrier in stills (wrong level; fixed in the stills). Model streaks and gore barrier pieces are in the original model. `documentation/ramp-driver-v01.md`. |
| Log every policy car | Done: `policy-cars.jsonl.gz` and `policy-cars-summary.json` in each corridor scene folder (each row says `physx` or `sumo`); the physics runs also write `physics-cars.jsonl` (commanded and realized acceleration, jerk, pitch, roll, wheel contact, controller saturation, hold brake, force bias). |
| Physics | 24 PhysX cars run in the live scene (`--physics 24`), on the rounded road (`--road smooth`) at 0.31× real time. Only the Adams corridor is driven in physics. |

## What was wrong and what changed

1. **Cars drawn above or below the road.** SUMO holds a junction at one height, so on the 43 m Adams merge junction
   cars were drawn up to 1.5 m above and 1.9 m below the model's sloped road. The viewer's heights now come from the
   model's own lane graph under the middle of each car (`traffic/road_surface.py`; `on_model_road` in
   `traffic/la_live.py`). Over 620 s, 0 frames have a car more than 0.3 m off the road.
2. **Six cars never appeared.** SUMO refused six start places a scene ("junction too close", "too many lane changes
   required", "slow lane ahead"), printing six errors; the window showed 1,994 of 2,000. Start places are now ones
   SUMO accepts: at least 40 m before the lane's end, the first 300 m following the lane's own links, start speed
   within every lane on the way. All 2,000 start; no error.
3. **Background cars standing for minutes.** Where two of the model's ways join into one, the network made one side
   give way on every lane: at node n129 two 4-lane ways meet a 5-lane way, and cars of `w9000000014` stood up to
   400 s with an empty lane ahead. Such nodes are now zipper merges (cars take turns, 22 nodes;
   `traffic/la_loop_network.py`, network `la-net-02`).
4. **Background cars braking for kinks.** SUMO slowed cars by up to 18.8 m/s where two ways meet at a small angle
   (21° over 2 m), which the model's smooth road does not have. Turn-speed limits are off for this network.
5. **Background cars stopping at a lane's end.** Cars reached the last 70 m of `w9000000012` still needing a lane
   change. Background types now plan lane changes earlier (`lcStrategic` 4) and take a slightly shorter gap
   (`lcAssertive` 1.5).
6. **The car the user saw stopped on the ramp.** A SUMO car at the end of the Adams on-ramp (`mlk_on`) waited at the
   give-way line for the whole 620 s; two of our cars queued behind it. The corridor network (the benchmark's, pinned)
   joins the ramp to the right lane through a 43 m junction lane, and a car that stopped at the line needs a gap long
   enough to cross all of it from standstill; the right lane's 2–3 s gaps never are. SUMO's cars no longer use the
   live ramp (`SETTINGS['ramp_sumo']` in `traffic/live_loop.py`); the benchmark row the scene borrows
   (A1-adams-16of16) has only cars of ours on its ramp too.
7. **Driver memory across laps.** The live loop brings a car back to the road's start; the driver's per-car records
   (calls, refusals, holds) stayed from its last trip. They are cleared when a car rejoins (`forget`), and so is the
   environment's post-merge intervention count (a stale count crashed a physics run).

## The ramp: what is left

With only cars of ours on the ramp, v05 itself stops there (SUMO, 300 s runs, `outputs/live-loop/la-ramp-*`):

| Corridor | Ramp trips done | Stopped (min speed under 0.5 m/s) | Junction collisions |
|---|---|---|---|
| 51 cars (the scene's share), give-way merge | 18 | 7 | 4 |
| 51 cars, merge as a zipper (tried, removed) | 20 | 1 | 14 |
| 36 cars, give-way | 11 | 5 | 2 |
| 24 cars, give-way | 3 (8 standing at the end) | 1 | 0 |

The decision record shows why (`expert.jsonl`, `junction`): from a standstill the expert's gap test needs a gap long
enough for its whole run-up through the 43 m junction, and against a 23 m/s stream with 2–3 s gaps it finds none, so
it holds (`wait.phase: hold`); the hive-mind calls that should make one of our cars open a gap do not succeed here.
Where it does go, it and the SUMO car beside it can meet inside the junction (the collisions). The zipper version
stops far less but SUMO's cars and ours meet in the 43 m junction three times as often, so it was removed.

This is the driver behaviour the user described wanting changed ("when i merge on a highway i usually go up the ramp
pretty fast then when i see a car i can calculate if i need to speed up or slow down to get through the merge and i
never have to stop"): approach at speed, pick a gap early, adjust, never stop at the line. It is a driver change, so
it needs a new driver id and an uncharged code check before it goes in the live scene.

## Physics

**Update, December 4 (evening).** With the rounded road (`documentation/live-physics-smooth-road-v01.md`), the ramp
driver and the fixes in `documentation/ramp-driver-v01.md` ("Rules added for physics"), a 300 s run with 24 PhysX cars
(goal-ramp-13) has 0.32% of decisions flagged, 0 collisions and 0 stalls. The paragraph below is the first 60 s test.

The model has a gore at the Adams merge where thin slivers and the ramp's barrier end cross the road surface when
seen from the west; it is the same in the original model. Both decks overlap there, and the overlap had a 1.3 cm step
(fixed in the rounded copy only).

`traffic/live_physics.py`, `scripts/live_physics_server.py`, `scripts/live_physics_smoke.py` (new): each car of
ours can be a PhysX Americano on the LA decks, controller C3 at 120 Hz, its SUMO copy placed at the physics pose every
0.1 s. 60 s, 24 physics cars: no collision, no stall, no lost sync; 4.7% of decisions flagged (realized acceleration
off the command by more than 0.05 m/s², median miss 0.074), 219 of 668 flags at one spot near (−50, −300), the
known southbound slope break; wheels leave the deck for 0.1–0.3 s at about 26.5 m/s near (−41, −295). The same scene
with commands executed exactly has 0 flags. Smoothing that slope break is a change to the 3D model (the user's yes).
24 cars run at 0.30× real time (0.21 s per step in the physics server, half PhysX, half Python and USD writes).

`--physics N` on `experiments/live_traffic_server.py` and `scripts/live_isaac_viewer.py` turns it on; the viewer
and the physics server are two Isaac processes and have not been run together yet.

## The per-car log

`traffic/live_carlog.py`: one line per car of ours per 0.1 s: time, road, lane, position, x/y/z, speed,
acceleration, jerk, the driver's request, the command after the guard, the guard's limit, override and causes,
safety override (any cause other than the comfort rate limit), lane request / rejection / change, leader, gap,
leader speed, headway, time to collision, stopped, stopped on a free road (no car within 50 m ahead in its lane), and
whether SUMO or PhysX moved it. The summary keeps counts, shares, causes and percentiles; the scene's health line
carries the override and safety-override share of ours.

## Files

New: `traffic/road_surface.py`, `traffic/live_carlog.py`, `tests/test_live_carlog_surface.py`,
`traffic/live_physics.py`, `scripts/live_physics_server.py`, `scripts/live_physics_smoke.py`. Changed:
`traffic/la_live.py`, `traffic/la_loop_network.py`, `traffic/live_loop.py`, `experiments/live_traffic_server.py`,
`scripts/live_isaac_viewer.py`. Research for the next steps: `documentation/av-stack-research-v01.md`. Sensor model
v02: `documentation/sensor-model-v02.md`.
