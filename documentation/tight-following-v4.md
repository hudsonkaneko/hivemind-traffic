# Tight following (v4 candidate), December 13, 2026

**Arm: `av-tight-chain`** = `UniformAV + traffic.sumo_follow:TightFollow + traffic.sumo_reroute:RerouteSolo +
traffic.sumo_chain:ChainFormEase`. Hivemind cars follow a hivemind car at a 0.4 s time-gap setting on SUMO's own
driver, share road speeds and reroute (as in v3), and form lines: the head of a line eases to 92% of its speed until
the hivemind car behind has caught up (nobody drives over the limit). No custom speed control: SUMO's own safety
checks stay on for every car.

## Result at 2,000 cars (frozen map net-04, 80% share, 3 seeds, 40 min measured from minute 20, whole fleet)

| Arm | Collisions | Vehicle-km vs av-off | vs v3 av-hive | L/100 km | Hard brakes >3 m/s² per 1k | Missed splits | Median gap at speed |
|---|---|---|---|---|---|---|---|
| av-off (plain AVs) | 0 | | | 11.52 | 0.05 | 48 | 1.84 s (40 m) |
| av-hive (v3) | 0 | +31.4% | | 10.20 | 0.29 | 57 | 1.44 s (36 m) |
| av-gap-app (no-link control of v3) | 0 | +22.8% | | 10.88 | 0.50 | 42 | |
| av-tight (tight setting, no lines) | 0 | +47.0% | +11.8% | 9.91 | 2.32 | 53 | 1.14 s (30 m) |
| **av-tight-chain** | **0** | **+47.0%** | **+11.9% (+12.2, +10.0, +13.3)** | 9.99 | 1.81 | 40 | **0.56 s (15.5 m)** |
| av-tight-app (no-link control of the tight gap) | 0 | +36.7% | +4.0% | 10.62 | 5.05 | 48 | |

Gaps: hivemind car behind hivemind car on the same lane, follower at 20 m/s or more, within 45 m, seed 1, car length
taken as 5 m, positions sampled every 5 s. 62% of such pairs are under 0.6 s in av-tight-chain (1% in v3).

What it costs: hard braking is 6 times v3's (1.81 against 0.29 per 1,000 car-steps) and the fleet stands 27% of the
time against 26% (v3) and 16% (av-off). Lines forming add closeness and fewer missed splits, not distance (47.0%
with and without).

## Not shipped: the link controller (`traffic/sumo_link.py`, arms `av-link`, `av-link-chain`)

A follower that takes its leader's acceleration over the link and corrects the gap. On a straight road it holds
0.49 s with no amplification of braking, and in traffic it halves the hard braking of the tight setting. It is OFF
because it is not collision-free: three versions, each with low-speed rear-end collisions at 1,400 to 2,000 cars
(1 in 9 cells, 7 in 12, 2 in 6). Cause: a car under the controller has SUMO's safe-speed check off; SUMO approves a
lane change assuming its own model drives the car afterwards, and a change that begins while the car is SUMO's can
complete after the controller has taken it back (about 1.4 s later), landing it 0.3 to 2 m behind a slow car.
Blocking lane changes of linked cars (commit 1957745) did not stop that and jammed the lines-forming variant
(-23% distance). A correct version needs the controller to stay off for about 2 s after any lane wish and to keep
SUMO's safe-speed check on as a floor. Not done.

Other negative results on this branch: opening a line for a member or a human that wants in (`sumo_room.py`), and
catching up by driving 8% over the limit (`ChainForm`), both worse than not doing it.

PC outputs: `highwaysim-worktrees\tight-link-v4\outputs\sumo-sweep\{v4-dense, v4-dense-fix, v4-dense-fix-1400,
v4-dense-fix2}`; references in `sumo-base-final\outputs\sumo-sweep\dense-v1`.

## v5 candidate (December 13): the link as earlier braking only, and room for human mergers

`traffic/sumo_link.py:LinkBrake` is the layer between the link and SUMO's driver: SUMO's model and all its checks
stay in charge of every car; the link can only send a car a lower speed, the step its hivemind leader brakes (plus a
closing term), above 5 m/s and within 1.5 s of gap. There is no hand-over. `traffic/sumo_room.py:MergeRoom` opens a
hivemind follower's gap for a blocked human car beside it. Arms `av-tight-brake`, `av-tight-room`,
`av-tight-brake-room` (all = av-tight-chain + the layer).

PC, 2,000 cars, 80%, 3 seeds, commit ca141e6, folder `v4-brake`: **0 collisions, 0 teleports in 9 cells.**
Against av-tight-chain (v4), per-seed in brackets:

| Arm | Vehicle-km | Hard brakes >3 m/s² per 1k | >4.5 m/s² per 1k | Human cars' km | Missed splits (all legs) |
|---|---|---|---|---|---|
| av-tight-chain (v4) | 27,520 | 1.81 | 0.040 | 5,221 | 477 |
| av-tight-brake | +3.8% (+0.3, +8.0, +3.4) | 0.78, -57% (-55, -56, -60) | 0.052 | +2.7% | 477 |
| av-tight-room | -0.3% (-8.3, +6.6, +1.3) | 1.89, +4% | 0.050 | +0.3% | 471 |
| av-tight-brake-room | +3.6% (-1.0, +6.3, +5.7) | 0.69, -62% (-60, -67, -59) | 0.050 | +4.4% (+2.5, +5.1, +5.7) | 429, -10% |

Following gaps are unchanged (median 0.57 s at speed), so the braking gain is not from following further back.
Against the no-link control at the tight gap (av-tight-app): distance +11%, hard brakes -86%. Against v3 (av-hive):
distance +16%, fuel -4.5%, hard brakes still 2.4 times v3's; human cars brake hard 17% less often than under v3.
Not improved: the rare hardest brakes (>4.5 m/s²); human cars' missed splits (156 against about 117 under v3: tight
lines are harder to merge into, and merge room alone does not fix it: 64% of asks have no hivemind car behind).

## Tested on top of v5 and left out (December 13, PC, 2,000 cars, 3 seeds each; 0 teleports everywhere)

Human cars miss 5.5 splits per 100 legs under v3 (5.4 with no hivemind), 7.2 under v4 and 6.7 under v5. 92 of the 93
extra missed legs (v5 against v3) are at two short edges with a standing queue: the end of w969805084 (junction n92,
131 m; toward w27767429 the miss rate goes from 7% to 15%) and the end of w519326495. Elsewhere the rates are flat or
lower than with no hivemind. A miss is a car standing at the end of a lane that does not lead to its route.

| Layer (arm) | Human misses per 100 legs | Vehicle-km vs v5 | Hard brakes vs v5 | Collisions |
|---|---|---|---|---|
| v5 (`av-tight-brake-room`) | 6.73 | | | 0 in 9 cells |
| Line cap 4 / 6 / 8 (`av-v5-cap*`, `sumo_room:LineCap*`) | 7.39 / 7.48 / 6.94 | -7.3% / -2.9% / -1.9% | -13% / -3% / -3% | 0 in 9 |
| Whole-line brake broadcast (`av-v5-cast`, `sumo_link:LinkBroadcast`) | 7.52 | -3.4% | +3% | 0 in 3 |
| Broadcast + cap 6 (`av-v5-cast-cap6`) | 6.97 | -1.2% | -10% | 1 side collision inside junction n92 |
| Room in standing queues, human askers (`av-v5-queue`) | 7.28 | -2.2% | +49% | 0 in 3 |
| Room in standing queues, every asker (`av-v5-queue-all`) | 6.52 | -4.4% | +138% | 0 in 3 |

None is better than v5 on human misses beyond the seed-to-seed spread, and each costs distance or braking. Lines
longer than 6 are rare (5 of 153 lines at one sampled moment), which is why the cap does nothing.

**Known simulator property.** The sweeps run with `--lanechange.duration 3.0`: a lane change takes effect about
1.4 s after it starts and is not checked again. So a change begun just before a junction completes inside it
although the junction's connections forbid changes (about 500 of 38,000 changes per dense cell), and one side
collision of that kind occurred in about 75 dense cells (none in the v3 or v4 gate runs). It is also what broke the
link controller. A fix (no lane-change starts on the last 40 m before the 10 junctions, or instant lane changes)
changes the driving of every arm and needs the release gates re-run.
