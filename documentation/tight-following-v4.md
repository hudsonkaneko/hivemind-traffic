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
