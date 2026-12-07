"""The live scene's SUMO drivers (`LIVE_PROFILES`).

The benchmark's three profiles (same names and speed factors), following closer and pulling away faster. The user,
December 6, 2026: "way too muhc slowdown on the merge, the sumo cars should be able to merge closer and faster ...
they should never slow down that much".

With the benchmark's profiles (time gap 1.5-2.0 s, acceleration 1.6-2.2 m/s^2) the right lane before the Adams merge
stood in a queue for the whole run: cars left the queue about one every 3 s, the rate they arrived at, so one hard
brake at the merge never cleared (six 180 s SUMO runs: right lane 2-6 m/s over its last 160 m). With these profiles
and the zipper merge node (traffic/la_live.merge_network) it ran at 14-22 m/s in seven runs, no collision
(documentation/live-merge-speed-v01.md).

Live scene only: the benchmark and the physics scene keep traffic/highway_v05_demand.PROFILES.
"""
LIVE_PROFILES = {
    'native_cautious': dict(tau=1.3, accel=2.2, decel=4.5, speedFactor=.94),
    'native_balanced': dict(tau=1.1, accel=2.6, decel=4.5, speedFactor=.97),
    'native_attentive': dict(tau=1.0, accel=3.0, decel=4.5, speedFactor=1.0),
}
