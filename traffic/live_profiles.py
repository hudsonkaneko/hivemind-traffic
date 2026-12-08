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

# The merge scene's SUMO drivers (traffic/live_loop.LiveLoop): the live profiles, without SUMO's lane changes for
# speed (`lcSpeedGain` 0; SUMO's default is 1). Step 11 of documentation/merge-slowdowns-v01.md, December 8, 2026.
#
# With the default, a SUMO car that wants the next lane for speed and finds it taken brakes at its full 4.5 m/s^2,
# a step at a time, to drop behind the car beside it. On the Adams corridor at 1,500 cars with none of our cars and
# an empty ramp that was 83 passes losing 3 mph or more in 16 runs, for 13 lane changes made; with 0 it is 1 pass and
# no lane change (0.5 and 0.2 leave 72 and 56; lcCooperative, lcCooperativeSpeed, lcKeepRight and lcSpeedGainUrgency
# change nothing). With our cars, unused seeds 489 to 552: passes that lost 5 mph or more 34 to 1 of about 2,300,
# hard braking by any car 25 passes to 0, the environment's limit braking of our cars 18 to 0, 14% fewer ramp
# entries (the joined lane keeps the cars that used to move left). SUMO's cars still change lane where their route
# needs it. The whole-model background (traffic/la_live.vehicle_types_file) and the staged merge drive keep
# LIVE_PROFILES: not tested there.
LIVE_MERGE_PROFILES = {name: dict(profile, lcSpeedGain=0) for name, profile in LIVE_PROFILES.items()}
