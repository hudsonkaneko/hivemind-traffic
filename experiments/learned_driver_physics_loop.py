"""The learned driver (or its teacher) on the whole LA loop with PhysX moving some of the policy cars: the loop
scene "la-sandbox" (traffic/la_sandbox.py: 2,000 cars, 80 policy cars) with up to 24 of the policy cars driven as
PhysX vehicles. The ramp version of this test is experiments/learned_driver_physics.py; this file mirrors it.

    python experiments/learned_driver_physics_loop.py --seed 875 --name physics-loop/ideal-rule-s875 \
        --controller ideal --keep-going              # code check: SUMO only, no Isaac, NOT physics
    python experiments/learned_driver_physics_loop.py --seed 875 --name physics-loop/rule-s875 --keep-going \
        --choose-from outputs/learned-driver/rule-dev/loop-s875 --code-check outputs/learned-driver/physics-loop/...
    python experiments/learned_driver_physics_loop.py --seed 875 --name physics-loop/d10-s875 --keep-going \
        --choose-from outputs/learned-driver/rule-dev/loop-s875 --network outputs/learned-driver/nets/d10-wide.npz \
        --code-check outputs/learned-driver/physics-loop/...
    python experiments/learned_driver_physics_loop.py --seed 875 --name physics-loop/clip-d10-s875 --keep-going \
        --seconds 30 --warm-up 10 --network outputs/learned-driver/nets/d10-wide.npz \
        --choose-from outputs/learned-driver/rule-dev/loop-s875 outputs/learned-driver/dev-d10/loop-s875 \
        --still 5:first --still-seq 20:25:0.1:follow:agent_5       # a short PhysX run with pictures

Before a PhysX run. (1) A PhysX run longer than 30 s is refused unless `--code-check` names the code check of the
same run (same seed, cars, driver and settings, `--controller ideal`, at least as long, ended without a stop or a
failure), or `--without-code-check` waives it: every code check made while this file was built was 30 s or less,
and what a longer run meets on SUMO's side (a route planned again, a way met twice) should not first show under
Isaac. (2) Nothing of the loop's server has run under Isaac Sim yet: make the first PhysX run a few seconds long
and read `server_report` in its result.json (the level lookup in use, 341 surface lanes, no lookup off a car's
level, every spawn with a height hint and a road height within a metre of it) before a longer one. (3) A start
that never connects ends after `--start-timeout` (900 s) and its process tree is then ended at once. This process
runs below normal priority, as the ramp physics runs did, and a process it starts inherits that (checked on this
workstation with a child Python process, also through cmd /c as python.bat starts Kit; not read from Isaac itself).

What is PhysX and what is SUMO. With `--controller c3` the chosen policy cars (24 at most: the physics server's
limit) are PhysX vehicles on the 3D LA road, started by this run under Isaac Sim (one Isaac process at a time) with
the loop's own server (scripts/live_physics_loop_server.py: road heights on the car's own level). Every other car
is SUMO's, a kinematic simulation: the other policy cars (56 of 80) and all 1,920 SUMO cars. What decides stays 2D
for every car: each step a PhysX car's pose is mapped back to a lane and a position along it (its SUMO shadow), and
the environment's guard, the rule driver and the network read only that. With `--controller ideal` nothing is
physics: the same cars go through the same shadow path with their commands carried out exactly, each pose put
`--ideal-offset` (0.03 m) to the left of the path as a PhysX car sits a few cm off centre. That run is a CODE
CHECK and its result says so.

Which cars. `--physics N`: the first N policy cars by name. `--physics-cars agent_0,agent_3`: these. `--choose-from
RUN [RUN]`: N cars whose path in the saved SUMO loop runs of the same seed (the rule run, or the rule run and the
network's run) stays off every place of the offline road check (experiments/loop_physics_road_check.py: barriers
inside the body's width, a deck gap, a 13 cm step). A saved SUMO path is a guide: physics will not repeat it.

How this differs from the SUMO loop (experiments/learned_driver_run.py loop), for both drivers alike:
1. Guard stretches. SUMO drives a kinematic policy car from 150 m before a junction where paths cross and from
   100 m before one where two paths leave its lane (traffic/la_sandbox.SandboxEnv._guard). A PhysX car cannot be
   handed to SUMO, so there the policy drives it. Its entries are counted (`guard_stretches`) and every contact is
   listed with car, time, lane and whether it lay in such a stretch (`collisions`).
2. Occupancy. `--occupancy body` (default; the physics default since decision P-6): a PhysX car outside a lane
   change takes up the next lane only when its body crosses the line. The loop's helper processes build a plain
   lane graph, so this needs `--workers 0` (default) and a slower step. `--occupancy measured` allows helpers but
   is not for this test: in a 30 s code check with each pose 0.03 m off its path it left the 24 cars at 20.8 mph
   with 11 stalls, against 41.2 mph and none with body occupancy.
3. At most 24 of the 80 policy cars are PhysX.
4. The loop is driven in physics except on the road check's places: with `--stop-at-bad-place` (default with c3)
   the run ends, cleanly and with its result written, when a PhysX car comes within `--stop-margin` metres (15)
   of a listed stretch (which itself starts 6 m before the fault), `stopped: bad place ahead`. No PhysX car may
   start that near one. The look ahead follows the lanes the physics path builder would take (and the lane a lane
   change was asked into); a stretch on the lane beside is not seen. Every entry of a PhysX car into a listed
   stretch is in `bad_place_entries` (car, time, lane, position, reason), stop rule or not.
5. A contact does not end a `--keep-going` run: the SUMO goal's stop rule (a contact of a network car ends the
   run) is not applied in this test, since a stopped run leaves no scene summary and the two drivers could not be
   compared. Without `--keep-going` the rule applies and the result is still written.

Never driven in PhysX before this test, beyond the loop itself: a mixed fleet (PhysX and kinematic policy cars
together), the guard stretches under the policy, and policy cars following each other at 0.6 s
(traffic/la_sandbox.Sandbox.close_following 'gap06'; SUMO measures the gap to a 4.8 m car, the PhysX body is 5.0 m).
`clearance` therefore also gives the least body distance behind a PhysX leader.

The marks, fixed here before any run. They are the loop marks of the SUMO goal
(experiments/learned_driver_run.compare), network against rule driver in this same scene, and applying them to
physics is a choice:
- no contact the rule run does not have, no scene check lost, policy mean speed within 1 mph, guard steps a car
  at most 2 times and hard-braking events a car at most 1.25 times the rule driver's;
- the guard mark is judged on `guard_steps_not_flags_a_car`: the steps where the guard changed a command. The
  SUMO loop's count `guard_steps_a_car` is kept beside it but does not measure one thing here: for the 56
  kinematic policy cars nearly all of it is SUMO's realization flag (about 230 of 236 steps in the 30 s code
  checks), for a car on the shadow path it is what the physics side flags (tracking flags under PhysX);
- JUDGED ON ALL 80 POLICY CARS. The figures of the PhysX cars alone (`physx_cars`) are descriptive: 24 cars give
  ratios of small counts (the first 24 cars of seed 875 already miss the hard-braking mark in plain SUMO, 19
  events against 14, where all 80 meet it), so they are read beside the same cars' SUMO figures;
- physics measures, reported for the PhysX cars: tracking flags and stalls as shares of decisions, body clearance
  (no touching step), shadow errors over 1 mm, and flags and wheels off the ground by place (`by_place`: the four
  rounded ramp windows against the rest, and lane by lane).
The speed, guard and hard-braking figures (and `clearance.after_warm_up`) leave out the first 30 s, as the SUMO
loop's do (`--warm-up`; it must be less than `--seconds`, so a 30 s run takes `--warm-up 10`; the marks are read
at 30 s on the 180 s runs). The physics measures are WHOLE-RUN, the settling after the spawn included:
`physics_counts`, `flag_share`, `stalled_share`, `by_place`, `shadow_path`, `guard_stretches`, `off_lane_centre`,
`chassis_height`; `after_warm_up` gives the flag and stall shares without the warm-up. `beside_sumo` holds the
same figures for the same cars in the saved plain SUMO runs of the seed (`--beside`, by default the
`--choose-from` runs), so that a miss is read as physics only where it is worse than there.

What ends a run early, each cleanly with its result written (`stopped`, `stop_detail`): a listed place ahead
(difference 4); `shadow jumped`: the SUMO odometer or the route place of a PhysX car stepped far beyond one
decision's travel, so its shadow is on another part of its route; `chassis off its road`: a PhysX chassis 1 m or
more from where it rests on its own way's road (the car is on another deck or has no road under it; from 0.5 m
it is listed in `chassis_height`); `crossing of the car's own route` with `--at-crossings stop`; a contact
without `--keep-going`.

Pictures. `--still`, `--still-seq` and `--still-fixed` ask the physics server for rendered stills (a sequence
every 0.1 s is 10 frames a second). They exist for PhysX runs only; a code check counts the requests and gets no
picture. In a still the PhysX policy cars are the vehicle model at their PhysX poses; every other car is a box at
its SUMO pose, and only the nearest 160 at most within 250 m of the camera's target are sent and drawn, each on
the height of its own way (never all 2,000: the stock lookup for them took 22 s a picture). The files are listed
in result.json (`stills`), and `<run>/stills/` holds a copy of each with the run's kind and the number of cars
drawn written under it: pass on those copies.

Written under outputs/learned-driver/<name>/ (the folder must lie inside physics-loop/), always, also when the
run stops or fails: `result.json` (kind, what stopped or failed, the figures above; a run that drove no step says
so in its kind), `policy-traces.npz`, `physics-loop-cost.json`; from the scene check
(experiments/la_sandbox_check.check, the SUMO loop's own): `summary.json`, `marks.jsonl`, `cars.csv`,
`traces.npz`. summary.json and marks.jsonl are rewritten after the check: `kind` is this run's, who decided is
added (`drives`, `drove`; the check names the scene's rule driver), and each mark gets `physics_ms` and
`sumo_alone_ms`, because the check's `sumo_ms` times SUMO's step with the physics advance inside it. A summary
the check wrote before failing (closing the fleet can raise) is read from disk and rewritten too.
`scene/physics-cars.jsonl` has one row a PhysX car a decision, chassis height included; the scene's car log
labels each car-step `physx`, `ideal` or `sumo`, and its height `z` is SUMO's, not the PhysX car's. After a clean
close `server_report` in result.json holds the server's own counts of the run (lookups that left a car's level,
spawn heights); `fleet` is only the server's answer at start-up. These runs are outside the SUMO goal and its
cost cap: the wall time is written to `physics-loop-cost.json`, which the goal's cost table (it sums every
cost.json under outputs/learned-driver) does not read.

traffic/live_physics.py, traffic/la_sandbox.py and the stock server are not edited: everything here is new classes
and names rebound in this process for the run, as experiments/learned_driver_physics.py does it. Found by reading
and carried by classes of this file: the loop's snapshot connection has to sit under the physics shadow connection
(LoopPhysicsEnv.loop_setup); a route can hold a way twice, so a PhysX car's path is built from the car's place in
its route on, the route read afresh before the place (LoopPhysicsEnv._advance_physical).

Where a car's route crosses itself. Measured on December 10, 2026 with SUMO 1.27.1 on the loop network (a car
alone, SUMO only): placed by moveToXY with the route bit set (keepRoute 1 or 3, as every shadow is), a car driven
along the CENTRE of its own lane w885114638_0 was put on w148356685 (three ways later in its route, 7 m above) at
every point within half a lane's width (1.83 m) of one of that way's two lanes: 1.90 m away it stayed, 1.71 m
away it went. That is about 7 m of its own lane, more than a decision's travel, and the odometer stepped by 267
and 519 m. So it is not a matter of the nearer centreline, and moving the point onto the own lane's centre does
not help. Placed at the same points with the own lane named and keepRoute 2 (the exact point, no route mapping)
the car stayed on its lane, at the point, with its lateral offset, its route and its odometer unchanged; a car on
the later way was never put back on the earlier one. Therefore every placement of a PhysX car's shadow within
half a lane's width (and 0.5 m) of a lane of another way of its route is listed (`crossing_exposures`) and, with
`--at-crossings own-lane` (default), made by the name of the car's own lane with keepRoute 2. `stop` ends the
run there; `leave` is SUMO's mapping (code checks only). In the 30 s code check of seed 875 with the chosen 24
cars and the rule driver (physics-loop/dbg-after-review) 27 placements of three cars (agent_12, agent_15,
agent_27) were made this way, beside lanes 6.65 to 7.44 m above or below their own; the run had no odometer or
route jump and no shadow more than 1 mm from its pose. The list holds more than SUMO's own mistakes: it counts
every other way of the route SUMO holds, the ways behind the car too, and an earlier code check of the same cars
placed with the route bit throughout (dbg-choose-06, the network driving) had no jump either. Not tested: a car
that changes lane inside such a stretch while its old lane is named, and anything under PhysX.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import os
import re
import subprocess
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from experiments import learned_driver_physics as P       # noqa: E402
from experiments import learned_driver_run as R           # noqa: E402

SCHEMA = 'learned_driver_physics_loop_v01'
LOOP_SERVER = 'scripts/live_physics_loop_server.py'
MAX_PHYSX = 24                # the physics server's slots (scripts/live_physics_server.py, main)
IDEAL_OFFSET_M = .03          # code check: each pose this far left of the path (PhysX p90 on the ramps: 0.036 m)
STOP_MARGIN_M = 15.           # the run ends when a PhysX car is this near a listed stretch (5 decisions at 60 mph)
OFF_CENTRE_M = 1.             # a PhysX car farther than this from its lane's centre outside a lane change is counted
CLEAR_NEAR_M = 30.            # body clearance is measured against the cars within this of a PhysX car (others: 9 m)
LEVEL_M = 1.                  # two lanes this far apart in height are on different levels (the road check's)
LEVEL_APART_M = 3.5           # two cars this far apart in SUMO's height are on different roads (a bridge), not a pair
SAME_LANE_M = 1.5             # a follower's front bumper within this of its leader's axis is in the leader's lane
OWN_AHEAD_M = 60.             # a PhysX car's own road for the crossing check: its lane and this far beyond its end
JUMP_M = 5.                   # an odometer or route step this much beyond one decision's travel is a jump
EXPOSURE_MARGIN_M = .5        # a shadow this near the edge of a lane of another way of its route is placed by lane name
OWN_LANE_KEEP_ROUTE = 2       # moveToXY's keepRoute for such a placement: the exact point, without SUMO's route mapping
HEIGHT_LIST_M = .5            # a PhysX chassis this far from where it rests on its own way's road is listed
HEIGHT_STOP_M = 1.            # and this far ends the run: the car is on another deck, or has no road under it
STILL_NEAR_M = 250.           # a still's boxes: SUMO's cars within this of the camera's target
STILL_BOXES = 160             # the physics server's pool of boxes (scripts/live_physics_server.py, POOL)
CODE_CHECK_FREE_S = 30.       # a PhysX run longer than this names the code check of the same run (--code-check)
START_TIMEOUT_S = 900.        # how long Isaac Sim may take to connect (traffic/live_physics.FleetDriver's own)
COST_FILE = 'physics-loop-cost.json'     # not cost.json: the SUMO goal's cost table sums every cost.json
SUMO_KIND = 'SUMO, kinematic'            # experiments/la_sandbox_check.check's `kind` for a plain SUMO loop run
MINUTE_STEPS = 600
GROUPS = ('all_policy', 'physx', 'kinematic_policy')
KINDS = ('ours-ours', 'ours-sumo', 'physx-any', 'physx-leader', 'physx-in-guard-stretch')
MARKS = ('network against rule driver in this scene, JUDGED ON ALL 80 POLICY CARS: no contact the rule run does not '
         'have, no scene check lost, policy mean speed within 1 mph, guard steps a car at most 2x, hard-braking '
         'events a car at most 1.25x; the PhysX cars\' own figures are descriptive. The guard mark is judged on '
         'guard_steps_not_flags_a_car (the guard changing a command): guard_steps_a_car, the SUMO loop\'s count, '
         'also holds SUMO\'s realization flags for a kinematic policy car and PhysX tracking flags for a PhysX car')
GUARD_NOTE = ('guard_steps_a_car is the SUMO loop\'s count (every changed command, learned_driver_run.loop). It does '
              'not measure one thing for the two kinds of policy car: for a kinematic policy car nearly all of it is '
              'SUMO\'s realization flag (native_realization_unattributed), for a car on the shadow path it is what '
              'the physics side flags (tracking flags under PhysX, none in a code check). '
              'guard_steps_not_flags_a_car leaves those causes out (learned_driver_physics.NOT_GUARD) and is the '
              'figure the guard mark is judged on')
WHOLE_RUN = ('whole run, warm-up included: physics_counts, flag_share, stalled_share, by_place, shadow_path, '
             'guard_stretches, off_lane_centre, chassis_height, crossing_exposures, odometer, route, '
             'bad_place_entries, collisions and clearance.whole_run; after_warm_up gives the flag and stall shares '
             'without the warm-up')
STILL_KIND = ('rendered by the physics server (Isaac Sim): the PhysX policy cars are the vehicle model at their '
              'PhysX poses; every other car (SUMO\'s cars and the kinematic policy cars) is a box at its SUMO pose, '
              f'and only the nearest {STILL_BOXES} at most within {STILL_NEAR_M:g} m of the camera\'s target are drawn')
NEVER_IN_PHYSX = ['the whole loop outside the four ramp corridors', 'a mixed fleet of PhysX and kinematic policy cars',
                  'the guard stretches under the policy', 'policy cars following each other at 0.6 s (gap06)']
MADE = []                     # fleets made by this process, closed whatever happens to the scene


def natural(name):
    head, _, tail = name.rpartition('_')
    return (head, int(tail)) if tail.isdigit() else (name, -1)


def nearest_on(shape, x, y):
    """(distance, x, y) of the point of a polyline nearest (x, y) in plan."""
    best = (math.inf, x, y)
    for (ax, ay), (bx, by) in zip(shape, shape[1:]):
        dx, dy = bx - ax, by - ay
        n = dx * dx + dy * dy
        u = 0. if n < 1e-18 else max(0., min(1., ((x - ax) * dx + (y - ay) * dy) / n))
        px, py = ax + u * dx, ay + u * dy
        d = math.hypot(x - px, y - py)
        if d < best[0]:
            best = (d, px, py)
    return best


def leader_of(a, pose_a, b, pose_b):
    """(leader, follower) when one of two cars drives behind the other in its lane, else None: the follower's front
    bumper lies behind the leader's along the leader's heading, within SAME_LANE_M of its axis, headed the same way."""
    if math.cos(math.radians(pose_a[2] - pose_b[2])) < .7:
        return None
    for lead, pl, follow, pf in ((a, pose_a, b, pose_b), (b, pose_b, a, pose_a)):
        fx, fy = math.sin(math.radians(pl[2])), math.cos(math.radians(pl[2]))
        dx, dy = pf[0] - pl[0], pf[1] - pl[1]
        if -(dx * fx + dy * fy) > 0. and abs(dx * fy - dy * fx) <= SAME_LANE_M:
            return lead, follow
    return None


class Contacts(R._Collisions):
    """The contacts SUMO reports, each once (learned_driver_run._Collisions), and for each car in one: its lane and
    position, whether it is a PhysX car, and whether it was in a guard stretch (lane position at or past
    graph.guarded[lane]), where SUMO would have driven a kinematic policy car."""

    def __init__(self, hook, physics):
        super().__init__(hook)
        self.physics = frozenset(physics)

    def read(self, env):
        known = len(self.events)
        mine = super().read(env)
        guarded = getattr(env.graph, 'guarded', {})
        for event in self.events[known:]:
            for role in ('collider', 'victim'):
                car = event[role]
                state = env.states.get(car) or {}
                lane, s = state.get('lane_id'), state.get('lane_position')
                event[f'{role}_at'] = dict(
                    car=car, lane=lane, s=None if s is None else round(float(s), 1),
                    mph=None if 'speed' not in state else round(float(state['speed']) * R.MPH, 1),
                    policy=car.startswith('agent_'), physx=car in self.physics,
                    in_guard_stretch=bool(lane is not None and s is not None and s >= guarded.get(lane, math.inf)))
            event['in_guard_stretch'] = any(event[f'{role}_at']['in_guard_stretch'] and event[f'{role}_at']['policy']
                                            for role in ('collider', 'victim'))
            event['physx_car'] = any(event[f'{role}_at']['physx'] for role in ('collider', 'victim'))
        return mine


class Watch:
    """What the runner reads from the scene after every step: the policy cars' traces and guard counts (as
    learned_driver_run.loop takes them, for all 80, the PhysX cars and the kinematic policy cars), the shadow path,
    guard stretches, the road check's places, lane changes, body clearance, contacts, step time."""

    def __init__(self, args, physics, table, levels=None, heights=None):
        from experiments import loop_physics_road_check as C
        self.args, self.C, self.table = args, C, table
        self.levels, self.in_window = levels, {}             # (heights as built, heights of the rounded road)
        self.heights, self.rest = heights, None              # the lane graph the server loads; its cars' rest height
        self.height = dict(checked_car_steps=0, no_own_height_car_steps=0, largest_m=0., over_list_car_steps=0,
                           first_over=[])
        self.counts_at_warm_up, self.crossing_stop, self.jumps_seen = {}, None, 0
        self.places = {where: dict(decisions=0, flags=0, wheel_off_ground=0)
                       for where in ('rounded_windows', 'elsewhere')}
        self.place_lanes, self.lateral = {}, []
        self.physics = frozenset(physics)
        self.bad_lanes = {row['lane'] for row in table['avoid_detail']}
        self.policy, self.contacts, self.stopped, self.stop_detail = [], None, None, None
        self.t, self.step_s, self.physics_s, self.watch_s, self.trace = [], [], [], [], {}
        self.guard = {who: dict(car_steps=0, guard=0, safety=0, guard_not_flags=0, guard_not_flags_not_comfort=0)
                      for who in GROUPS}
        self.causes = {who: {} for who in GROUPS}
        self.shadow = dict(steps=0, car_decisions=0, least_cars_a_step=None, shadows_checked=0,
                           least_shadows_checked_a_step=None, over_1_mm=0, largest_m=0., first_short_steps=[])
        self.route = dict(car_steps=0, handed_from_own_place_car_steps=0, way_twice_car_steps=0,
                          way_twice_ahead_car_steps=0, index_checked_car_steps=0, index_off_car_steps=0, index_off=[],
                          placements=0, replanned_since_the_state_car_steps=0)
        self.route_jumps, self.odometer_jumps, self.exposures = [], [], []
        self.lane_requests, self.lane_changes, self.last_lane, self.lanes_seen, self.targets = [], [], {}, {}, {}
        self.guard_entries, self.in_guard, self.guard_minutes = [], set(), []
        self.bad_entries, self.in_bad, self.start_places = [], {}, []
        self.off_centre, self.side = dict(car_steps=0, largest_m=0., first=[]), []
        self.clear = {scope: {kind: dict(least_m=None, touching_steps=0) for kind in KINDS}
                      for scope in ('after_warm_up', 'whole_run')}
        self.clear_minutes, self.followers, self.close_pairs, self.other_level = [], {}, {}, 0

    # ---- the road check's places ----------------------------------------------------------------------------------
    def _came(self, env, agent, lane):
        """The lanes the car can have come by onto `lane`: those it was seen on, and the junction lanes between
        (a short one is passed between two steps). None at the run's start: every lane then counts."""
        seen = self.lanes_seen.get(agent, [])[:-1]
        if not seen:
            return None
        came = set(seen)
        graph = getattr(env, 'graph', None)
        for via, (a, b) in getattr(graph, 'bindings', {}).items():
            if b == lane and a in came:
                came.add(via)
        return came

    def place_ahead(self, lanes, lane, s, route, came=None, reach=None):
        """(reason here or None, the first listed stretch within `reach` metres ahead or None) for a car at
        position `s` of `lane` going on along `route`: bad_place asked each metre along the car's own lanes, with
        the lane before and after, so margins of places the car does not pass are left out."""
        reach = self.args.stop_margin if reach is None else reach
        ask = lambda name, at, before, after: self.C.bad_place(name, at, self.table, road=self.args.road,
                                                               came_from=before, goes_to=after)
        # at least one lane past the car's own, so the lane it leaves by is known and a margin that belongs to
        # another outgoing lane is left out (lanes_ahead stops at the first lane that covers its minimum)
        path = lanes.lanes_ahead(lane, list(route), max(s + reach + 1., lanes.lane(lane).getLength() + 1.))
        here = ask(lane, s, came, set(path[1:2]) or None) if lane in self.bad_lanes else None
        start = -s                               # metres from the car to the start of path[k]
        for k, name in enumerate(path):
            length = lanes.lane(name).getLength()
            if name in self.bad_lanes:
                before, after = (came if k == 0 else {path[k - 1]}), (set(path[k + 1:k + 2]) or None)
                at = max(0., -start)
                while at <= length and start + at <= reach:
                    reason = ask(name, at, before, after)
                    if reason and start + at > 0.:
                        return here, dict(lane=name, s=round(at, 1), reason=reason, ahead_m=round(start + at, 1))
                    at += 1.
            start += length
            if start > reach:
                break
        return here, None

    def before_start(self, env, cars):
        """Before the fleet is started: where each PhysX car starts against the road check. With the stop rule on, a
        car that starts in or within the margin of a listed stretch ends the run here (no Isaac time is spent)."""
        self.start_places = []
        for agent in sorted(self.physics, key=natural):
            row = cars[agent]
            here, ahead = self.place_ahead(env.lanes, row['lane_id'], float(row['position']), row['ways'])
            if here or ahead:
                self.start_places.append(dict(car=agent, lane=row['lane_id'], s=round(float(row['position']), 1),
                                              here=here, ahead=ahead))
        if self.start_places and self.args.stop_at_bad_place:
            self.stopped, self.stop_detail = 'bad place ahead', dict(t=0., at_start=self.start_places)
            raise R._Stopped()

    # ---- after a step -----------------------------------------------------------------------------------------
    def begin(self, scene, hook):
        self.policy = sorted(scene.env.agents, key=natural)
        absent = sorted(self.physics - set(self.policy), key=natural)
        if absent:
            raise RuntimeError(f'not policy cars of this scene: {absent}')
        self.trace = {car: [] for car in self.policy}
        self.contacts = Contacts(hook, self.physics)

    def rounded(self, env, lane, state):
        """Whether the road under a car was rounded for the smooth road: its own way's height there differs
        between the lane graph as built and the rounded one (asked once per 5 m of lane)."""
        key = (lane, int(float(state['lane_position']) // 5.))
        if key not in self.in_window:
            ways = env._ways(lane)
            z = [h.z(state['x'], state['y'], ways) for h in self.levels] if self.levels else [None]
            self.in_window[key] = None not in z and abs(z[0] - z[1]) > 1e-3
        return self.in_window[key]

    def _height(self, env, car, t, lane, at, row):
        """How far a PhysX car's chassis is from where it rests on its own way's road: the chassis height the server
        measured, less the rest height, less the height of the car's own way under the chassis in the lane graph
        the server loads. Listed from HEIGHT_LIST_M; from HEIGHT_STOP_M the run ends (returns the stop's detail)."""
        chassis = row.get('chassis') or ()
        if self.rest is None or self.heights is None or len(chassis) < 3:
            return None
        h = self.height
        try:
            road = self.heights.z(chassis[0], chassis[1], env._ways(lane))
        except (KeyError, ValueError):
            road = None
        if road is None:                                     # more than 4 m from its own way (a wide junction)
            h['no_own_height_car_steps'] += 1
            return None
        off = float(chassis[2]) - self.rest * math.cos(float(row.get('pitch_rad') or 0.)) - road
        h['checked_car_steps'] += 1
        h['largest_m'] = max(h['largest_m'], abs(off))
        if abs(off) < HEIGHT_LIST_M:
            return None
        h['over_list_car_steps'] += 1
        found = dict(car=car, t=t, lane=lane, s=round(at, 1), chassis_off_its_road_m=round(off, 3),
                     chassis_z=round(float(chassis[2]), 3), own_way_road_z=round(road, 3))
        if len(h['first_over']) < 10:
            h['first_over'].append(found)
        return found if abs(off) >= HEIGHT_STOP_M else None

    def after_step(self, scene, env, wall, driven, errors):
        """`driven`: the fleet's telemetry of this step, {car: row}; `errors`: the shadow errors of this step."""
        args, states, physics = self.args, env.states, self.physics
        infos = scene.last_infos or {}
        k = len(self.t)
        t, minute, late = round(env.time, 1), k // MINUTE_STEPS, env.time > args.warm_up
        self.t.append(t)
        self.step_s.append(wall)
        self.physics_s.append(getattr(env, 'physics_seconds', 0.))
        if not late:                                         # the physics counts as they stand when the warm-up ends
            self.counts_at_warm_up = dict(scene.counts)
        if self.rest is None and self.heights is not None:   # the server's answer when it started (none: a code check)
            info = getattr(scene.fleet, 'server_info', None) or {}
            rest = (info.get('scene') or {}).get('rest_height_m')
            self.rest = float(rest) if isinstance(rest, (int, float)) else None
        # the shadow path: every PhysX car advanced by the fleet, and its shadow checked against its pose
        path = self.shadow
        path['steps'] += 1
        path['car_decisions'] += len(driven)
        path['shadows_checked'] += len(errors)
        for key, count in (('least_cars_a_step', len(driven)), ('least_shadows_checked_a_step', len(errors))):
            path[key] = count if path[key] is None else min(path[key], count)
        if len(driven) < len(physics) and len(path['first_short_steps']) < 10:
            path['first_short_steps'].append(dict(t=t, not_driven=sorted(physics - set(driven), key=natural)))
        for _, _, error in errors:
            path['over_1_mm'] += error > 1e-3
            path['largest_m'] = max(path['largest_m'], float(error))
        # every policy car: its trace, and the guard's changes of its command after the warm-up
        nan = float('nan')
        for car in self.policy:
            s = states.get(car)
            self.trace[car].append((nan, nan) if s is None else (s['speed'], s['acceleration']))
        if late:
            for car, info in infos.items():
                if not isinstance(info, dict):
                    continue
                causes = set(info.get('override_causes') or ())
                changed, real = bool(info.get('override')), causes - P.NOT_GUARD
                for who in ('all_policy', 'physx' if car in physics else 'kinematic_policy'):
                    g = self.guard[who]
                    g['car_steps'] += 1
                    for cause in causes if changed else ():
                        self.causes[who][cause] = self.causes[who].get(cause, 0) + 1
                    g['guard'] += changed                                    # learned_driver_run.loop's count
                    g['safety'] += changed and any(c != 'comfort_rate_limit' for c in causes)
                    g['guard_not_flags'] += changed and bool(real)           # PhysX tracking flags left out
                    g['guard_not_flags_not_comfort'] += changed and bool(real - {'comfort_rate_limit'})
        # the PhysX cars: guard stretches, the road check's places, lane changes, distance from the lane's centre
        guarded, inside, stop, high = getattr(env.graph, 'guarded', {}), set(), None, None
        while len(self.guard_minutes) <= minute:
            self.guard_minutes.append(dict(minute=len(self.guard_minutes) + 1, entries=0, car_steps=0))
        for car in sorted(physics, key=natural):
            s = states.get(car)
            if s is None:
                continue
            lane, at = s['lane_id'], float(s['lane_position'])
            row = driven.get(car)
            if row is not None:                              # flags and wheels off the ground, by place
                info = infos.get(car)
                flag = bool(isinstance(info, dict) and info.get('native_realization_changed'))
                off = not all(row.get('on_ground') or (True,))
                self.lateral.append(abs(float(row.get('max_abs_lateral_error_m') or 0.)))
                where = 'rounded_windows' if self.rounded(env, lane, s) else 'elsewhere'
                for count in (self.places[where], self.place_lanes.setdefault(
                        (lane, where), dict(decisions=0, flags=0, wheel_off_ground=0))):
                    count['decisions'] += 1
                    count['flags'] += flag
                    count['wheel_off_ground'] += off
                high = high or self._height(env, car, t, lane, at, row)
            seen = self.lanes_seen.setdefault(car, [])
            if not seen or seen[-1] != lane:
                seen.append(lane)
                del seen[:-4]
            if at >= guarded.get(lane, math.inf):
                inside.add(car)
                self.guard_minutes[minute]['car_steps'] += 1
                if car not in self.in_guard:
                    self.guard_minutes[minute]['entries'] += 1
                    self.guard_entries.append(dict(car=car, t=t, lane=lane, s=round(at, 1),
                                                   mph=round(float(s['speed']) * R.MPH, 1)))
            last = self.last_lane.get(car)
            self.last_lane[car] = lane
            if last and last != lane and ':' not in last + lane and last.rsplit('_', 1)[0] == lane.rsplit('_', 1)[0]:
                self.lane_changes.append(dict(car=car, t=t, from_lane=last, lane=lane, s=round(at, 1)))
            side = abs(float(s.get('lateral_position', 0.)))
            self.side.append(side)
            if side > OFF_CENTRE_M and car not in env.maneuvers:
                self.off_centre['car_steps'] += 1
                self.off_centre['largest_m'] = max(self.off_centre['largest_m'], round(side, 3))
                if len(self.off_centre['first']) < 10:
                    self.off_centre['first'].append(dict(car=car, t=t, lane=lane, s=round(at, 1), off_m=round(side, 2)))
            route = env.conn.vehicle.getRoute(car)           # read before the place in it (_advance_physical)
            index = env.conn.vehicle.getRouteIndex(car)
            here, ahead = self.place_ahead(env.lanes, lane, at, route[index:] if 0 <= index < len(route) else route,
                                           self._came(env, car, lane))
            target = self.targets.get(car)
            if target and (target[0] == lane or env.time - target[1] > 10. or target[0].rsplit('_', 1)[0]
                           != lane.rsplit('_', 1)[0] or target[0] not in env.graph.lanes):
                del self.targets[car]
                target = None
            if target and not (here or ahead):               # a lane change asked for: the lane it goes to
                ahead = self.place_ahead(env.lanes, target[0], at, route[index:] if 0 <= index < len(route) else route)
                ahead = ahead[1] or (ahead[0] and dict(lane=target[0], s=round(at, 1), reason=ahead[0], ahead_m=0.))
            if here and self.in_bad.get(car) != here:
                self.bad_entries.append(dict(car=car, t=t, lane=lane, s=round(at, 1), reason=here))
            self.in_bad[car] = here
            if (here or ahead) and args.stop_at_bad_place and stop is None:
                stop = dict(car=car, t=t, lane=lane, s=round(at, 1), mph=round(float(s['speed']) * R.MPH, 1),
                            here=here, ahead=ahead)
        self.in_guard = inside
        self._clearance(env, t, minute, late, inside)
        mine = self.contacts.read(env)
        jumps = self.odometer_jumps + self.route_jumps
        if len(jumps) > self.jumps_seen:                     # a shadow on another part of its route: nothing after
            new = [j for j in jumps if j['t'] == t] or jumps[-1:]     # this step can be read for that car
            self.stopped, self.stop_detail = 'shadow jumped', dict(
                t=t, jumps=new[:10], note='the SUMO odometer or the route place of a PhysX car stepped far beyond one '
                                          'decision\'s travel: its shadow was mapped onto another part of its route')
        elif high is not None:
            self.stopped, self.stop_detail = 'chassis off its road', high
        elif self.crossing_stop is not None:
            self.stopped, self.stop_detail = 'crossing of the car\'s own route', self.crossing_stop
        elif stop is not None:
            self.stopped, self.stop_detail = 'bad place ahead', stop
        elif mine and not args.keep_going:
            self.stopped = 'collision'
        self.jumps_seen = len(jumps)
        if k % 100 == 0:
            print(f't={t:.1f} physics={dict(scene.counts)} guard entries={len(self.guard_entries)} '
                  f'step={wall * 1000:.0f} ms', flush=True)
        if self.stopped:
            raise R._Stopped()

    def _clearance(self, env, t, minute, late, in_guard):
        """Least body-to-body distance for every pair with a policy car in it, from the poses SUMO holds (a PhysX
        car's shadow is at its measured pose), as learned_driver_physics.clearance measures it, taken step by step
        among the cars near each policy car. Two cars on different levels (a bridge) are not a pair."""
        states, physics, v = env.states, self.physics, env.conn.vehicle
        near = getattr(states, 'near', None)
        while len(self.clear_minutes) <= minute:
            self.clear_minutes.append(dict(minute=len(self.clear_minutes) + 1, physx_least_m=None,
                                           physx_touching_steps=0, in_guard_stretch_least_m=None))
        mark = self.clear_minutes[minute]
        scopes = ('whole_run', 'after_warm_up') if late else ('whole_run',)
        for a in self.policy:
            sa = states.get(a)
            if sa is None:
                continue
            ax, ay = sa['x'], sa['y']
            pose_a, body_a = (ax, ay, sa['angle']), None
            for b, sb in (near(a, CLEAR_NEAR_M) if near else states).items():
                ours, physx = b.startswith('agent_'), a in physics or b in physics
                reach = CLEAR_NEAR_M if physx else P.NEAR_M      # a PhysX car's follower is looked for farther back
                if b == a or (ours and b < a) or abs(ax - sb['x']) > reach or abs(ay - sb['y']) > reach:
                    continue
                pose_b = (sb['x'], sb['y'], sb['angle'])
                if body_a is None:
                    body_a = P._body(pose_a, a in physics)
                d = P._apart(body_a, P._body(pose_b, b in physics))
                order = leader_of(a, pose_a, b, pose_b) if physx else None
                if (d < 5. or order) and abs(v.getPosition3D(a)[2] - v.getPosition3D(b)[2]) > LEVEL_APART_M:
                    self.other_level += 1
                    continue
                kinds = ['ours-ours' if ours else 'ours-sumo']
                if physx:
                    kinds.append('physx-any')
                    mark['physx_least_m'] = d if mark['physx_least_m'] is None else min(mark['physx_least_m'], d)
                    mark['physx_touching_steps'] += d <= 0.
                    if order and order[0] in physics:
                        kinds.append('physx-leader')
                        behind = ('physx' if order[1] in physics else 'kinematic_policy'
                                  if order[1].startswith('agent_') else 'sumo')
                        self.followers[behind] = min(self.followers.get(behind, math.inf), d)
                    if (a in physics and a in in_guard) or (b in physics and b in in_guard):
                        kinds.append('physx-in-guard-stretch')
                        mark['in_guard_stretch_least_m'] = d if mark['in_guard_stretch_least_m'] is None \
                            else min(mark['in_guard_stretch_least_m'], d)
                for scope in scopes:
                    for kind in kinds:
                        c = self.clear[scope][kind]
                        c['least_m'] = d if c['least_m'] is None else min(c['least_m'], d)
                        c['touching_steps'] += d <= 0.
                if d < .5 and (d < self.close_pairs.get((a, b), (math.inf,))[0]):
                    self.close_pairs[a, b] = (round(d, 3), t, kinds[1:], sa['lane_id'], sb['lane_id'])

    def by_place(self, flags_counted):
        """Tracking flags and decisions with a wheel off the ground of the PhysX cars, in the four rounded ramp
        windows and elsewhere, and lane by lane; how far the cars sat from their paths."""
        import numpy as np
        share = lambda c: dict(c, flag_share=round(c['flags'] / max(c['decisions'], 1), 5),
                               wheel_off_ground_share=round(c['wheel_off_ground'] / max(c['decisions'], 1), 5))
        lanes = sorted(self.place_lanes.items(), key=lambda kv: (-kv[1]['flags'], -kv[1]['wheel_off_ground'], kv[0]))
        listed = [dict(lane=lane, where=where, **share(c)) for (lane, where), c in lanes
                  if c['flags'] or c['wheel_off_ground']]
        side = np.array(self.lateral or [0.])
        return dict(rounded_windows=share(self.places['rounded_windows']), elsewhere=share(self.places['elsewhere']),
                    lanes_with_a_flag_or_a_wheel_off_ground=listed[:60], lanes_listed_of=len(listed),
                    lanes_driven=len({lane for lane, _ in self.place_lanes}),
                    flags_agree_with_physics_counts=sum(c['flags'] for c in self.places.values()) == flags_counted,
                    off_path_m=dict(n=len(self.lateral), p50=round(float(np.percentile(side, 50)), 4),
                                    p90=round(float(np.percentile(side, 90)), 4), most=round(float(side.max()), 4),
                                    what='the largest distance of a car from its path within a decision'),
                    note='rounded_windows: where the height of the own way differs between the lane graph as built and '
                         'the rounded one (the four ramp corridors), whichever road this run loaded')

    def after_warm_up(self, counts):
        """The PhysX cars' decisions, tracking flags and stalls without the warm-up: the whole-run counts less what
        they were when the warm-up ended."""
        before = self.counts_at_warm_up
        left = {key: int(counts.get(key, 0) - before.get(key, 0))
                for key in ('decisions', 'flags', 'overrides', 'stalls', 'shadow_over_tolerance')}
        decisions = max(left['decisions'], 1)
        return dict(left, flag_share=round(left['flags'] / decisions, 5),
                    stalled_share=round(left['stalls'] / decisions, 5), after_s=self.args.warm_up)

    def chassis_height(self):
        h = self.height
        return dict(h, largest_m=round(h['largest_m'], 3), rest_height_m=self.rest, listed_from_m=HEIGHT_LIST_M,
                    run_ends_from_m=HEIGHT_STOP_M,
                    what='PhysX chassis height less the rest height less the height of the car\'s own way under it '
                         '(the lane graph the server loads), each decision',
                    measured=self.rest is not None,
                    note=None if self.rest is not None else
                    'not measured: the fleet gave no rest height (a code check has no chassis)')

    def clearance(self):
        out = {scope: {kind: dict(least_m=None if c['least_m'] is None else round(c['least_m'], 3),
                                  touching_steps=int(c['touching_steps'])) for kind, c in kinds.items()}
               for scope, kinds in self.clear.items()}
        out['behind_a_physx_leader_least_m'] = {who: round(d, 3) for who, d in sorted(self.followers.items())}
        out['pairs_under_half_m'] = [dict(cars=[a, b], least_m=d, t=t, kinds=kinds, lanes=[la, lb])
                                     for (a, b), (d, t, kinds, la, lb)
                                     in sorted(self.close_pairs.items(), key=lambda kv: kv[1][:2])][:40]
        out['per_minute'] = [{key: (round(value, 3) if isinstance(value, float) else value)
                              for key, value in mark.items()} for mark in self.clear_minutes]
        out['pairs_on_another_level_left_out'] = self.other_level
        out['note'] = ('body rectangles in plan from SUMO\'s poses: PhysX cars 5.0 x 2.21 m, SUMO\'s and kinematic '
                       'policy cars 4.8 x 1.8 m; SUMO\'s own collision report uses the smaller box')
        return out

    def figures(self):
        """learned_driver_run.loop's figures after the warm-up for each group of policy cars, from this run's own
        traces: mean speed over car-steps, guard steps a car, hard-braking events a car."""
        import numpy as np
        from experiments import la_sandbox_check as K
        first, out = int(self.args.warm_up * 10), {}
        groups = dict(all_policy=self.policy, physx=[c for c in self.policy if c in self.physics],
                      kinematic_policy=[c for c in self.policy if c not in self.physics])
        for who, cars in groups.items():
            g = self.guard[who]
            row = dict(cars=len(cars), **{key: int(value) for key, value in g.items()},
                       guard_causes=dict(sorted(self.causes[who].items())))
            data = np.array([self.trace[c][first:] for c in cars], np.float32).reshape(len(cars), -1, 2)
            if cars and data.shape[1]:
                events = [len(K.runs(data[j, :, 1] <= K.HARD_BRAKE + 1e-6)) for j in range(len(cars))]
                row.update(policy_mean_mph=round(float(np.nanmean(data[:, :, 0])) * R.MPH, 2),
                           guard_steps_a_car=round(g['guard'] / len(cars), 2),
                           safety_guard_steps_a_car=round(g['safety'] / len(cars), 2),
                           guard_steps_not_flags_a_car=round(g['guard_not_flags'] / len(cars), 2),
                           hard_brake_events_a_car=round(sum(events) / len(cars), 3), hard_brake_events=sum(events))
            out[who] = row
        return out

    def save(self, path):
        import numpy as np
        steps = len(self.t)
        data = np.array([self.trace[c][:steps] for c in self.policy], np.float32).reshape(len(self.policy), steps, 2)
        np.savez_compressed(path, ids=np.array(self.policy), t=np.array(self.t, np.float32),
                            physx=np.array([c in self.physics for c in self.policy]), speed=data[:, :, 0].T,
                            accel=data[:, :, 1].T, step_s=np.array(self.step_s, np.float32),
                            physics_s=np.array(self.physics_s, np.float32))


class Stills:
    """The pictures asked of the physics server during a run (scripts/live_physics_smoke.py does the same on a
    corridor). Before a chosen step the fleet is asked for a still at the start of its next advance, with the cars
    to draw as boxes: SUMO's cars and the kinematic policy cars within STILL_NEAR_M of the camera's target, the
    nearest STILL_BOXES at most, each with its pose and the road height on its OWN way in the lane graph the server
    loads (the server draws a box on that level; a car with no such height is not sent). Never all 2,000 cars."""

    def __init__(self, views, heights):
        self.views, self.heights, self.shots, self.asked = dict(views), heights, [], None

    def boxes(self, env, centre, driven):
        near = []
        for car, s in env.states.items():
            if car in driven or '#' in car or 'x' not in s:
                continue
            d = math.hypot(s['x'] - centre[0], s['y'] - centre[1])
            if d <= STILL_NEAR_M:
                near.append((d, car, s))
        near.sort(key=lambda row: row[:2])
        out, no_height = [], 0
        for _, car, s in near:
            if len(out) >= STILL_BOXES:
                break
            try:
                z = self.heights.z(s['x'], s['y'], env._ways(s['lane_id']))
            except (KeyError, ValueError):
                z = None
            if z is None:
                no_height += 1
                continue
            out.append(dict(id=car, x=float(s['x']), y=float(s['y']), z=float(z), angle=float(s['angle']),
                            length=float(s.get('length', P.SUMO_BODY_M[0])),
                            width=float(s.get('width', P.SUMO_BODY_M[1]))))
        return out, dict(within_m=STILL_NEAR_M, cars_within=len(near), sent=len(out), without_own_height=no_height,
                         policy_cars_among_them=sum(1 for b in out if b['id'].startswith('agent_')))

    def before_step(self, scene, env, k):
        view = self.views.get(k)
        fleet = scene.fleet
        if view is None or fleet is None:
            return
        shot = dict(step=k, t=round(k / 10., 1), name=view['name'], camera='fixed' if view.get('eye') else 'follows')
        self.shots.append(shot)
        driven = set(fleet.active())
        if view.get('eye'):
            centre = view['target'][:2]
            shot.update(eye=view['eye'], target=view['target'])
        else:
            state = env.states.get(view['agent'])
            shot['agent'] = view['agent']
            if view['agent'] not in driven or state is None:
                shot['skipped'] = 'the car is not driven by the fleet at this step'
                return
            centre = (state['x'], state['y'])
        boxes, counts = self.boxes(env, centre, driven)
        shot.update(physx_cars_in_the_scene=len(driven), boxes=counts)
        fleet.request_still(dict(view), boxes)
        self.asked = shot

    def after_step(self, scene):
        shot, self.asked = self.asked, None
        if shot is None:
            return
        fleet = scene.fleet
        made = getattr(fleet, 'still', None)
        if made:
            shot.update(file=str(made), drawn=getattr(fleet, 'still_drawn', None))
        else:
            shot.update(file=None, note='no picture came back: a code check\'s fleet draws nothing'
                        if scene.controller == 'ideal' else 'no picture came back from the physics server')
            if getattr(fleet, 'still_request', None) is not None:     # no advance took it: not carried to a later step
                fleet.still_request, fleet.still_background = None, ()


def still_views(args, parser, names, steps):
    """{step: what to ask the server for} from --still, --still-seq and --still-fixed; refuses what cannot be made."""
    views, used = {}, set()

    def add(step, view, option):
        if not 0 <= step < steps:
            parser.error(f'{option}: {step / 10.:g} s is outside the run (0 to {(steps - 1) / 10.:g} s)')
        if step in views:
            parser.error(f'{option}: two stills at {step / 10.:g} s (the server makes one a decision)')
        if not re.fullmatch(r'[\w.-]+', view['name']) or view['name'] in used:
            parser.error(f"{option}: the name {view['name']!r} is used twice or is not letters, digits, . _ -")
        used.add(view['name'])
        views[step] = view

    def follow(parts, option):
        view = dict(agent=parts[0] if parts and parts[0] else names[0])
        if view['agent'] not in names:
            parser.error(f"{option}: {view['agent']} is not one of the cars through the fleet")
        for key, value in zip(('behind', 'height', 'ahead', 'side'), parts[1:]):
            view[key] = float(value)
        return view
    try:
        for spec in args.still or ():
            parts = spec.split(':')
            add(int(round(float(parts[0]) * 10)), dict(follow(parts[2:], '--still'), name=parts[1]), '--still')
        for option, specs in (('--still-seq', args.still_seq or ()), ('--still-fixed', args.still_fixed or ())):
            for spec in specs:
                parts = spec.split(':')
                start, end, every = (int(round(float(x) * 10)) for x in parts[:3])
                for step in range(start, end + 1, max(1, every)):
                    name = f'{parts[3]}-{step / 10.:06.1f}'
                    if option == '--still-fixed':
                        values = [float(x) for x in parts[4:10]]
                        if len(values) != 6:
                            parser.error('--still-fixed: START:END:EVERY:NAME:EX:EY:EZ:TX:TY:TZ')
                        add(step, dict(name=name, eye=values[:3], target=values[3:], camera='fixed'), option)
                    else:
                        add(step, dict(follow(parts[4:], option), name=name), option)
    except (IndexError, ValueError):
        parser.error('--still T:NAME[:CAR[:BEHIND:HEIGHT:AHEAD:SIDE]]; --still-seq START:END:EVERY:NAME[:CAR[:...]]; '
                     '--still-fixed START:END:EVERY:NAME:EX:EY:EZ:TX:TY:TZ (seconds and metres)')
    return views


def label_stills(out, shots, lines):
    """A copy of every picture with what it shows written under it, in <out>/stills/: a picture of a loop run is
    never passed on without its kind. Returns what could not be done ('' if nothing)."""
    made = [shot for shot in shots if shot.get('file') and Path(shot['file']).is_file()]
    if not made:
        return ''
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return 'Pillow is not installed: the pictures have no labelled copies'
    try:
        font = ImageFont.truetype('arial.ttf', 17)
    except OSError:
        font = ImageFont.load_default()
    folder = out / 'stills'
    folder.mkdir(exist_ok=True)
    for shot in made:
        drawn, boxes = shot.get('drawn') or {}, shot.get('boxes') or {}
        text = [f"t = {shot['t']:.1f} s   {lines[0]}",
                f"{lines[1]}   Boxes: {drawn.get('drawn', '?')} of the {boxes.get('cars_within', '?')} other cars "
                f"within {STILL_NEAR_M:g} m (SUMO, kinematic)."]
        image = Image.open(shot['file']).convert('RGB')
        strip = 26 * len(text) + 10
        page = Image.new('RGB', (image.width, image.height + strip), (16, 16, 16))
        page.paste(image, (0, 0))
        pen = ImageDraw.Draw(page)
        for row, line in enumerate(text):
            pen.text((10, image.height + 6 + 26 * row), line, fill=(235, 235, 235), font=font)
        target = folder / f"{shot['name']}.png"
        page.save(target)
        shot.update(labelled=str(target), caption=text)
    return ''


def scene_class(args, box):
    """traffic.la_sandbox's scene with the policy cars `box['physics']` driven through the physics shadow path.
    New classes only: no file under traffic/, environments/ or scripts/ is changed."""
    import traffic.la_sandbox as M
    import traffic.live_physics as LP
    from environments.highway_flow_rl_v14_physical_env import DT, _ShadowConnection, _ShadowVehicle
    from traffic import loop_physics_road as RD
    names, heights, watch, stills = list(box['physics']), box['heights'], box['watch'], box.get('stills')

    class BodyGraph(M.SandboxGraph):
        """live_physics.PhysicalEgoLaneGraph's rule (ego_occupancy='body') on the whole-model lane graph."""
        physical, maneuvering = frozenset(), staticmethod(lambda agent: False)

        def occupied_lanes(self, state):
            if state.get('id') in self.physical and not self.maneuvering(state['id']):
                offset = abs(float(state.get('lateral_position', 0.)))
                if offset + float(state.get('width', 1.8)) / 2. <= float(state.get('lane_width', 3.2)) / 2.:
                    return [state['lane_id']]
            return super().occupied_lanes(state)

    class LoopShadow(_ShadowVehicle):
        """The shadow connection's vehicle commands, with a PhysX car's lane-change requests listed and its placement
        made by lane name where SUMO would map it onto another way of its route (LoopPhysicsEnv.own_road)."""

        def changeLane(self, vid, index, duration):
            if self._physical(vid):
                state = self._env.states[vid]
                watch.lane_requests.append(dict(
                    t=round(self._env.time, 1), car=vid, lane=state['lane_id'], to_index=int(index),
                    s=round(float(state['lane_position']), 1), on_junction_lane=state['lane_id'].startswith(':')))
                if not state['lane_id'].startswith(':'):       # the stop rule then looks along that lane too
                    watch.targets[vid] = (f"{state['lane_id'].rsplit('_', 1)[0]}_{int(index)}", self._env.time)
            return super().changeLane(vid, index, duration)

        def moveToXY(self, vid, edge, lane, x, y, **more):
            if self._physical(vid):
                own = self._env.own_road(vid, float(x), float(y))
                if own is not None:                           # the same point, the car's own lane named, no route bit
                    edge, _, index = own.rpartition('_')
                    more = dict(more, keepRoute=OWN_LANE_KEEP_ROUTE)
                    return self._domain.moveToXY(vid, edge, int(index), x, y, **more)
            return self._domain.moveToXY(vid, edge, lane, x, y, **more)

    class LoopPhysicsEnv(LP._LazyFleetEnv, M.SandboxEnv):
        """SandboxEnv with the chosen policy cars driven by the fleet (LivePhysicsEnv's shadow path)."""

        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.physical_agents = frozenset(names)          # LivePhysicsEnv takes the first N by name
            self.physics_seconds, self._shapes, self._crossers, self._whole, self._seen = 0., {}, {}, {}, {}
            self._between, self._half_widths = None, {}

        def reset(self, seed=None, options=None):
            cars = {r['vehicle_id']: r for r in self.sandbox_rows if r['controlled']}
            absent = sorted(self.physical_agents - set(cars), key=natural)
            if absent:
                raise ValueError(f'not policy cars of this scene ({len(cars)} policy cars): {absent}')
            watch.before_start(self, cars)                   # before the fleet (Isaac Sim) is started
            if isinstance(self.graph, BodyGraph):            # Sandbox.restart has put the graph in before reset
                self.graph.physical = self.physical_agents
                self.graph.maneuvering = lambda agent: agent in self.maneuvers
            result = super().reset(seed=seed, options=options)   # LivePhysicsEnv.reset: SUMO, spawns, shadow wrap
            idle = sorted(self.physical_agents - set(self.driver.active()), key=natural)
            if idle:                                         # the sandbox never puts a car back: now or never
                raise RuntimeError(f'not on the road after the reset, so not spawned: {idle}')
            return result

        def loop_setup(self, rng):
            """The loop's snapshot connection goes UNDER the shadow connection. As written (reset wraps the shadow,
            then SandboxEnv.loop_setup wraps that) a PhysX car's lateral speed would be SUMO's 0 for a moved car, the
            shadow check would read the positions of the step before, and a held car's command would be dropped."""
            if not isinstance(self.conn, _ShadowConnection):
                raise RuntimeError('loop_setup before the reset that installs the shadow connection')
            self.conn = self.conn._connection
            M.SandboxEnv.loop_setup(self, rng)
            self.conn = _ShadowConnection(self, self.conn)
            self.conn.vehicle = LoopShadow(self, self.conn._connection.vehicle)
            self.physics_guarded = set()
            self._loop.update(physics_guard_entries=0, physics_guard_decisions=0)

        def _guard(self):
            """SUMO never drives a PhysX car: its shadow is placed by setSpeed and moveToXY every step, so SUMO's
            speed mode would act on nothing. In the guard stretches the policy drives it (difference 1 of the
            module text); its entries and decisions there are counted."""
            everyone = self.agents
            self.agents = [a for a in everyone if a not in self.physical_agents]
            try:
                super()._guard()
            finally:
                self.agents = everyone
            guarded, inside = self.graph.guarded, set()
            for agent in self.physical_agents:
                state = self.states.get(agent)
                if state is not None and state['lane_position'] >= guarded.get(state['lane_id'], math.inf):
                    inside.add(agent)
            self._loop['physics_guard_entries'] += len(inside - self.physics_guarded)
            self._loop['physics_guard_decisions'] += len(inside)
            self.physics_guarded = inside

        def _ways(self, lane):
            """The way a lane is on; for a junction lane the two ways it joins."""
            info = self.graph.lanes[lane]
            if not info['internal']:
                return [info['edge']]
            joined = self.graph.bindings.get(lane)
            if not joined:
                raise ValueError(f'junction lane {lane} joins no two lanes in the lane graph')
            return sorted({self.graph.lanes[end]['edge'] for end in joined})

        def _shadow_pose(self, agent):
            """The spawn pose with the road height on the car's OWN way, read from the lane graph the server loads
            (SUMO's height is up to 2.06 m off it, 3.56 m on the rounded road). No height: the run stops here,
            naming car and lane, rather than let the server fall back to the lanes nearest in plan."""
            pose = super()._shadow_pose(agent)
            lane = pose['lane_id']
            what = f'spawn of {agent} on {lane}'
            try:
                pose['z'] = heights.need(pose['x'], pose['y'], self._ways(lane), what)
            except ValueError as error:
                # 'no height to hint': SUMO's lane is more than 4 m from its own way's centrelines there (seen on
                # two wide junctions, ways w519326495 and w1119801766, in a replay of all 80 policy cars). That is
                # the place, not the server. The sandbox spawns only at the reset, so a code check of the same
                # seed and cars passes or fails here exactly as a PhysX run does
                text = str(error)
                raise ValueError((text if text.startswith(what) else f'{what}: {text}')
                                 + ' [a car starting on a wide junction lane: take another car]') from None
            pose['sumo_z'] = float(self.conn.vehicle.getPosition3D(agent)[2])
            return pose

        def _advance(self):
            result = super()._advance()
            if self.physical_agents and isinstance(self.conn, _ShadowConnection):
                self._jumps()
            return result

        def _jumps(self):
            """A shadow mapped onto another part of its route shows as a step of its odometer or of its place in the
            route far beyond one decision's travel (and the trip tracker then raises): listed, car by car."""
            v, graph, t = self.conn.vehicle, self.graph, round(self.time, 1)
            for agent in self.physical_agents:
                state = self.states.get(agent)
                if state is None:
                    continue
                route, lane, at = state['route'], state['lane_id'], v.getRouteIndex(agent)
                seen = self._seen.get(agent)
                self._seen[agent] = (route, at, state['distance'], lane)
                watch.route['index_checked_car_steps'] += 1
                if not 0 <= at < len(route) or route[at] not in self._ways(lane):
                    watch.route['index_off_car_steps'] += 1
                    if len(watch.route['index_off']) < 10:
                        watch.route['index_off'].append(dict(t=t, car=agent, lane=lane, index=at, ways=len(route)))
                if seen is None:
                    continue
                moved, limit = state['distance'] - seen[2], max(float(state['speed']), 0.) * DT + JUMP_M
                if moved < -1e-9 or moved > limit:
                    watch.odometer_jumps.append(dict(t=t, car=agent, moved_m=round(moved, 2), from_lane=seen[3],
                                                     lane=lane))
                if seen[0] is route and at != seen[1]:
                    between = route[seen[1] + 1:at] if at > seen[1] else None
                    if between is None or sum(graph.lanes[graph.edges[w][0]]['length'] for w in between) > limit:
                        watch.route_jumps.append(dict(t=t, car=agent, from_index=seen[1], index=at, from_lane=seen[3],
                                                      lane=lane))

        def _advance_physical(self):
            """LivePhysicsEnv's, with each PhysX car's route handed over from the car's own place in it on: the path
            builder looks its way up by route.index(way), the first occurrence, and a loop route can hold a way
            twice (the shortest way round is 12 ways, a route is 14 to 22). Timed: the advance is inside SUMO's
            step for every clock around it."""
            started = time.perf_counter()
            v, kept = self.conn.vehicle, {}
            for agent in self.physical_agents:
                state = self.states.get(agent)
                if state is None:
                    continue
                # the route is read before the car's place in it: after loop_tick has set a new route, the sandbox's
                # getRouteIndex takes off a start that is only put right when getRoute is read (la_sandbox.py's
                # connection), and the state still holds the route as it was at the last step
                held = state['route']
                route = v.getRoute(agent)
                at = v.getRouteIndex(agent)
                watch.route['replanned_since_the_state_car_steps'] += tuple(route) != tuple(held)
                ahead = route[at:] if 0 < at < len(route) and route[at] in self._ways(state['lane_id']) else route
                watch.route['car_steps'] += 1
                watch.route['handed_from_own_place_car_steps'] += ahead is not route
                watch.route['way_twice_car_steps'] += len(set(route)) < len(route)
                watch.route['way_twice_ahead_car_steps'] += len(set(ahead)) < len(ahead)
                self._whole[agent] = route
                if ahead is not held:
                    kept[agent], state['route'] = held, ahead
            try:
                super()._advance_physical()
            finally:
                for agent, route in kept.items():
                    self.states[agent]['route'] = route
                self.physics_seconds += time.perf_counter() - started

        # where another way of the car's route passes over or under its lane ------------------------------------------
        def _shape(self, lane):
            found = self._shapes.get(lane)
            if found is None:
                shape = self.lanes.shape(lane)
                xs, ys = [p[0] for p in shape], [p[1] for p in shape]
                found = self._shapes[lane] = (shape, min(xs), min(ys), max(xs), max(ys))
            return found

        def _crossing_lanes(self, agent, state):
            """(the car's own lanes to OWN_AHEAD_M past its lane's end, the lanes of other ways of its route that come
            near them in plan). SUMO maps a placed car onto the nearest lane of any way of its route by x, y alone.
            The way the car has just left joins its lane end to end and is not counted."""
            lane, whole = state['lane_id'], self._whole.get(agent)
            memo = self._crossers.get(agent)
            if memo is not None and memo[0] == lane and memo[1] is whole:
                return memo[2], memo[3]
            graph = self.graph
            if self._between is None:
                self._between = {}
                for via, (a, b) in graph.bindings.items():
                    self._between.setdefault((graph.lanes[a]['edge'], graph.lanes[b]['edge']), []).append(via)
            reach = float(graph.lanes[lane]['length']) + OWN_AHEAD_M      # kept for as long as the car is on the lane
            own = self.lanes.lanes_ahead(lane, list(state['route']), reach)
            mine = {graph.lanes[name]['edge'] for name in own}
            raw = list(getattr(v := self.conn.vehicle, '_vehicle', v).getRoute(agent))    # every way SUMO holds
            first = self._ways(own[0])
            behind = {a for a, b in zip(raw, raw[1:]) if b in first} | set(first)
            ways = [w for w in dict.fromkeys(raw) if w not in mine and w not in behind]
            others = [name for w in ways for name in graph.edges[w]]
            others += [via for a, b in zip(raw, raw[1:]) if a in ways and b in ways
                       for via in self._between.get((a, b), ())]
            boxes = [self._shape(name) for name in own]
            x0, y0 = min(b[1] for b in boxes) - 3., min(b[2] for b in boxes) - 3.
            x1, y1 = max(b[3] for b in boxes) + 3., max(b[4] for b in boxes) + 3.
            close = [name for name in others
                     if not (self._shape(name)[3] < x0 or self._shape(name)[1] > x1
                             or self._shape(name)[4] < y0 or self._shape(name)[2] > y1)]
            self._crossers[agent] = (lane, whole, own, close)
            return own, close

        def _half_width(self, lane):
            found = self._half_widths.get(lane)
            if found is None:
                found = self._half_widths[lane] = self.lanes.width(lane) / 2.
            return found

        def own_road(self, agent, x, y):
            """The lane to name when SUMO is asked to place a PhysX car's shadow at (x, y), or None to leave the
            placement as LivePhysicsEnv makes it (no lane named, keepRoute 3).

            Measured with SUMO 1.27.1 on this network (module text): with the route bit set, SUMO puts the car on
            another way of its route as soon as the point lies within half a lane's width of one of that way's
            lanes, even from the centre of the car's own lane. Every placement that near (EXPOSURE_MARGIN_M more)
            is listed (`crossing_exposures`). --at-crossings own-lane: the placement names the car's own lane and
            leaves the route bit out, which kept the probe car on its lane, exactly at the point. stop: the same
            for this one placement, and the run ends after the step. leave: SUMO's mapping, for code checks."""
            state = self.states.get(agent)
            if state is None:
                return None
            watch.route['placements'] += 1
            own, others = self._crossing_lanes(agent, state)
            there = None
            for name in others:
                shape, x0, y0, x1, y1 = self._shape(name)
                if x0 - 3. <= x <= x1 + 3. and y0 - 3. <= y <= y1 + 3.:
                    d = nearest_on(shape, x, y)[0]
                    if there is None or d - self._half_width(name) < there[0] - self._half_width(there[1]):
                        there = (d, name)
            if there is None or there[0] > self._half_width(there[1]) + EXPOSURE_MARGIN_M:
                return None
            here = min((nearest_on(self._shape(name)[0], x, y) + (name,) for name in own), key=lambda r: r[0])
            levels = [heights.z(x, y, self._ways(name)) for name in (here[3], there[1])]
            apart = None if None in levels else round(abs(levels[0] - levels[1]), 2)
            mode = args.at_crossings
            found = dict(t=round(self.time, 1), car=agent, lane=here[3], own_m=round(here[0], 3), other_lane=there[1],
                         other_m=round(there[0], 3), other_lane_half_width_m=round(self._half_width(there[1]), 2),
                         placed='as SUMO maps it' if mode == 'leave' else 'own lane named, keepRoute 2',
                         levels_apart_m=apart, another_level=apart is None or apart >= LEVEL_M)
            watch.exposures.append(found)
            if mode == 'stop' and watch.crossing_stop is None:
                watch.crossing_stop = found
            return None if mode == 'leave' else here[3]

    class OffsetIdealFleet(LP.IdealFleet):
        """live_physics.IdealFleet (exact commands, no Isaac, NOT physics) with every returned pose `offset_m` to
        the left of the path. The ideal car rides the lane's centreline exactly, where no crossing lane is ever
        nearer than its own; a PhysX car sits a few cm off, and that is what the shadow placement has to bear."""

        def __init__(self, slots, offset_m):
            super().__init__(slots)
            self.offset_m = float(offset_m)

        def advance(self, commands, dt, time=None, background=()):
            poses = super().advance(commands, dt, time=time, background=background)
            for pose in poses.values():
                heading = math.radians(float(pose['angle']))     # clockwise from north; left of it is (-cos, sin)
                pose['x'] -= self.offset_m * math.cos(heading)
                pose['y'] += self.offset_m * math.sin(heading)
            return poses

        def describe(self):
            return dict(super().describe(), offset_left_m=self.offset_m)

    class LoopFleet(LP.FleetDriver):
        """The fleet driver with the loop's server and the road chosen here. Isaac Sim starts at the first reset."""

        def __init__(self, output, *, network, manifest, road_model, slots, controller,
                     startup_timeout_s=START_TIMEOUT_S):
            super().__init__(output, network=network, manifest=manifest, slots=slots, controller=controller, road=None,
                             startup_timeout_s=startup_timeout_s)
            command = self.server_command                    # a list, read when the server is started
            command[command.index(str(LP.ROOT / LP.SERVER))] = str(ROOT / LOOP_SERVER)
            command[command.index('--road-model') + 1] = str(road_model)
            self.still_drawn, self.last_report, self.never_connected = None, None, False

        def _request(self, message):
            reply = super()._request(message)
            if message.get('kind') == 'advance':             # what a still shows, for its caption
                self.still_drawn = reply.get('still_background')
            elif message.get('kind') == 'close':
                self.last_report = reply.get('report')
            return reply

        def close(self, timeout_s=600.):
            """A server that never connected has nothing to write: its process tree is ended at once. As written
            (physics_link.RemoteDriver.close) it would be waited for up to 600 s more, after the start's own
            timeout."""
            if self.sock is None and self.process is not None and self.process.poll() is None:
                self.never_connected = True
                if os.name == 'nt':                          # python.bat runs Kit under cmd: the whole tree
                    subprocess.run(['taskkill', '/F', '/T', '/PID', str(self.process.pid)], capture_output=True)
                else:
                    self.process.kill()
                try:
                    self.process.wait(timeout=60.)
                except subprocess.TimeoutExpired:
                    pass
            return super().close(timeout_s)

    class LoopPhysicsScene(M.Sandbox):
        _measure = LP.LivePhysicsLoop._measure               # reads only the attributes set in __init__ below

        def __init__(self, out, **kwargs):
            self.physics_count, self.controller, self.road = len(names), args.controller, args.road
            self.fleet, self.own_fleet, self.out_path = None, True, Path(out)
            self.log_file, self.log_enabled, self.previous_accel, self.closed = None, True, {}, False
            self.counts = dict(decisions=0, flags=0, overrides=0, stalls=0, shadow_over_tolerance=0)
            box['scene'] = self                              # from here on the runner can close what was started
            self.out_path.mkdir(parents=True, exist_ok=True)
            kwargs['workers'] = args.workers
            super().__init__(out, **kwargs)                  # builds the scene; the fleet starts at the env's reset
            hook_args = argparse.Namespace(network=args.network, cars=None, probability=1., seed=args.seed,
                                           no_samples=args.no_samples, near=False, road=False, scene=False)
            box['hook'] = R._hook(hook_args, self.driver, lambda agent: self.obs[agent], list(self.env.agents))
            watch.begin(self, box['hook'])
            box['setup_s'] = time.perf_counter() - box['started']
            box['built'] = dict(env=[c.__name__ for c in type(self.env).__mro__[:8]],
                                lane_graph=type(self.env.graph).__name__,
                                body_occupancy_for=len(getattr(self.env.graph, 'physical', ())),
                                connection=[type(self.env.conn).__name__, type(self.env.conn._connection).__name__],
                                guard_stretch_lanes=len(self.env.graph.guarded),
                                close_following=getattr(self, 'close_following', None))
            print(f"scene ready in {box['setup_s']:.1f} s: driver {self.driver_name}, {len(self.env.agents)} policy "
                  f"cars, {len(names)} through the fleet {self.fleet.describe()}, guard stretches on "
                  f"{len(self.env.graph.guarded)} lanes", flush=True)

        def _make_fleet(self, env):                          # once, by LP._FleetHandle, when the first env is built
            if self.controller == 'ideal':
                fleet = OffsetIdealFleet(self.physics_count, args.ideal_offset)
            else:
                network = Path(env.network)
                model, manifest = RD.road_files(self.road, network)
                fleet = LoopFleet(self.out_path / 'physics', network=network, manifest=manifest, road_model=model,
                                  slots=self.physics_count, controller=self.controller,
                                  startup_timeout_s=args.start_timeout)
            MADE.append(fleet)
            return fleet

        def restart(self, total, ours, seed=None):
            base, original, scene, plain = self.base, self.base.env_for, self, M.SandboxGraph

            def env_for(cfg, row, directory, env_class=None, **extra):   # Sandbox passes env_class=SandboxEnv
                return original(cfg, row, directory, env_class=LoopPhysicsEnv, physics_count=scene.physics_count,
                                driver=LP._FleetHandle(scene), ego_occupancy='measured', **extra)
            base.env_for = env_for
            if args.occupancy == 'body':
                M.SandboxGraph = BodyGraph                   # Sandbox.restart looks the name up when it runs
            try:
                result = super().restart(total, ours, seed)
            finally:
                base.env_for, M.SandboxGraph = original, plain
            env, moved = self.env, 'ideal' if self.controller == 'ideal' else 'physx'

            def motion(car, env=env):                        # the car log would call every car-step 'sumo'
                try:
                    driven = car in env.physical_agents and not env.physical_released and car in env.driver.active()
                except AttributeError:
                    driven = False
                return moved if driven else 'sumo'
            self.carlog.motion = motion
            return result

        def step(self):
            env = self.env
            if stills is not None:
                stills.before_step(self, env, len(watch.t))  # a picture is made at the start of the fleet's advance
            started = time.perf_counter()
            env.physics_seconds = 0.
            states = super().step()
            wall = time.perf_counter() - started
            driven = dict(self.fleet.telemetry or {}) if self.fleet is not None else {}
            errors = list(getattr(env, 'shadow_errors', ()))
            self._measure(env, wall)                         # empties both
            if stills is not None:
                stills.after_step(self)
            try:
                watch.after_step(self, env, wall, driven, errors)    # raises learned_driver_run._Stopped at a stop
            finally:
                watch.watch_s.append(time.perf_counter() - started - wall)
            return states

        def close(self):                                     # safe to call twice: la_sandbox_check.check closes too
            if self.log_file is not None:
                self.log_file.close()
                self.log_file = None
            try:
                if not self.closed and 'env' in self.__dict__:
                    self.closed = True
                    super().close()
            finally:
                if self.fleet is not None:
                    fleet, self.fleet = self.fleet, None
                    fleet.close()

    box['classes'] = dict(env=LoopPhysicsEnv, graph=BodyGraph, fleet=LoopFleet, ideal=OffsetIdealFleet,
                          shadow=LoopShadow)
    return LoopPhysicsScene


def shut_down(box):
    """Close the scene (SUMO, the log files, the helper processes) and every fleet this process made, in whatever
    state the run left them. Returns the text of what went wrong while closing ('' if nothing)."""
    wrong = []
    closers = [getattr(box.get('scene'), 'close', None)] + [fleet.close for fleet in MADE]
    for close in closers:
        if close is None:
            continue
        try:
            close()
        except BaseException:
            wrong.append(traceback.format_exc())
    try:                                                     # a scene that failed half built can leave SUMO loaded
        import libsumo
        if libsumo.isLoaded():
            libsumo.close()
    except BaseException:
        pass
    return '\nclose: '.join([''] + wrong) if wrong else ''


def physics_cars(args, parser, table):
    """The names of the cars to drive through the fleet and how they were chosen; refuses before anything starts."""
    most = min(MAX_PHYSX, args.ours)
    if args.physics_cars:
        names = [name.strip() for name in args.physics_cars.split(',') if name.strip()]
        # one spelling a car: agent_05 is agent_5 to a reader and no car to the scene
        wrong = [name for name in names
                 if not re.fullmatch(r'agent_(0|[1-9]\d*)', name) or natural(name)[1] >= args.ours]
        if wrong or len(set(names)) != len(names) or not 1 <= len(names) <= most:
            parser.error(f'--physics-cars: 1 to {most} different names agent_0 ... agent_{args.ours - 1}'
                         + (f'; not {wrong}' if wrong else ''))
        if args.physics is not None and args.physics != len(names):
            parser.error(f'--physics {args.physics} with {len(names)} names in --physics-cars')
        return sorted(names, key=natural), 'named with --physics-cars'
    count = MAX_PHYSX if args.physics is None else args.physics
    if not 1 <= count <= most:
        parser.error(f'--physics: 1 to {most} (the physics server has {MAX_PHYSX} slots; --ours {args.ours})')
    if not args.choose_from:
        return [f'agent_{k}' for k in range(count)], f'the first {count} policy cars by name'
    from experiments import loop_physics_road_check as C
    if table is None:
        parser.error('--choose-from needs the road check table: run experiments/loop_physics_road_check.py first')
    runs = [saved_sumo_run(args, parser, name, '--choose-from') for name in args.choose_from]
    if len(runs) == 1:
        found = C.choose_cars(runs[0], count, table=table, road=args.road)
        clean, how = len(found['clean']), found['how']
    else:
        found = C.clean_in_all(runs, count, table=table, road=args.road)
        clean, how = found['clean_count'], '; '.join(found['how'])
    if clean < count:
        parser.error(f"--choose-from: {clean} policy cars stay off the road check's places in "
                     f"{' and '.join(args.choose_from)}, {count} asked for")
    return sorted(found['chosen'], key=natural), (
        f"loop_physics_road_check: {count} of the {clean} policy cars whose saved path in "
        f"{' and '.join(args.choose_from)} stays off the road check's places, those with the fewest watched places "
        f'first ({how})')


def saved_sumo_run(args, parser, name, option):
    """The folder of a saved plain SUMO loop run of this scene and seed, or a refusal: car names only mean the same
    cars in the same scene, and a run of this file (a code check or a PhysX run) is not a SUMO run."""
    run = Path(name) if Path(name).is_absolute() else ROOT / name
    summary = run / 'summary.json'
    if not (run / 'traces.npz').is_file() or not summary.is_file():
        parser.error(f'{option}: {run} is not a saved loop run (traces.npz, summary.json)')
    saved = json.loads(summary.read_text(encoding='utf-8'))
    if saved.get('kind') != SUMO_KIND:
        parser.error(f"{option}: {run} is not a plain SUMO loop run (its summary's kind is {saved.get('kind')!r}, "
                     f'not {SUMO_KIND!r})')
    if (saved.get('seed'), saved.get('total'), saved.get('policy')) != (args.seed, args.total, args.ours):
        parser.error(f"{option}: {run} is seed {saved.get('seed')} with {saved.get('total')} cars, "
                     f"{saved.get('policy')} policy cars; car names only mean the same cars in the same scene")
    return run


def code_check(args, parser, names):
    """What covers the SUMO side of a PhysX run before Isaac time is spent: the code check (`--controller ideal`,
    no Isaac) of the same seed, cars, driver and settings, at least as long, that ended without a stop or a
    failure. A PhysX run longer than CODE_CHECK_FREE_S must name one or waive it: every code check made while
    this file was built was 30 s or less, so a fault that only shows later (a route planned again, a way met
    twice) would otherwise first show under Isaac."""
    if args.controller == 'ideal':
        return None
    if not args.code_check:
        if args.seconds > CODE_CHECK_FREE_S and not args.without_code_check:
            parser.error(f'a PhysX run longer than {CODE_CHECK_FREE_S:g} s names its code check: first run the same '
                         'command with --controller ideal under another --name (SUMO only), then pass that folder '
                         'as --code-check; or pass --without-code-check and say so')
        return dict(run=None, waived=bool(args.without_code_check),
                    note=f'none named ({args.seconds:g} s; needed from {CODE_CHECK_FREE_S:g} s)')
    run = Path(args.code_check) if Path(args.code_check).is_absolute() else ROOT / args.code_check
    if not (run / 'result.json').is_file():
        parser.error(f'--code-check: {run} has no result.json')
    found = json.loads((run / 'result.json').read_text(encoding='utf-8'))
    net = lambda name: Path(name).name if name else None
    wrong = [] if found.get('controller') == 'ideal' else ['it is not a code check (--controller ideal)']
    for key, mine in (('seed', args.seed), ('total', args.total), ('ours', args.ours), ('physics_cars', list(names)),
                      ('road', args.road), ('occupancy', args.occupancy), ('at_crossings', args.at_crossings),
                      ('bias_start', args.bias_start)):
        if found.get(key) != mine:
            wrong.append(f'{key} is {found.get(key)!r} there and {mine!r} here')
    if net(found.get('network')) != net(args.network):
        wrong.append(f"the network is {net(found.get('network'))} there and {net(args.network)} here")
    if int(found.get('steps') or 0) < int(round(args.seconds * 10)):
        wrong.append(f"it drove {int(found.get('steps') or 0) / 10.:g} s, this run is {args.seconds:g} s")
    if found.get('failure') or found.get('stopped'):
        wrong.append(f"it did not run to its end (stopped: {found.get('stopped')!r}, failure: "
                     f"{'yes' if found.get('failure') else 'no'})")
    if wrong:
        parser.error(f'--code-check {run}: ' + '; '.join(wrong))
    route, odometer = found.get('route') or {}, found.get('odometer') or {}
    return dict(run=str(run), kind=found.get('kind'), simulated_s=found.get('simulated_s'),
                checks_hold=found.get('checks_hold'),
                shadow_over_1_mm=(found.get('shadow_path') or {}).get('over_1_mm'),
                way_twice_ahead_car_steps=route.get('way_twice_ahead_car_steps'),
                index_off_car_steps=route.get('index_off_car_steps'), index_jumps=route.get('index_jumps_count'),
                odometer_jumps=odometer.get('jumps_count'),
                crossing_exposures=(found.get('crossing_exposures') or {}).get('count'))


def rewrite_summary(out, kind, watch, who=None):
    """The scene check wrote summary.json and marks.jsonl as a SUMO run's: kind 'SUMO, kinematic', the scene's rule
    driver as the driver, and SUMO's step timed with the physics advance inside it. All three are put right in
    both files, after the check has returned. Safe to call twice."""
    path = out / 'summary.json'
    summary = json.loads(path.read_text(encoding='utf-8'))
    summary.setdefault('kind_as_written_by_la_sandbox_check', summary.get('kind'))
    summary['kind'] = kind
    if who:                                              # `driver` stays the scene's rule driver, as the check wrote it
        summary.update(drives=who.get('drives'), drove=who.get('drove'),
                       driver_note='`driver` is the scene\'s rule driver; `drives` and `drove` say who decided')
    summary['sumo_ms_note'] = ('sumo_ms (marks, marks.jsonl) is the time inside conn.simulationStep, which here '
                               'holds the fleet\'s advance of the PhysX cars and their shadows\' placement; '
                               'physics_ms is that part, sumo_alone_ms the rest. The scene check divides a mark\'s '
                               'clocks by the steps of the last minute, not by the mark\'s own steps: in a last '
                               'mark shorter than a minute sumo_ms_of_its_steps is sumo_ms put right and '
                               'sumo_alone_ms is taken from it')
    for k, mark in enumerate(summary.get('marks', ())):
        part = watch.physics_s[k * MINUTE_STEPS:(k + 1) * MINUTE_STEPS]
        mark['kind'] = kind
        if part and 'sumo_ms' in mark:
            divided = min(MINUTE_STEPS, k * MINUTE_STEPS + len(part))    # la_sandbox_check: len(step_s[-MARK_STEPS:])
            sumo_ms = mark['sumo_ms']
            if divided != len(part):
                sumo_ms = mark['sumo_ms_of_its_steps'] = round(mark['sumo_ms'] * divided / len(part), 1)
                mark['partial_minute'] = dict(steps=len(part), clocks_divided_by=divided)
            mark['physics_ms'] = round(sum(part) / len(part) * 1000., 1)
            mark['sumo_alone_ms'] = round(sumo_ms - mark['physics_ms'], 1)
    path.write_text(json.dumps(summary, indent=1), encoding='utf-8')
    with open(out / 'marks.jsonl', 'w', encoding='utf-8') as f:     # the same marks, so the file read alone says it
        for mark in summary.get('marks', ()):
            f.write(json.dumps(mark) + '\n')
    return summary


def kind_of(args, names, steps, isaac_started):
    """What moved the cars, for result.json, summary.json and every picture: never 'PhysX' for a run that drove no
    step."""
    if args.controller == 'ideal':
        kind = (f'CODE CHECK, not physics: exact commands, SUMO only; {len(names)} policy cars through the shadow '
                f'path, each pose {args.ideal_offset:g} m left of its path')
        return kind if steps else 'NO STEP DRIVEN. ' + kind
    if not steps:
        return (f'NO STEP DRIVEN, nothing here is physics: PhysX was to move {len(names)} policy cars; Isaac Sim was '
                + ('started' if isaac_started else 'not started'))
    return f'PhysX for {len(names)} policy cars, SUMO for every other car'


def server_readout(out, fleet):
    """What the loop's physics server wrote when it was closed (fleet-report.json, fleet-events.json): the road-height
    lookup it used, how often a lookup left a car's level DURING THE RUN, and every spawn's height hint and road
    height. The fleet's own `describe` holds the server's answer at start-up, where those counts are still 0."""
    folder = out / 'scene' / 'physics' / 'isaac'
    report, events = folder / 'fleet-report.json', folder / 'fleet-events.json'
    if not report.is_file():
        return dict(available=False, file=str(report),
                    why='not written: the server was not closed cleanly, never started, or this is a code check; '
                        'surface_off_level and surface_lookups of this run are NOT AVAILABLE')
    scene = json.loads(report.read_text(encoding='utf-8')).get('scene') or {}
    spawns = []
    if events.is_file():
        for event in json.loads(events.read_text(encoding='utf-8')).get('events', ()):
            if event.get('kind') == 'spawn':
                hint, road = event.get('height_hint'), event.get('road_height')
                spawns.append(dict(agent=event.get('agent'), time=event.get('time'), height_hint=hint, road_height=road,
                                   apart_m=None if None in (hint, road) else round(abs(hint - road), 4)))
    apart = [s['apart_m'] for s in spawns if s['apart_m'] is not None]
    off = scene.get('surface_off_level') or {}
    info = getattr(fleet, 'server_info', None) or {}
    return dict(available=True, file=str(report), python=info.get('python'),
                surface_lookup=scene.get('surface_lookup'), surface_lanes=scene.get('surface_lanes'),
                surface_lookup_check=scene.get('surface_lookup_check'), surface_off_level=off,
                surface_lookups=scene.get('surface_lookups'), rest_height_m=scene.get('rest_height_m'),
                spawns=len(spawns), spawns_without_a_height_hint=sum(s['height_hint'] is None for s in spawns),
                spawn_largest_hint_to_road_m=max(apart) if apart else None, spawn_heights=spawns,
                reads=dict(level_lookup_in_use=bool(scene.get('surface_lookup')),
                           no_lookup_left_a_cars_level=off.get('car_ticks') == 0,
                           every_spawn_had_a_height_hint=bool(spawns) and all(s['height_hint'] is not None
                                                                              for s in spawns)))


def sumo_figures(run, names, warm_up, steps):
    """The loop figures of a saved plain SUMO run of the same seed for the same groups of cars and the same span
    (after the warm-up, to this run's last step), to read this run's figures beside: 24 cars give ratios of small
    counts, and the guard count holds SUMO's realization flags. From the run's traces.npz and its car log."""
    import numpy as np
    from experiments import la_sandbox_check as K
    run, chosen = Path(run), set(names)
    data = np.load(run / 'traces.npz')
    ids = [str(i) for i in data['ids']]
    first = int(warm_up * 10)
    speed, accel = data['speed'][first:steps], data['accel'][first:steps]
    groups = dict(all_policy=[j for j, i in enumerate(ids) if i.startswith('agent_')],
                  physx=[j for j, i in enumerate(ids) if i in chosen],
                  kinematic_policy=[j for j, i in enumerate(ids) if i.startswith('agent_') and i not in chosen])
    guard = {who: dict(car_steps=0, guard=0, guard_not_flags=0) for who in groups}
    logs = sorted(run.glob('scene/scene-*/policy-cars.jsonl.gz'))
    if logs:
        with gzip.open(logs[-1], 'rt', encoding='utf-8') as f:
            for line in f:
                row = json.loads(line)
                if not warm_up < row['t'] <= steps / 10. + 1e-6:
                    continue
                changed, real = bool(row.get('override')), set(row.get('override_causes') or ()) - P.NOT_GUARD
                for who in ('all_policy', 'physx' if row['car'] in chosen else 'kinematic_policy'):
                    g = guard[who]
                    g['car_steps'] += 1
                    g['guard'] += changed
                    g['guard_not_flags'] += changed and bool(real)
    saved = json.loads((run / 'result.json').read_text(encoding='utf-8')) if (run / 'result.json').is_file() else {}
    out = dict(run=str(run), kind=SUMO_KIND, drove=saved.get('drove'), steps_compared=int(speed.shape[0]),
               span_s=[warm_up, round(min(steps, data['speed'].shape[0]) / 10., 1)],
               note='the same car names in a plain SUMO run of this seed: every car there is kinematic, the group '
                    'names only say which cars are meant')
    for who, columns in groups.items():
        cars = max(len(columns), 1)
        row = dict(cars=len(columns))
        if columns and speed.shape[0]:
            events = [len(K.runs(accel[:, j] <= K.HARD_BRAKE + 1e-6)) for j in columns]
            row.update(policy_mean_mph=round(float(speed[:, columns].mean()) * R.MPH, 2),
                       hard_brake_events=sum(events), hard_brake_events_a_car=round(sum(events) / cars, 3))
        if logs:
            row.update(guard[who], guard_steps_a_car=round(guard[who]['guard'] / cars, 2),
                       guard_steps_not_flags_a_car=round(guard[who]['guard_not_flags'] / cars, 2))
        out[who] = row
    return out


def described(fleet):
    try:
        return fleet.describe()
    except Exception as error:               # a server that never came up has nothing to describe
        return dict(kind=type(fleet).__name__, describe_failed=repr(error))


def who_drove(args, hook):
    return dict(drives='the network (the rule driver named is its teacher, asked beside it)' if args.network
                else 'the rule driver',
                drove=dict(network=args.network, cars='all', decisions=hook.count['decisions'] if hook else 0,
                           network_decisions=hook.count['network'] if hook else 0,
                           lane_differs=hook.count['lane_differs'] if hook else 0))


def fleet_at_start(fleet):
    """The fleet's own description: the server's answer when it STARTED. The two counts the server goes on filling
    are taken out of it, so that nobody reads their start-up zeros as the run's (they are under server_report)."""
    found = json.loads(json.dumps(described(fleet), default=str))
    scene = (found.get('server') or {}).get('scene') if isinstance(found.get('server'), dict) else None
    for key in ('surface_off_level', 'surface_lookups'):
        if isinstance(scene, dict) and key in scene:
            scene[key] = 'see server_report: this is the server\'s answer at start-up, before any car was driven'
    return found


def result_of(args, box, out, summary, failure, wall, kind, scene_summary):
    """result.json's content, from whatever the run left. `summary`: the scene check's summary.json as rewritten
    (None when there is none); `scene_summary`: how it came to be there or not."""
    import numpy as np
    watch, scene, hook = box['watch'], box.get('scene'), box.get('hook')
    names, ideal = box['physics'], args.controller == 'ideal'
    counts = dict(getattr(scene, 'counts', {}) or {})
    decisions, steps = max(counts.get('decisions', 0), 1), len(watch.t)
    env = getattr(scene, 'env', None)
    loop_state = getattr(env, '_loop', None) or {}
    figures = watch.figures() if watch.policy else {}
    everyone = figures.get('all_policy', {})
    step_ms = np.array(watch.step_s) * 1000. if steps else np.zeros(1)
    physics_ms = np.array(watch.physics_s) * 1000. if steps else np.zeros(1)
    result = dict(
        schema=SCHEMA, kind=kind, scene='loop', seed=args.seed, total=args.total, ours=args.ours,
        physics=len(names), physics_cars=names, physics_cars_chosen=box['chosen_how'], seconds=args.seconds,
        simulated_s=watch.t[-1] if steps else 0., steps=steps, controller=args.controller, road=args.road,
        road_files=box['road'], occupancy=args.occupancy, workers=args.workers, bias_start=args.bias_start,
        ideal_offset_m=args.ideal_offset if ideal else None, at_crossings=args.at_crossings,
        stop_at_bad_place=args.stop_at_bad_place, stop_margin_m=args.stop_margin, keep_going=args.keep_going,
        driver=getattr(scene, 'driver_name', None), network=args.network, built=box.get('built'),
        drives=who_drove(args, hook)['drives'],
        stopped=watch.stopped, stop_detail=watch.stop_detail, failure=failure,
        marks=MARKS, never_driven_in_physx_before=NEVER_IN_PHYSX, code_check=box.get('code_check'),
        outside_the_sumo_goal=(f'the wall time is in {COST_FILE}, not cost.json: the SUMO goal\'s cost table '
                               '(experiments/learned_driver_run.cost_table) sums every cost.json under '
                               'outputs/learned-driver, so this run is not in it. The ramp physics runs and the '
                               'dbg-* folders made while this file was built wrote cost.json and are in that table'),
        priority='below normal, set before the scene is built (as the ramp physics runs); a process started by a '
                 'below-normal process starts below normal on Windows (checked with a child Python process, also '
                 'through cmd /c; the Isaac server\'s own priority is not read)',
        collisions=watch.contacts.events if watch.contacts else None,
        collision_rule=('a contact is listed and the run goes on (the SUMO goal\'s stop rule is not applied)'
                        if args.keep_going else 'a contact of a network car ends the run'),
        fleet=fleet_at_start(MADE[-1]) if MADE else None,
        server_report=server_readout(out, MADE[-1] if MADE else None),
        # the loop's figures for all 80 policy cars (the judged set), named as learned_driver_run.loop names them
        policy_mean_mph=everyone.get('policy_mean_mph'), guard_steps_a_car=everyone.get('guard_steps_a_car'),
        guard_steps_not_flags_a_car=everyone.get('guard_steps_not_flags_a_car'),
        safety_guard_steps_a_car=everyone.get('safety_guard_steps_a_car'),
        hard_brake_events_a_car=everyone.get('hard_brake_events_a_car'),
        all_policy_cars=everyone, physx_cars=figures.get('physx'),
        kinematic_policy_cars=figures.get('kinematic_policy'),
        warm_up_s=args.warm_up, guard_note=GUARD_NOTE,
        figures_note=f'policy_mean_mph, the guard figures, hard_brake_events_a_car and the three groups of cars: '
                     f'after the first {args.warm_up:g} s; all_policy_cars is judged, physx_cars is descriptive (24 '
                     f'cars at most). {WHOLE_RUN}',
        beside_sumo=box.get('beside'),
        physics_counts=counts, flag_share=round(counts.get('flags', 0) / decisions, 5),
        stalled_share=round(counts.get('stalls', 0) / decisions, 5),
        after_warm_up=watch.after_warm_up(counts),
        by_place=watch.by_place(counts.get('flags', 0)),
        chassis_height=watch.chassis_height(),
        stills=None if box.get('stills') is None else dict(
            kind=STILL_KIND, run_kind=kind, asked=len(box['stills'].views), shots=box['stills'].shots,
            made=sum(1 for shot in box['stills'].shots if shot.get('file')),
            labelled_copies=str(out / 'stills'), not_done=box.get('stills_not_done') or None,
            note='pass on the labelled copies only: each carries the run\'s kind and how many cars are drawn'),
        shadow_path=dict(watch.shadow, physx_cars=len(names), car_decisions_expected=len(names) * steps,
                         every_car_every_step=bool(steps) and watch.shadow['least_cars_a_step'] == len(names),
                         largest_m=round(watch.shadow['largest_m'], 6),
                         over_tolerance_in_physics_counts=counts.get('shadow_over_tolerance')),
        odometer=dict(clamps=counts.get('odometer_clamps', 0),
                      largest_held_drop_m=counts.get('odometer_clamp_max_m', 0.), held_up_to_m=box.get('clamp_m'),
                      jumps=watch.odometer_jumps[:40], jumps_count=len(watch.odometer_jumps),
                      shadow_holds=counts.get('shadow_holds', 0)),
        route=dict(watch.route, index_jumps=watch.route_jumps[:40], index_jumps_count=len(watch.route_jumps)),
        crossing_exposures=dict(count=len(watch.exposures), handling=args.at_crossings,
                                placed_by_lane_name=sum(e['placed'] != 'as SUMO maps it' for e in watch.exposures),
                                cars=sorted({e['car'] for e in watch.exposures}, key=natural),
                                on_another_level=sum(e['another_level'] for e in watch.exposures),
                                first_on_another_level=[e for e in watch.exposures if e['another_level']][:40],
                                first=watch.exposures[:40], checked_placements=watch.route['placements'],
                                what='placements of a PhysX car\'s shadow within half a lane\'s width (and '
                                     f'{EXPOSURE_MARGIN_M:g} m) of a lane of another way of its route: there SUMO, '
                                     'asked with the route bit, puts the car on that way (measured, module text)'),
        physx_lane_changes=dict(requests=watch.lane_requests, observed=watch.lane_changes,
                                note='a lane change of a PhysX car at a split or on a junction lane is unhandled '
                                     '(traffic/physical_drive.py); such a car\'s result is unverified'),
        guard_stretches=dict(entries=watch.guard_entries, entries_count=len(watch.guard_entries),
                             car_steps=sum(m['car_steps'] for m in watch.guard_minutes),
                             per_minute=watch.guard_minutes,
                             counted_by_the_environment={
                                 k: loop_state.get(k)
                                 for k in ('physics_guard_entries', 'physics_guard_decisions', 'guarded')},
                             note='PhysX cars are driven by the policy here; SUMO drives a kinematic policy car'),
        bad_place_entries=watch.bad_entries,
        bad_places=dict(table=box['table_path'], road=args.road, starts_near_one=watch.start_places,
                        margin_m=args.stop_margin, stretch_starts_before_fault_m=box['table']['margins']['before_m']),
        off_lane_centre=dict(watch.off_centre, limit_m=OFF_CENTRE_M, note='outside a lane change',
                             every_car_step_m=None if not watch.side else dict(
                                 n=len(watch.side), p50=round(float(np.percentile(watch.side, 50)), 4),
                                 p90=round(float(np.percentile(watch.side, 90)), 4),
                                 most=round(float(max(watch.side)), 4))),
        clearance=watch.clearance() if watch.policy else None,
        step=dict(step_ms=dict(mean=round(float(step_ms.mean()), 1), p50=round(float(np.percentile(step_ms, 50)), 1),
                               p95=round(float(np.percentile(step_ms, 95)), 1), most=round(float(step_ms.max()), 1)),
                  physics_ms_mean=round(float(physics_ms.mean()), 1),
                  this_runners_checks_ms_mean=round(sum(watch.watch_s) / max(len(watch.watch_s), 1) * 1000., 1),
                  of_real_time=round(100. / float(step_ms.mean()), 2) if steps else None,
                  note='physics_ms: the fleet\'s advance and the shadows\' placement, inside SUMO\'s step'),
        loop={k: v for k, v in loop_state.items() if isinstance(v, int) and not isinstance(v, bool)},
        setup_s=None if box.get('setup_s') is None else round(box['setup_s'], 1), wall_s=round(wall, 1),
        drove=who_drove(args, hook)['drove'], scene_summary=scene_summary)
    if summary is None:
        result.update(checks=None, checks_hold=None)
        return result
    data = np.load(out / 'traces.npz')
    ids = [str(i) for i in data['ids']]
    mine, first = np.array([i.startswith('agent_') for i in ids]), int(args.warm_up * 10)
    speed, accel = data['speed'][first:], data['accel'][first:]
    policy = summary['per_car']['policy']
    result.update(checks={name: c['holds'] for name, c in summary['checks'].items()}, checks_hold=summary['holds'],
                  checks_found={name: c['found'] for name, c in summary['checks'].items()},
                  contacts=len(summary['contacts']), of_real_time=summary['of_real_time'],
                  per_car={k: policy[k] for k in ('median_gap_s', 'least_gap_s', 'merges', 'merge_mph',
                                                  'slowest_merge_mph', 'lane_changes', 'gaps_under_half_s',
                                                  'longest_stand_s')})
    if speed.shape[0]:                                   # learned_driver_run.loop's arithmetic on the check's traces
        from experiments import la_sandbox_check as K
        events = [len(K.runs(accel[:, j] <= K.HARD_BRAKE + 1e-6)) for j in np.flatnonzero(mine)]
        from_check = dict(policy_mean_mph=round(float(speed[:, mine].mean()) * R.MPH, 2),
                          hard_brake_events_a_car=round(sum(events) / max(int(mine.sum()), 1), 3))
        result.update(sumo_mean_mph=round(float(speed[:, ~mine].mean()) * R.MPH, 2),
                      agrees_with_the_scene_check=all(result[k] == v for k, v in from_check.items()),
                      from_the_scene_check=from_check)
    return result


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seed', type=int, required=True)
    p.add_argument('--name', required=True, help='run folder under outputs/learned-driver; starts with physics-loop/')
    p.add_argument('--network', help='a fitted network (.npz); without it the rule driver drives')
    p.add_argument('--seconds', type=float, default=180.)
    p.add_argument('--total', type=int, default=2000)
    p.add_argument('--ours', type=int, default=80)
    p.add_argument('--physics', type=int,
                   help=f'policy cars through the fleet, 1 to {MAX_PHYSX} (default {MAX_PHYSX}): the first N by name, '
                        'or the N chosen with --choose-from')
    p.add_argument('--physics-cars', help='the cars through the fleet by name: agent_0,agent_3,...')
    p.add_argument('--choose-from', metavar='RUN_DIR', nargs='+',
                   help='saved SUMO loop runs of this seed (one, or the rule run and the network run): take the '
                        "--physics N cars whose path stays off the road check's places in every one "
                        '(experiments/loop_physics_road_check.choose_cars, clean_in_all)')
    p.add_argument('--controller', default='c3', choices=('c3', 'ideal'),
                   help="'ideal': exact commands, no Isaac (a CODE CHECK, not physics)")
    p.add_argument('--road', default='smooth', choices=('smooth', 'model'),
                   help='the road the physics server loads: rounded at the four ramps (default), or as built')
    p.add_argument('--occupancy', default='body', choices=('body', 'measured'))
    p.add_argument('--workers', type=int, default=0, help='helper processes of the scene; body occupancy needs 0')
    p.add_argument('--bias-start', default='carry', choices=('zero', 'carry'))
    p.add_argument('--ideal-offset', type=float, default=IDEAL_OFFSET_M,
                   help="with --controller ideal: metres each pose is put left of its path (default 0.03)")
    p.add_argument('--at-crossings', default='own-lane', choices=('own-lane', 'stop', 'leave'),
                   help="where SUMO would put a PhysX car's shadow on another way of its route (a road passing over "
                        "or under): 'own-lane' (default) places it by the name of its own lane; 'stop' does that once "
                        "and ends the run; 'leave' leaves it to SUMO (code checks only)")
    p.add_argument('--stop-at-bad-place', action=argparse.BooleanOptionalAction, default=None,
                   help="end the run before a PhysX car reaches a place of the road check (default: on with c3, off "
                        'with ideal)')
    p.add_argument('--stop-margin', type=float, default=STOP_MARGIN_M,
                   help='metres before a listed stretch at which the run ends (default 15)')
    p.add_argument('--road-check', help='the road check table (default: the one experiments/loop_physics_road_check.py '
                                        'writes)')
    p.add_argument('--warm-up', type=float, default=R.WARM_UP_S,
                   help='seconds left out of the figures (default 30, as the SUMO loop; the marks are read at 30 on '
                        'the 180 s runs). Less than --seconds: a 30 s run needs --warm-up 10 or so')
    p.add_argument('--still', action='append', metavar='T:NAME[:CAR[:BEHIND:HEIGHT:AHEAD:SIDE]]',
                   help='a picture from the physics server at T seconds, from behind CAR (a PhysX car; default the '
                        'first). PhysX runs only: a code check draws nothing')
    p.add_argument('--still-seq', action='append', metavar='START:END:EVERY:NAME[:CAR[:BEHIND:HEIGHT:AHEAD:SIDE]]',
                   help='pictures from START to END seconds every EVERY seconds (0.1: every decision, 10 a second)')
    p.add_argument('--still-fixed', action='append', metavar='START:END:EVERY:NAME:EX:EY:EZ:TX:TY:TZ',
                   help='the same from a fixed camera at EX,EY,EZ looking at TX,TY,TZ (the model\'s metres)')
    p.add_argument('--beside', metavar='RUN_DIR', nargs='+',
                   help='saved plain SUMO loop runs of this seed whose figures for the same cars go into result.json '
                        '(default: the --choose-from runs)')
    p.add_argument('--code-check', metavar='RUN_DIR',
                   help=f'the code check (--controller ideal) of this same run; a PhysX run longer than '
                        f'{CODE_CHECK_FREE_S:g} s is refused without it')
    p.add_argument('--without-code-check', action='store_true', help='run PhysX without a code check of this run')
    p.add_argument('--start-timeout', type=float, default=START_TIMEOUT_S,
                   help='seconds Isaac Sim may take to connect (default 900)')
    p.add_argument('--keep-going', action='store_true',
                   help='a contact of a network car is listed and the run goes on (use it for this test)')
    p.add_argument('--no-samples', action='store_true', help="do not keep the decisions' samples (samples.npz)")
    args = p.parse_args(argv)
    # everything that can be refused is refused here, before SUMO or Isaac Sim is started
    if args.stop_at_bad_place is None:
        args.stop_at_bad_place = args.controller != 'ideal'
    if not args.name.replace('\\', '/').startswith('physics-loop/'):
        p.error('--name: a folder under physics-loop/')
    out, home = (R.OUT / args.name).resolve(), (R.OUT / 'physics-loop').resolve()
    if out == home or not out.is_relative_to(home):      # physics-loop/../.. starts right and ends elsewhere
        p.error(f'--name: {out} is not a folder inside {home}')
    if args.occupancy == 'body' and args.workers:
        p.error('--occupancy body needs --workers 0: the helper processes build a plain lane graph')
    if args.network and not (Path(args.network) if Path(args.network).is_absolute() else ROOT / args.network).is_file():
        p.error(f'--network: {args.network} is not a file')
    if not 0. < args.seconds or args.stop_margin < 0. or args.start_timeout <= 0.:
        p.error('--seconds, --stop-margin and --start-timeout: positive')
    if not 0. <= args.warm_up < args.seconds:
        p.error(f'--warm-up {args.warm_up:g}: from 0 to less than --seconds ({args.seconds:g}). The speed, guard and '
                'hard-braking figures leave the warm-up out, so a run no longer than it has none: run a 30 s check '
                'with --warm-up 10 (the marks are read at 30 s on the 180 s runs)')
    if args.controller != 'ideal' and args.at_crossings == 'leave':
        p.error("--at-crossings leave is for code checks: under PhysX a shadow on the wrong road loses the run")
    from experiments import loop_physics_road_check as C
    table_path = Path(args.road_check) if args.road_check else ROOT / C.OUT
    table = C.load(table_path) if table_path.is_file() else None
    names, how = physics_cars(args, p, table)            # what can be refused without the table is refused first
    if table is None:
        p.error(f'{table_path} is missing: run experiments/loop_physics_road_check.py first')
    views = still_views(args, p, names, int(round(args.seconds * 10)))
    beside = [saved_sumo_run(args, p, name, '--beside') for name in args.beside or args.choose_from or ()]
    checked = code_check(args, p, names)
    if out.exists():
        p.error('use a fresh run folder')
    os.chdir(ROOT)
    R.low_priority()
    import traffic.la_sandbox as M
    import traffic.live_physics as LP
    from experiments import la_sandbox_check as K
    from traffic import loop_physics_road as RD
    from traffic.loop_surface import WayHeights
    model, manifest = RD.road_files(args.road)
    lanegraph = ROOT / json.loads(Path(manifest).read_text(encoding='utf-8'))['lanegraph']
    out.mkdir(parents=True)
    LP.BIAS_START = args.bias_start
    started = time.perf_counter()
    box = dict(started=started, physics=names, chosen_how=how, table=table, table_path=str(table_path),
               heights=WayHeights(lanegraph), clamp_m=LP.ODOMETER_CLAMP_M, code_check=checked,
               road=dict(road_model=str(model), surface_manifest=str(manifest), lanegraph=str(lanegraph)))
    box['watch'] = Watch(args, names, table, heights=box['heights'],
                         levels=(WayHeights(ROOT / C.LANE_GRAPH), WayHeights(ROOT / C.LANE_GRAPH_ROUNDED)))
    box['stills'] = Stills(views, box['heights']) if views else None
    print(f'{len(names)} cars through the fleet ({how}): {" ".join(names)}', flush=True)
    if views:
        print(f'{len(views)} stills asked for' + (': a code check draws none, the requests are only counted'
                                                   if args.controller == 'ideal' else ''), flush=True)
    summary = failure = None
    original, M.Sandbox = M.Sandbox, scene_class(args, box)
    try:
        summary = K.check(out, total=args.total, ours=args.ours, seed=args.seed, minutes=args.seconds / 60.,
                          workers=args.workers, pictures=False, log=lambda text: print(text, flush=True))
    except R._Stopped:
        print(f"stopped: {box['watch'].stopped} {json.dumps(box['watch'].stop_detail)}", flush=True)
    except BaseException:                    # reported; SUMO and the fleet are still closed below
        failure = traceback.format_exc()
        print(failure, flush=True)
    finally:
        M.Sandbox = original
        if box.get('hook') is not None:
            box['hook'].release()
        closing = shut_down(box)
        if closing:
            failure = (failure or '') + closing
    wall = time.perf_counter() - started
    if failure:
        for log in sorted(out.glob('scene/physics/isaac-server.log')):
            print(f'--- last lines of {log}', *log.read_text(encoding='utf-8', errors='replace').splitlines()[-25:],
                  sep='\n', flush=True)
    watch = box['watch']
    kind = kind_of(args, names, len(watch.t), any(getattr(fleet, 'process', None) is not None for fleet in MADE))
    # the scene check's own files first, in their own try: they say 'SUMO, kinematic' until they are rewritten, and
    # must not be left so because something else fails. A summary on disk that the check did not return (it wrote
    # the file and then failed, as when closing the fleet raises) is read from there
    scene_summary = 'not written: the scene check did not finish (stopped or failed)'
    if (out / 'summary.json').is_file():
        scene_summary = ('written by the scene check' if summary is not None else
                         'read from summary.json on disk: the scene check wrote it and then failed before returning')
        try:
            summary = rewrite_summary(out, kind, watch, who_drove(args, box.get('hook')))
        except BaseException:
            summary, scene_summary = None, 'summary.json is on disk but could not be rewritten: its kind may still ' \
                                           f'say {SUMO_KIND!r}'
            failure = (failure or '') + '\nsummary: ' + traceback.format_exc()
            print(failure, flush=True)
    if box.get('stills') is not None:
        try:
            driver = f'the network {Path(args.network).name}' if args.network else 'the rule driver'
            box['stills_not_done'] = label_stills(out, box['stills'].shots, [
                f'LA loop (la-sandbox), seed {args.seed}, {args.total} cars, {args.ours} policy cars; {driver} decides',
                f'{kind}. Vehicle model: the {len(names)} PhysX policy cars.'])
        except BaseException:
            box['stills_not_done'] = 'the labelled copies failed: ' + traceback.format_exc()
    for run in beside:
        try:
            box.setdefault('beside', []).append(sumo_figures(run, names, args.warm_up, len(watch.t)))
        except BaseException:
            box.setdefault('beside', []).append(dict(run=str(run), failed=traceback.format_exc()))
    try:
        result = result_of(args, box, out, summary, failure, wall, kind, scene_summary)
    except BaseException:                    # the result is written whatever went wrong while putting it together
        failure = (failure or '') + '\nresult: ' + traceback.format_exc()
        print(failure, flush=True)
        result = dict(schema=SCHEMA, kind=kind, seed=args.seed, physics_cars=names, stopped=watch.stopped,
                      stop_detail=watch.stop_detail, failure=failure, steps=len(watch.t), wall_s=round(wall, 1),
                      scene_summary=scene_summary)
    (out / 'result.json').write_text(json.dumps(result, indent=1, default=str), encoding='utf-8')
    (out / COST_FILE).write_text(json.dumps(dict(
        wall_s=round(wall, 1), command=sys.argv[1:],
        note='not cost.json: outside the SUMO goal, whose cost table sums every cost.json')), encoding='utf-8')
    try:
        if box['watch'].policy:
            box['watch'].save(out / 'policy-traces.npz')
        if box.get('hook') is not None and box['hook'].keep:
            box['hook'].save(out / 'samples.npz')
    except BaseException:
        print(traceback.format_exc(), flush=True)
    short = ('failure', 'collisions', 'physx_lane_changes', 'guard_stretches', 'clearance', 'bad_place_entries',
             'crossing_exposures', 'per_car', 'route', 'odometer', 'checks_found', 'physics_cars', 'road_files',
             'fleet', 'server_report', 'beside_sumo', 'stills', 'marks', 'guard_note', 'figures_note', 'by_place',
             'outside_the_sumo_goal', 'priority', 'never_driven_in_physx_before')
    print(json.dumps({k: v for k, v in result.items() if k not in short}, default=str))
    return 1 if failure else 0


if __name__ == '__main__':
    raise SystemExit(main())
