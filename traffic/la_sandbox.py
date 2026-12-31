"""One simulation of the whole LA model, with the cooperative driver's cars all over it (December 8, 2026).

The user: "work until we have a whole singular simulation that acts like a sandbox where users can fly around to
view. there should be policy cars all around the scene and they shouldn't despawn. since it's a large loop the
vehicles should just be circulating without being removed/added".

Until now the live scene was two SUMO runs drawn as one (traffic/la_live.LaPolicyLoop): the policy drove 24 cars on
one cut corridor of about 880 m, whose cars were taken off at its end and put back at its start, and every other
car of the model was SUMO's in a second run. This module is one run:

- **One network, one SUMO process.** The whole model (traffic/la_loop_network, 149 ways, 341 lanes, its four
  simulation loops included). Every car is placed once, before the first step. No car is added or removed after
  that: a car whose route is about to run out gets more road, as on the SUMO-only whole-model scene.
- **The policy's cars are the benchmark's.** The environment is the benchmark's class chain (HivemindEnv, through
  LiveLoopEnv) built on the whole network, and its `step` runs for every policy car: its acceleration guard, its
  lane-change rule and its lane-change maneuvers are the ones the corridor runs use. The driver is the corridor
  scene's (traffic/live_loop.ZIPPER_DRIVER) and decides for every policy car each 0.1 s. Neither is edited.
- **What differs from a corridor run, and why.**
  * More than 24 policy cars. The environment's per-car code does not depend on the count; only its joint `state`
    vector (the learned critic's input) has 24 slots, and no rule driver reads it.
  * Lane names. The environment's lane graph tells through lanes from ramps by the corridor's edge names (sb1...,
    mlk_on). `SandboxGraph` names lanes by their index on their way, and knows the neighbouring junction lanes of
    every way, not only of 'sb' ways.
  * Yield entries. As on the live corridors (traffic/la_live.declare_ramp_entries): the lanes that give way are read
    from a copy of the network whose merge nodes are priority nodes, since SUMO compiles a zipper node's links
    without a minor side.
  * Routes. A policy car follows its own lane: at a split it takes a way its lane leads to (at random when there
    are two). It has no destination on a loop, so it never needs a lane change to reach one; it changes lane when
    the driver chooses to. SUMO's cars are routed at random over the circulating ways and change lanes by SUMO's
    own model, as on the SUMO-only scene.
  * Lanes the policy's cars keep off. 47 of the model's 296 circulating lanes lead, by their own links, only to an
    exit off the model (`SandboxGraph.going_on`): the right lane of two loops, and on-ramps that feed an exit-only
    lane which ends 110 m later. The environment allows a lane change only with 1.5 s gaps and a target lane that
    keeps its place for the whole manoeuvre, which cannot be met in 110 m: in the first 10-minute run a policy car
    stopped at such a lane's end and stood there for the rest of the run, and another touched a SUMO car in the
    same weave. So the policy's cars start on the other 249 lanes and their routes keep to them; a car that changes
    into one of the 47 is routed back at once. 4 of the 16 give-way lanes on circulating ways lie on those ramps
    and see no policy car. SUMO's cars use every lane.
  * What a policy car is told about. On a corridor it is told about every car of the corridor (about 900 m of
    road). Here: the cars within FOCUS_M (600 m, straight line) of it. That is not the same thing in every case:
    the environment's merge target looks at cars on the other road at the same distance before a give-way lane,
    however far ahead that lane is, and on the whole model a car has one somewhere on its route most of the time.
    Measured at 600 cars, 120 of them the policy's: 2 cars' commands differed (0.1 m/s^2) within 0.3 s against a
    run that goes through every car (which takes about 2.5 s a step); with every car in view the two runs are the
    same car for car (tests/test_la_sandbox.py).
  * The funnel, connected in lane order. The model's lead road onto its south-west loop (node n129) funnels two
    4-lane roads into 5 lanes over 62 m, and by the model's lane links three pairs of paths cross there. The
    benchmark's roads only merge, and neither the environment nor the driver sees a car on a crossing path (a
    policy car and a SUMO car touched there in the first whole-model run). Handing a policy car to SUMO for that
    stretch kept the cars apart but not moving: in a 10-minute run at 600 cars the junction locked up after 3
    minutes, each side waiting for the other, and 86 cars stood for more than 30 s by the end. So the sandbox
    drives on its own copy of the network (`sandbox_network`): the live network's lanes, with those eight links in
    lane order from right to left (FUNNEL), so the two roads merge and nothing crosses. Same seed afterwards: no
    car stood 30 s at any minute mark in 10 minutes, and every car drove at least 10.1 km. The live scene's
    network is not changed, and neither is the 3D model: at the funnel the cars are drawn where SUMO's junction
    lanes run. `SandboxEnv._guard` is kept for a network that has a crossing (the live one); on the sandbox's
    network it has no lane to act on.
  * A contact does not end the scene. The environment ends every car's episode when two cars touch; here the cars
    stay under the policy and the contact is counted (`SandboxEnv.step`).
  * No episode, so no episode report. The environment keeps a row per car per step for the report it writes at an
    episode's end (0.7 MB a step at 600 cars, and a step that got slower by the minute). The scene has no end:
    the rows are cut back every 5 s (`SandboxEnv.trim`), a merge trip's record is closed 30 s after the merge is
    complete, and the per-car log (traffic/live_carlog) stops its lines after 30 minutes while its counts go on.
  * No merge results are claimed from this run: it is a scene to look at. The merge measurements are the corridor
    runs' (documentation/merge-slowdowns-v01.md).
- **Speed.** The environment's step was written for a corridor of 24 policy cars and searches every car of the
  scene several times over for each of them. Here a step's states carry a grid (`_States`), a car's flow context,
  gap plan and lane neighbours are worked out once per step, in helper processes (`_Helpers`), and the reports the
  scene does not keep are not copied or written out (`_install`). None of this changes a command: the same
  functions run on the same states. Measured on this workstation at 600 cars, 120 of them the policy's: about
  2.5 s a step going through every car, 0.13 s now; about 90 policy cars run in real time (a step is 0.1 s of
  traffic), more run slower than real time.

To look at it (the camera is flown with the mouse and W/A/S/D, scripts/free_camera.py):

    C:\\isaacsim\\python.bat scripts/live_isaac_viewer.py --scene la-sandbox --launch-server --view free --out OUT

Everything here is a kinematic SUMO simulation, not physics.
"""
from __future__ import annotations

import hashlib
import json
import math
from copy import deepcopy
import os
import random
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from environments.highway_environment_v05 import ContinuousMotionLaneGraph
from traffic.highway_v05_demand import CAP, DemandManifest, LENGTH, PROFILES
from traffic.la_live import NETWORK_DIR, START_AHEAD_M, START_END_M, START_GAP_M, START_SPEED, on_model_road
from traffic.lane_sections import along_lane_sections
from traffic.la_loop_network import build, extend_route
from traffic.live_loop import CONTROL, LA_ROW, LIVE_MERGE_PROFILES, LiveLoop, LiveLoopEnv, ZIPPER_DRIVER, \
    _OpenLedger, cache_lane_graph, forget, vehicle_types

SCHEMA = 'la_sandbox_v01'
SANDBOX_DIR = 'outputs/live-loop/la-sandbox-net-04'      # the live network with the funnel's paths uncrossed, no lane
#   changes inside the junctions of NO_CHANGE_FROM and the posted speed limits of SPEED_LIMITS.
#   net-03: the same without the speed limits (65 / 45 mph everywhere); net-02: lane changes closed at n104 only;
#   net-01: none. Cells on different networks are not to be paired.
# The lead road onto the south-west loop funnels two 4-lane roads into one of 5 lanes over 62 m (node n129): way
# 9000000013 comes in on the right, 9000000014 on the left. The model's lane links send 13's lanes to lanes 0-3 and
# 14's to lanes 1-4, so 14's right lanes cross 13's left lanes. In SUMO that junction locked up: with 600 cars a
# queue of 6 to 40 cars stood on 14's right lane for minutes with open road ahead, each side waiting for the other
# (December 9, 2026). Here the eight lanes keep their order from right to left, so no two paths cross: lane of
# 9000000012 that each lane of the two roads leads to.
FUNNEL = {'w9000000013': (0, 1, 1, 2), 'w9000000014': (2, 3, 3, 4)}
FUNNEL_INTO = 'w9000000012'
# Junction n104 (I-10 eastbound, the exit towards the San Pedro connector): the right lane of way 25448113 leads both
# to the exit (:n104_0_0) and straight on (:n104_1_0), and those two paths start at the same point and overlap for
# most of their 27 m. Every collision between SUMO's own cars in this scene was there (88 of 88 in eight 60-minute
# runs, 1,000 and 1,400 cars, both driver sets; all at 0 to 3 m/s). Cause, read from the trajectories (1,400 plain
# cars, baseline-v3, seed 2, 752.0 s): the exit queue stands back into the junction; a car standing on the middle
# through path changes lane inside the junction onto the right through path, where a car of the exit queue already
# stands on the overlapping exit path. SUMO's lane change checks only the lane changed into, not the path that
# shares its start. Here no car may change lane inside this junction (it is 27 m; cars change before or after it).
# Measured, same seed, 30 minutes: 18 collisions before, 0 after; goals completed 3,349 and 3,380. Also tried and
# not kept: the right lane as an exit-only lane (0 collisions too, but it takes a through lane away).
# December 12: the same at junction n128 (the loop's split, way 9000000007 onto 9000000010 / 9000000011): 4 side
# collisions in three 40-minute runs of 2,000 cars at 80% share, all in arms with rerouting (they load this split),
# none at 1,400 cars. Each time a car nearly standing on :n128_0_1 made a speed-gain change inside the junction onto
# :n128_0_2, which starts at the same point as :n128_3_0 where a car of the other branch was. So the rule now holds at
# every junction of this shape: one lane of the way in leads onto two ways out and a branch has more than one lane
# (ten junctions; tests/test_la_sandbox.py checks the built network has no other). The junctions are 20 to 35 m long.
NO_CHANGE_FROM = ('w25448113',      # n104
                  'w9000000007',    # n128
                  'w9000000001',    # n121, the other loop's split, same layout as n128
                  'w1119801766', 'w27767428', 'w969805084',                    # n59, n94, n92
                  'w1343737681', 'w519326495', 'w866658576', 'w970050655')     # n63, n14, n50, n102
NO_CHANGE_CONNECTIONS = 45
# December 13: that rule stops a change that STARTS inside the junction. SUMO runs here with
# --lanechange.duration 3.0: a car crosses the lane line about 1.4 s after its change starts and nothing checks it
# again, so a change begun on the last metres of the way in still ends inside the junction (about 500 of 38,000
# changes in a 40-minute run of 2,000 cars; one side collision of that kind inside n92 in about 75 dense runs, in
# v5-cap-cast). The user: "id rather try to fix tn". So a car on one of these ways is held in its lane once it is
# within JUNCTION_HOLD_S seconds (at its speed) plus JUNCTION_HOLD_M of the way's end: a lane-keeping request to
# SUMO for the next steps, which SUMO's own lane-change model yields to. The network file is unchanged (the map
# stays net-04). HIVEMIND_JUNCTION_HOLD=0 in the environment turns it off, to reproduce runs from before.
JUNCTION_HOLD = os.environ.get('HIVEMIND_JUNCTION_HOLD', '1') != '0'
JUNCTION_HOLD_S, JUNCTION_HOLD_M, JUNCTION_HOLD_KEEP_S = 1.7, 5., .3
# Posted speed limits (the user, December 12, 2026, after the road audit, project file
# i10-lane-drop/road-layout-audit-v01.md: "sure, just make sure it doesn't add like crazy traffic buildup").
# Until net-04 every mainline way was 65 mph and every ramp and connector 45 mph.
#   55 mph  CA 110 (Harbor Freeway) and the I-10 express lanes: OpenStreetMap's maxspeed on 25 of these ways; the few
#           pieces of the same two roads that carry no tag get the road's limit too. I-10 itself and I-110 south of
#           the interchange (w1528876153) stay 65 mph, as tagged.
#   ramps   OpenStreetMap tags almost none (one 30 mph advisory at exit 21), so a ramp's limit is the speed its
#           tightest curve allows: v = sqrt(2.5 m/s^2 * R), R the smallest radius through three points 25 m apart
#           along the way's line, rounded down to 5 mph, never under 25 mph and never over the 45 mph it had.
#           2.5 m/s^2 is about the side friction plus superelevation highway design allows at 30 mph. By that rule
#           the San Pedro connector (w148356688, R = 178 m) and 60 other ramp ways keep 45 mph.
#   The loops that close the model (w9000000...) are not real roads and keep 65 mph.
# Measured before and after: documentation/posted-limits-v01.md.
MPH = .44704
UNLIMITED_EDGES = 'edges-before-limits.edg.xml'
SPEED_LIMITS_MPH = {
    55: (
    'w1013054037', 'w113403566', 'w113403568', 'w113403570', 'w11340357200', 'w11340357201', 'w113403573',
    'w113403574', 'w113403575', 'w113403576', 'w113403577', 'w121941957', 'w124165201', 'w124165214',
    'w148238652', 'w148238656', 'w148249774', 'w148249776', 'w148252661', 'w148252682', 'w148252691',
    'w229633966', 'w229633967', 'w24849554', 'w25448110', 'w48118014', 'w51538573', 'w866658576',
    ),
    40: (
    'w11988242700', 'w148356733', 'w148356783', 'w27767422', 'w27767428', 'w386112881', 'w783516709',
    'w783516710',
    ),
    35: (
    'w148356684', 'w148356719', 'w148356743', 'w148356776', 'w25448202', 'w25448293', 'w27767404', 'w674641353',
    ),
    30: (
    'w113403563', 'w119882426', 'w148356685', 'w386112912', 'w399273685',
    ),
    25: (
    'w1007348266', 'w1020818512', 'w1021935648', 'w148356702', 'w148356718', 'w148356775', 'w25448214',
    'w25448217', 'w27767423', 'w386112880',
    ),
}
SPEED_LIMITS = {way: round(mph * MPH, 2) for mph, ways in SPEED_LIMITS_MPH.items() for way in ways}
NO_CHANGE_CLASS = 'authority'      # SUMO's "who may change lane here" is a list of vehicle classes; no car is this
# SUMO's drivers, one by one (`sumo_driver`). Each of SUMO's cars keeps its driver type and gets its own values:
#   speed       the car's desired speed, as a share of its type's: normal, mean 1, deviation 0.10, drawn again outside
#               0.8 to 1.2. SUMO's own default for passenger cars is this spread ("normc(1,0.1,0.2,2)": about 95% of
#               cars between 80% and 120% of the limit; sumo.dlr.de/docs, Definition of Vehicles, Vehicle Types, and
#               Routes). The scene's types had it switched off (speedDev 0).
#   tau         the time gap the car keeps, as a share of its type's, uniform. The scene's three types (the live
#               scene's, traffic/live_profiles.py) keep 1.0, 1.1 and 1.3 s, so the cars keep 0.80 to 1.56 s, 1.14 s
#               on average over the SUMO cars of the 2,000-car scene. A lane of such drivers carries about 2,550
#               cars an hour at 60 mph (`lane_capacity`); the Highway Capacity Manual gives a freeway lane 2,300 at a
#               free speed of 60 mph (its 7th edition, as quoted in the Texas DOT traffic manual, section 3.2.8).
#               The width is a choice. Shorter gaps were tried and not kept: with 0.55 to 0.95 of the type's (0.85 s
#               on average, about 3,200 cars an hour a lane, which no road carries) the same lines of standing cars
#               came at 2,000 cars, a minute later, and a SUMO car and a policy car touched at walking pace in one
#               (15 minutes, seed 1).
#   accel, decel   its acceleration and its comfortable braking, as shares of its type's, uniform. The widths are a
#               choice, not a measurement: no table of the spread among drivers was found that could be read in full.
#   lc_speed_gain   how readily the car changes lane to go faster (SUMO's lcSpeedGain; its default is 1, the merge
#               scene's types have 0), uniform. With 0 for every car a fast driver cannot pass a slow one and stays
#               behind it; with any spread above 0 the policy's cars brake hard about twice as often (measured at
#               600 cars, 80 of them the policy's, 5 minutes, one seed: 35 hard-braking events with the three types,
#               30 with the spread and no passing, 76 with 0 to 0.5, and 244 and 303 car-steps of hard braking with
#               0 to 0.25 and 0 to 1 against 232 with 0 to 0.5). In 9 of the 76 the car ahead had changed lane in
#               the 5 s before; the cause of the rest was not measured. Those runs set 0 to 0.5. At 2,000 cars,
#               with passing on the right allowed, 0 to 1 was run beside 0 to 0.5 (seed 1, 20 minutes, the same
#               scene otherwise): the policy's cars braked hard as often (4.6 events a car against 4.5), the scene's
#               mean speed in the last minute was 40.1 mph against 39.0, and the longest any car stood was 10 s
#               against 77 s (a policy car at a give-way lane). One seed: 0 to 1 is set, SUMO's default at its top.
#   road_share  how full a road starts, as a share of an even spread (a choice).
#   pass_on_right   SUMO is started with `--lanechange.overtake-right true`: a car may pass a slower car in the lane
#               to its left. SUMO forbids that above 60 km/h by default, as European rules do, and brakes a car
#               that would do it; California's Vehicle Code 21754 allows it on multilane highways. The user allowed
#               it for the merge benchmark's background (decision v17-10, "allow passing on the right", December 2,
#               2026; adopted there by v17-12). Measured here at 2,000 cars against the same scene without it
#               (seed 1 for 20 minutes, seed 2 for 15): SUMO's cars brake at 4.5 m/s^2 or harder on 230 to 640
#               car-steps a minute instead of 2,500 to 8,300, a SUMO car has 1.3 to 1.6 hard-braking events in a
#               run instead of 28 to 44, and the scene's mean speed in the last minute is 37.2 and 38.7 mph instead
#               of 34.5 and 37.3. It does not shorten the line before the funnel onto the south-west loop (the
#               junction passes 12 cars a minute from each of two lanes that share a lane, with or without it), and
#               more cars stand at some time in a run (260 and 173 of the 2,000 without it, 588 and 403 with
#               it). It applies to every car SUMO moves. v1 is these settings without it and with
#               lc_speed_gain 0 to 0.5.
DRIVERS = dict(name='sandbox-drivers-v2', speed_dev=.10, speed_cut=(.8, 1.2), tau=(.8, 1.2), accel=(.8, 1.2),
               decel=(.85, 1.15), lc_speed_gain=(0., 1.), road_share=(.5, 1.5), pass_on_right=True)
DRIVER_SALT = 20261209
DRIVER_DIGITS = 3
ROUTE_EDGES = 14               # a policy car's route is planned this many ways ahead, along its own lane
# A driver's table of the lanes ahead of a car ends this far ahead (`_driver`). The drivers take "this car's lane is
# in that car's table" to mean "that car is behind this one on its own way", which holds on a corridor. Here routes
# go round: the table of a car in the next lane held this car's lane too, a lap later (4,655 m on in the case
# found), and the merge plan left that car out of the stream: a policy car on a lane that gives way did not see a
# faster SUMO car drawing level in the lane beside it and they met in the junction (n65, 600 cars, seed 2, 100.2 s).
# The shortest way round in the lane graph is 4,697 m and the drivers look 420 m ahead at most.
LAP_M = 2000.
ROUTE_MIN_AHEAD = 4            # ...and planned again when fewer are left
NAMES = 4096                   # policy cars are agent_0 ... (the driver tells ours from SUMO's by name)


def _digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _netconvert(folder):
    from traffic.sumo_backend import find_sumo_binary
    binary = find_sumo_binary().with_name('netconvert.exe' if os.name == 'nt' else 'netconvert')
    arguments = ['--node-files', 'nodes.nod.xml', '--edge-files', 'edges.edg.xml',
                 '--connection-files', 'connections.con.xml', '--output-file', 'network.net.xml',
                 '--no-turnarounds', 'true', '--offset.disable-normalization', 'true',
                 '--junctions.join', 'false', '--geometry.remove', 'false',
                 '--junctions.limit-turn-speed', '-1']      # traffic/la_loop_network.build's
    result = subprocess.run([str(binary), *arguments], cwd=folder, capture_output=True, text=True, timeout=300)
    (Path(folder) / 'netconvert.log').write_text(result.stdout + result.stderr, encoding='utf-8')
    result.check_returncode()


def sandbox_network(root):
    """Folder of the sandbox's network: the live network (traffic/la_live.NETWORK_DIR, left as it is) with the
    connections of FUNNEL, built once from the live network's own node, edge and connection files. Only those
    eight connections differ; every lane, length and position is the live network's."""
    root = Path(root)
    source, target = root / NETWORK_DIR, root / SANDBOX_DIR
    if not (source / 'manifest.json').exists():
        build(source)
    funnel = {edge: list(lanes) for edge, lanes in FUNNEL.items()}
    made = target / 'manifest.json'
    if made.is_file() and (target / 'network.net.xml').is_file():
        m = json.loads(made.read_text(encoding='utf-8'))
        if m.get('source_sha256') == _digest(source / 'network.net.xml') and m.get('funnel') == funnel \
                and m.get('no_change_from') == list(NO_CHANGE_FROM) \
                and m.get('speed_limits') == SPEED_LIMITS \
                and m.get('network_sha256') == _digest(target / 'network.net.xml'):
            return target
    target.mkdir(parents=True, exist_ok=True)
    (target / 'nodes.nod.xml').write_bytes((source / 'nodes.nod.xml').read_bytes())
    edges = ET.parse(source / 'edges.edg.xml')
    limited = 0
    for e in edges.getroot().iter('edge'):
        if e.get('id') in SPEED_LIMITS:
            e.set('speed', f"{SPEED_LIMITS[e.get('id')]:.2f}")
            limited += 1
    if limited != len(SPEED_LIMITS):
        raise ValueError(f'{limited} of the {len(SPEED_LIMITS)} ways with a posted limit are in {source}')
    edges.write(target / 'edges.edg.xml', encoding='utf-8', xml_declaration=True)
    # for `priority_reference`: which lane gives way at a merge is read from a compile with the old speeds, so a
    # lower limit on one ramp does not turn round who gives way where two ramps meet (n36 did)
    (target / UNLIMITED_EDGES).write_bytes((source / 'edges.edg.xml').read_bytes())
    connections = ET.parse(source / 'connections.con.xml')
    changed = 0
    for c in connections.getroot().iter('connection'):
        if c.get('from') in FUNNEL and c.get('to') == FUNNEL_INTO:
            c.set('toLane', str(FUNNEL[c.get('from')][int(c.get('fromLane'))]))
            changed += 1
    if changed != sum(map(len, FUNNEL.values())):
        raise ValueError(f'The funnel has {changed} connections in {source}, not {sum(map(len, FUNNEL.values()))}')
    pinned = 0
    for c in connections.getroot().iter('connection'):
        if c.get('from') in NO_CHANGE_FROM:
            c.set('changeLeft', NO_CHANGE_CLASS)
            c.set('changeRight', NO_CHANGE_CLASS)
            pinned += 1
    if pinned != NO_CHANGE_CONNECTIONS:
        raise ValueError(f'{pinned} connections from {NO_CHANGE_FROM} in {source}, not {NO_CHANGE_CONNECTIONS}')
    connections.write(target / 'connections.con.xml', encoding='utf-8', xml_declaration=True)
    _netconvert(target)
    manifest = json.loads((source / 'manifest.json').read_text(encoding='utf-8'))
    manifest.update(sandbox_schema=SCHEMA, source=f'{NETWORK_DIR}/network.net.xml',
                    source_sha256=_digest(source / 'network.net.xml'), funnel=funnel, funnel_into=FUNNEL_INTO,
                    no_change_from=list(NO_CHANGE_FROM), speed_limits=SPEED_LIMITS,
                    network_sha256=_digest(target / 'network.net.xml'),
                    note='the live network with the funnel into way 9000000012 connected in lane order and no lane '
                         'changes inside the junctions where one lane leads onto two ways (NO_CHANGE_FROM) and posted speed '
                         'limits (SPEED_LIMITS)')
    made.write_text(json.dumps(manifest, indent=1) + '\n', encoding='utf-8')
    return target


def priority_reference(root, network=SANDBOX_DIR):
    """Path of a whole network (the sandbox's; a folder under `root`) compiled with every zipper node as a priority
    node: built once, from that network's own node, edge and connection files with its builder's netconvert
    arguments, in the folder beside it named `-priority`."""
    root = Path(root)
    source, target = root / network, root / f'{network}-priority'
    if not (source / 'manifest.json').exists():
        sandbox_network(root) if network == SANDBOX_DIR else build(source)
    made = target / 'reference.json'
    if made.is_file() and (target / 'network.net.xml').is_file():
        m = json.loads(made.read_text(encoding='utf-8'))
        if m.get('source_sha256') == _digest(source / 'network.net.xml') \
                and m.get('network_sha256') == _digest(target / 'network.net.xml'):
            return target / 'network.net.xml'
    target.mkdir(parents=True, exist_ok=True)
    (target / 'connections.con.xml').write_bytes((source / 'connections.con.xml').read_bytes())
    unlimited = source / UNLIMITED_EDGES
    (target / 'edges.edg.xml').write_bytes((unlimited if unlimited.is_file() else source / 'edges.edg.xml').read_bytes())
    nodes = ET.parse(source / 'nodes.nod.xml')
    changed = 0
    for n in nodes.getroot().iter('node'):
        if n.get('type') == 'zipper':
            n.set('type', 'priority')
            changed += 1
    nodes.write(target / 'nodes.nod.xml', encoding='utf-8', xml_declaration=True)
    _netconvert(target)
    made.write_text(json.dumps(dict(schema=SCHEMA, source=f'{network}/network.net.xml',
                                    source_sha256=_digest(source / 'network.net.xml'),
                                    network_sha256=_digest(target / 'network.net.xml'), zipper_nodes=changed,
                                    note='reference only: read for the lanes that give way; no car drives on it'),
                               indent=1) + '\n', encoding='utf-8')
    return target / 'network.net.xml'


SHARE_POWER = 10               # the search lowers the 10th-power mean of the loads: the heaviest ones, mostly
# No road at a split is given less than this share. With 0.02 the search left two roads that lead to a merge about
# 1 car in 50 (3 lane-km of the model with under a car per lane-km at 2,000 cars); 0.1 keeps cars on them. When it
# was chosen the search used a 1.31 s gap, and there 0.1 filled the fullest merge's lane 1% more than 0.02 did; the
# comparison was not repeated with the 1.14 s gap of SHARE_GAP_S.
SHARE_LEAST = .1
SHARE_STEPS = (.2, .002)       # the search moves this much of a split's cars at a time, down to this much
SHARE_GAP_S = 1.14             # the mean time gap of SUMO's drivers here (measured over the 2,000-car scene's cars)
# A lane that two lane links feed (a merge) is counted as carrying this many times its cars: one side gives way,
# so it passes fewer cars than a free lane. Measured at one merge only: the one-lane ramp w386112912 gives way into
# lane 0 of w11988242701 (45 mph); asked for 1,651 cars an hour beside 955 on the lane it joins, it passed 1,043 and
# that lane 558 (2,000 cars, 15 minutes, seed 1): 1,601 together where a free lane carries about 2,400, so two
# thirds, at 6 to 8 mph and with a line of cars standing back through two junctions.
MERGE_WEIGHT = 1.5


def _network_tables(folder, keep):
    """Of the circulating ways of a network: lanes, length, speed (the benchmark's 60 mph at most), and for each
    pair of ways joined by lane links the (from lane, to lane) pairs."""
    root = ET.parse(Path(folder) / 'network.net.xml').getroot()
    lanes, length, speed, links = {}, {}, {}, {}
    for edge in root.findall('edge'):
        if edge.get('function') != 'internal' and edge.get('id') in keep:
            members = edge.findall('lane')
            lanes[edge.get('id')] = len(members)
            length[edge.get('id')] = float(members[0].get('length'))
            speed[edge.get('id')] = min(float(members[0].get('speed')), CAP)
    for c in root.findall('connection'):
        if c.get('from') in lanes and c.get('to') in lanes:
            links.setdefault((c.get('from'), c.get('to')), set()).add((int(c.get('fromLane')), int(c.get('toLane'))))
    return lanes, length, speed, links


def lane_loads(manifest, tables, shares, cars=1000.):
    """What each lane has to carry when every car picks its next way by `shares` ({way: {next way: share}}; a way
    with one next way needs none) and drives at the road's speed: cars an hour, for `cars` cars in the scene.

    Returns ({('edge', way) | ('turn', way, next way) | ('into', way, lane number): cars an hour per lane},
    {way: cars on it}). A way's cars are spread over its lanes, a turn's over its lane links, and a lane fed by two
    lane links (a merge) carries both. Cars in, cars out at every way: the long-run share of cars passing each way
    follows from the shares alone (the stationary flow of the walk from way to way)."""
    import numpy as np
    lanes, length, speed, links = tables
    edges = sorted(lanes)
    at = {edge: k for k, edge in enumerate(edges)}
    walk = np.zeros((len(edges), len(edges)))
    for edge in edges:
        options = [e for e in manifest['successors'][edge] if e in lanes]
        given = shares.get(edge) or {e: 1. for e in options}
        whole = sum(given[e] for e in options)
        for nxt in options:
            walk[at[edge], at[nxt]] = given[nxt] / whole
    system = np.vstack([walk.T - np.eye(len(edges)), np.ones(len(edges))])
    target = np.zeros(len(edges) + 1)
    target[-1] = 1.
    passing = np.linalg.lstsq(system, target, rcond=None)[0]
    stay = np.array([length[e] / speed[e] for e in edges])
    hourly = passing * (cars / float((passing * stay).sum())) * 3600.
    loads = {}
    for edge in edges:
        loads[('edge', edge)] = hourly[at[edge]] / lanes[edge]
        for nxt in edges:
            share = walk[at[edge], at[nxt]]
            if share <= 0.:
                continue
            pairs = links.get((edge, nxt), ())
            turning = hourly[at[edge]] * share
            loads[('turn', edge, nxt)] = turning / max(min(len({a for a, _ in pairs}), len({b for _, b in pairs})), 1)
            for _, into in pairs:
                loads[('into', nxt, into)] = loads.get(('into', nxt, into), 0.) + turning / len(pairs)
    return loads, {edge: float(hourly[at[edge]] / 3600. * stay[at[edge]]) for edge in edges}


def lane_capacity(speed, gap_s=SHARE_GAP_S):
    """Cars an hour that one lane carries at `speed` (m/s) when every driver keeps `gap_s` behind the car ahead: a
    car and its standing gap (highway_v05_demand's 4.8 m and 2.5 m) pass, then the time gap."""
    from traffic.highway_v05_demand import LENGTH, MIN_GAP
    return 3600. / (gap_s + (LENGTH + MIN_GAP) / speed)


def load_shares(tables, loads):
    """`lane_loads`' loads as shares of what a lane carries at the road's speed (`lane_capacity`), a merge's lane
    counted MERGE_WEIGHT times: ({the same keys: share}, {(way, lane) of every merge's lane})."""
    _, _, speed, links = tables
    feeders = {}
    for (edge, nxt), pairs in links.items():
        for lane, into in pairs:
            feeders.setdefault((nxt, into), set()).add((edge, lane))
    merges = {key for key, found in feeders.items() if len(found) > 1}
    out = {}
    for key, load in loads.items():
        if key[0] == 'edge':
            out[key] = load / lane_capacity(speed[key[1]])
        elif key[0] == 'turn':
            out[key] = load / lane_capacity(min(speed[key[1]], speed[key[2]]))
        else:
            out[key] = load / lane_capacity(speed[key[1]]) * (MERGE_WEIGHT if key[1:] in merges else 1.)
    return out, merges


def route_shares(root):
    """The share of SUMO's cars that takes each way where a way leads to two (13 of the 117 circulating ways),
    chosen so that no lane has much more to carry than the others. Worked out once per network and kept beside
    it (`route-shares.json`).

    A car's next way drawn with equal odds sends half of a 5-lane road's cars down a 2-lane branch. With 600 cars
    that goes unnoticed; with 2,000 the busiest lane would have to carry about 4,700 cars an hour, and a lane
    carries about 2,000: on the first run at 2,000 cars a line of cars stood on the south-west loop from the
    fourth minute on (170 cars standing still at the tenth). The search starts from shares by the number of lane
    links to each next way and moves a little of one split's cars at a time from one next way to another while
    that lowers the heaviest loads (`lane_loads`, each as a share of what the lane can carry and a merge counted
    MERGE_WEIGHT times: `load_shares`; the SHARE_POWER-th power mean). Returns dict(shares, cars_per_km: {way: cars
    per lane-km for 1,000 cars, driving freely}, peak: the heaviest load, even: the same with equal odds, fullest:
    the lanes nearest to what a lane carries, a merge's lane and any other, for 1,000 cars).

    The first search levelled cars an hour alone and left 2,606 cars an hour (2,000 cars) for the lane the ramp
    w386112912 joins: that ramp passed 1,043 of its 1,651, and from the 9th minute cars stood back through two
    junctions onto the 5-lane road behind (15 minutes, seed 1)."""
    import itertools
    folder = sandbox_network(root)
    sha = _digest(folder / 'network.net.xml')
    path = folder / 'route-shares.json'
    settings = [SHARE_POWER, SHARE_LEAST, list(SHARE_STEPS), SHARE_GAP_S, MERGE_WEIGHT]
    if path.is_file():
        kept = json.loads(path.read_text(encoding='utf-8'))
        if kept.get('network_sha256') == sha and kept.get('settings') == settings:
            return kept
    manifest = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    tables = _network_tables(folder, set(manifest['circulating_edges']))
    lanes, length, _, links = tables
    options = {edge: [e for e in manifest['successors'][edge] if e in lanes] for edge in sorted(lanes)}
    splits = [edge for edge in sorted(lanes) if len(options[edge]) > 1]

    def cost(shares):
        values = list(load_shares(tables, lane_loads(manifest, tables, shares)[0])[0].values())
        return sum(v ** SHARE_POWER for v in values) ** (1. / SHARE_POWER)
    shares = {}
    for edge in splits:
        weight = {e: len({a for a, _ in links.get((edge, e), ())}) or 1 for e in options[edge]}
        shares[edge] = {e: w / sum(weight.values()) for e, w in weight.items()}
    best, step = cost(shares), SHARE_STEPS[0]
    while step > SHARE_STEPS[1]:
        better = False
        for edge in splits:
            for a, b in itertools.permutations(options[edge], 2):
                move = min(step, shares[edge][a] - SHARE_LEAST)
                if move <= 0.:
                    continue
                trial = dict(shares, **{edge: dict(shares[edge], **{a: shares[edge][a] - move,
                                                                    b: shares[edge][b] + move})})
                found = cost(trial)
                if found < best - 1e-6:
                    shares, best, better = trial, found, True
        if not better:
            step /= 2.
    loads, cars = lane_loads(manifest, tables, shares)
    even = lane_loads(manifest, tables, {})[0]
    _, _, speed, _ = tables
    _, merges = load_shares(tables, loads)
    full = {key: load / lane_capacity(speed[key[1]] if key[0] != 'turn' else min(speed[key[1]], speed[key[2]]))
            for key, load in loads.items()}

    def fullest(keys):
        key = max(keys, key=full.get)
        return dict(share_of_a_lane=round(float(full[key]), 4), cars_an_hour=round(float(loads[key]), 1),
                    at=[str(part) for part in key])
    out = dict(schema=SCHEMA, network_sha256=sha, settings=settings,
               shares={edge: {e: round(float(p), 4) for e, p in shares[edge].items()} for edge in splits},
               cars_per_km={edge: round(float(cars[edge] / (length[edge] * lanes[edge]) * 1000.), 3) for edge in sorted(lanes)},
               peak=dict(per_1000_cars=round(float(max(loads.values())), 1),
                         at=[str(part) for part in max(loads, key=loads.get)]),
               even=dict(per_1000_cars=round(float(max(even.values())), 1), at=[str(part) for part in max(even, key=even.get)]),
               fullest=dict(merge=fullest([key for key in loads if key[0] == 'into' and key[1:] in merges]),
                            other=fullest([key for key in loads if not (key[0] == 'into' and key[1:] in merges)])),
               note='cars an hour per lane for 1,000 cars in the scene, every car at the road\'s speed')
    path.write_text(json.dumps(out, indent=1) + '\n', encoding='utf-8')
    return out


APPROACH_M = 2500.            # a SUMO car picks its way at a split when it is first seen within this far of it
# A SUMO car that has come to the end of a split's road in a lane that does not lead to its way, and stands there
# waiting to move over, takes the way its lane leads to instead (`late_way`), as a driver who has missed the lane
# does. Without it, at 2,000 cars, two to six cars a run stood 30 to 130 s at the end of lane 1 of the road before
# the south-west loop's split (way 1528876153), each with a line behind it.
LATE_M = 100.                 # ...within this far of the road's end
LATE_MPS = 1.                 # ...and slower than this


def approaches(manifest, tables, shares, within=APPROACH_M):
    """For every way that leads on to a split with no other choice before it, within `within` metres of the split
    (and the split itself): which way a SUMO car on it takes at the split, by the lane it is in.

    Drawing a car's way at a split without looking at its lane makes traffic weave: on the 5-lane road at the end of
    the north loop (way 9000000007: lanes 0 to 2 lead to one road, lanes 2 to 4 to the other, half the cars to
    each) half the cars of the two right lanes had to get to the left and half of the two left lanes to the right,
    all through lane 2, and SUMO's cars move over only as far as they must. With 2,000 cars lane 2 held 160 cars
    at 20 mph by the tenth minute while lane 0 held 49 at 39 mph, and the road took in more cars than it let out
    (328 cars on it at the first minute, 510 at the tenth). People mostly sit in the lane for their way, so here
    the lanes are dealt out from the right: with the split's shares (`route_shares`) and its lanes taken as
    equally full, the right lanes' cars take the right way, the left lanes' the left, and only the lane where the
    two meet is divided. Where the shares do not fit the lanes (27% of the cars to two lanes of five), the cars
    of the lane between still have to move over.

    Returns {way: dict(split, ways: from this way to the split, lanes: for each lane of this way the lane of the
    split it leads to along the lane links, order: the split's next ways from the right, odds: for each lane of
    the split the share of its cars for each of `order`, reach: for each of `order` the split's lanes that have a
    lane link to it)}."""
    lanes, length, _, links = tables
    nexts = {edge: [e for e in manifest['successors'][edge] if e in lanes] for edge in lanes}
    before = {}
    for edge in sorted(nexts):
        if len(nexts[edge]) == 1:
            before.setdefault(nexts[edge][0], []).append(edge)

    def through(a, b):               # the lane of b each lane of a leads to; a lane without a link: as its nearest
        linked = {}
        for x, y in sorted(links[(a, b)]):
            linked.setdefault(x, y)
        return tuple(linked[min(linked, key=lambda x: (abs(x - k), x))] for k in range(lanes[a]))
    plans = {}
    for split in sorted(shares):
        given = shares[split]
        reach = {way: sorted({a for a, _ in links[(split, way)]}) for way in nexts[split]}
        order = sorted(nexts[split], key=lambda way: (sum(reach[way]) / len(reach[way]), way))
        whole = sum(given[way] for way in order)
        bounds, low = [], 0.
        for way in order:
            bounds.append((low, low + given[way] / whole))
            low += given[way] / whole
        count = lanes[split]
        odds = tuple(tuple(max(0., min((k + 1) / count, top) - max(k / count, bottom)) * count
                           for bottom, top in bounds) for k in range(count))
        todo = [(split, tuple(range(count)), (split,), 0.)]
        while todo:
            edge, lane_map, ways, far = todo.pop()
            plans[edge] = dict(split=split, ways=ways, lanes=lane_map, order=tuple(order), odds=odds,
                               reach=tuple(tuple(reach[way]) for way in order))
            for prior in before.get(edge, ()):
                gone = far + (0. if edge == split else length[edge])
                if prior not in shares and prior not in plans and gone + length[split] < within:
                    todo.append((prior, tuple(lane_map[y] for y in through(prior, edge)), (prior,) + ways, gone))
    return plans


def late_way(plan, lane, wanted):
    """For a car in lane number `lane` of a split's own road whose route goes on to `wanted`: None when the lane
    leads there, else the way the lane does lead to (the first from the right)."""
    leads = [way for way, lanes in zip(plan['order'], plan['reach']) if lane in lanes]
    return None if wanted in leads or not leads else leads[0]


def way_by_lane(plan, lane, rng):
    """The split's next way for a car in lane number `lane` of a way of `plan` (`approaches`)."""
    odds = plan['odds'][plan['lanes'][min(lane, len(plan['lanes']) - 1)]]
    draw, pick = rng.random(), None
    for way, share in zip(plan['order'], odds):
        if share > 0.:
            pick = way
            draw -= share
            if draw < 0.:
                break
    return pick


def next_ways(manifest, route, rng, shares=None, min_edges=4, add=12):
    """`route` (ways, the car's current way first) lengthened by circulating ways: at a split by `shares`
    (`route_shares`), with equal odds without them (traffic/la_loop_network.extend_route, draw for draw)."""
    if not shares:
        return extend_route(manifest, route, rng, min_edges, add)
    keep = set(manifest['circulating_edges'])
    route = list(route)
    while len(route) < min_edges + add:
        options = [e for e in manifest['successors'][route[-1]] if e in keep]
        if not options:
            break
        given = shares.get(route[-1])
        if given is None or len(options) == 1:
            route.append(options[0] if len(options) == 1 else rng.choice(options))
            continue
        draw, pick = rng.random(), options[-1]
        for option in options:
            draw -= given.get(option, 0.)
            if draw < 0.:
                pick = option
                break
        route.append(pick)
    return route


def road_model_manifest(root):
    """The file that ties the whole network to the road model (the environment's drive limit reads the road's grade
    through it, as it does on a corridor): beside the network, naming every way of the model's lane graph. Written
    when missing or when the network has changed."""
    root = Path(root)
    folder = sandbox_network(root)
    built = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    sha = _digest(folder / 'network.net.xml')
    path = folder / 'corridor-manifest.json'
    if path.is_file() and json.loads(path.read_text(encoding='utf-8')).get('network_sha256') == sha:
        return path
    graph = json.loads((root / built['lanegraph']).read_text(encoding='utf-8'))
    ways = sorted({lane['way'] for lane in graph['lanes']})
    path.write_text(json.dumps(dict(schema=SCHEMA, network=f'{SANDBOX_DIR}/network.net.xml', network_sha256=sha,
                                    lanegraph=built['lanegraph'], lanegraph_sha256=built['lanegraph_sha256'],
                                    lane_graph_ways=dict(upstream=ways, downstream=[], ramp_lanes=[]),
                                    note='the whole model: every way of the lane graph'), indent=1) + '\n',
                    encoding='utf-8')
    return path


def shared_files(root):
    """Build, where missing or out of date, every file that runs of the sandbox share: the network, its priority
    twin, the route shares and the road model's manifest. Returns (route shares, the network's folder, the priority
    reference). A run builds them on first use, so runs started side by side on a fresh copy read each other's
    half-written files (the first smoke on a fresh clone at 30 jobs: 15 of 29 cells failed reading manifest.json or
    network.net.xml, December 29, 2026); a sweep calls this once before it starts any (experiments/sumo_sweep.py)."""
    root = Path(root)
    shares = route_shares(root)
    folder = sandbox_network(root)
    reference = priority_reference(root)
    road_model_manifest(root)
    return shares, folder, reference


# SUMO keeps every way a car has passed in its route, so on a loop the route grows without end (measured: 16 ways at
# the start, 26 after 5 minutes, about 10 of them ahead throughout). The lanes of all of them count as on the car's
# route, a search along the route goes through all of them, and searches are cached by the whole route: the helper
# processes' time for a step doubled in 12 minutes. A car's route is handed on from the last ways that cover this
# length behind it; no search behind a car goes further than the cars it is told about (FOCUS_M).
ROUTE_BEHIND_M = 600.
CONTEXT_M = 150.               # a car's lane neighbours are searched among the cars this near (exact: see _States)
FOCUS_M = 600.                 # ...and everything else a policy car is told about lies this near
CELL_M = 200.
CACHE_ROUTES = 20000           # the lane graph's per-route caches are emptied past this many entries
LANE_CLAIMS = True             # a policy car does not move into a lane another policy car is moving into beside it
LANE_CLAIM_M, LANE_CLAIM_S = 5., 1.   # ...within this bumper gap plus this many seconds at the slower car's speed
PROGRESS_REACH_M = 800.        # the merge context's searches between two cars go at least this far (_install_signed_progress)
RAMP_TRIP_M = 400.             # a give-way lane's "ramp" reaches this far back along the lanes that lead only to it
TRACKER_S = 300.               # a car's trip record is started afresh after this long without a merge
FAST = True                    # False: every search goes through every car, as on a corridor (for comparison runs)
GUARD_M = 150.                 # SUMO drives a policy car from this far before a junction where paths cross
GUARD_SPEED_MODE = 31          # SUMO's default: safe speed, right of way at junctions
PART_M = 100.                  # ...and from this far before a junction where two paths leave the car's lane
LOG_SAMPLES = 200000           # the car log's percentiles are over the most recent values (this many to twice it)
LOG_LINES_S = 1800.            # ...and its per-car lines stop after this much traffic time; the counts go on
TRIP_END_S = 30.               # a merge trip's record is closed this long after the merge is complete
TRIM_STEPS = 50                # the environment's per-step records are cut back this often
WORKERS = 12                   # processes that work out the policy cars' flow contexts and gap plans (0: none)
WORKERS_FROM = 24              # ...used from this many policy cars


class _Kept(dict):
    """A dict the environment's `deepcopy` hands back as it is. Used for a car's state: it is built new at every
    step and not changed afterwards, and the environment deep-copies every car's several times a step for its
    reports."""
    __slots__ = ()

    def __deepcopy__(self, memo):
        return self


class _Flow(dict):
    """A car's flow context (traffic/highway_flow_context.flow_context), worked out once for a set of states.

    The environment deep-copies it about three times a step for its reports, and the merge-speed target changes one
    thing in its copy (`copy['entry'].update(front=None, rear=None)`, traffic/highway_flow_rl_v04/v05/v14_rewards).
    A copy here has its own `entry` and shares the rest, which nothing changes; it keeps no gap plans (`plans` is
    None), since its entry may differ."""
    __slots__ = ('plans',)

    def __deepcopy__(self, memo):
        copy = _Flow(self)
        copy.plans = None
        if isinstance(copy.get('entry'), dict):
            copy['entry'] = dict(copy['entry'])
        return copy


# What the environment reads from every car after every step (environments/i110_merge_env.py and
# highway_environment_v05.py, `_advance`), and libsumo's name for each value.
SNAPSHOT = dict(getPosition='VAR_POSITION', getLaneID='VAR_LANE_ID', getLanePosition='VAR_LANEPOSITION',
                getSpeed='VAR_SPEED', getAcceleration='VAR_ACCELERATION', getDistance='VAR_DISTANCE',
                getAllowedSpeed='VAR_ALLOWED_SPEED', getLength='VAR_LENGTH',
                getLateralLanePosition='VAR_LANEPOSITION_LAT', getLateralSpeed='VAR_SPEED_LAT', getAngle='VAR_ANGLE')


class _Vehicles:
    """libsumo's vehicle commands, with a policy car's acceleration command left out while SUMO drives it.

    With `snapshot`, the values of SNAPSHOT are read for all cars at once after each SUMO step (libsumo's
    subscriptions) and handed out from there until the next step, and a car's route is read once and again only
    after it is set: the environment asks for 15 values of every car at every step, 30,000 calls at 2,000 cars.
    The values are SUMO's own either way; nothing but a SUMO step changes them."""

    def __init__(self, vehicle, held, snapshot=False, way_m=None):
        for name in dir(vehicle):
            if not name.startswith('_'):
                setattr(self, name, getattr(vehicle, name))
        send = vehicle.setAcceleration

        def setAcceleration(vid, acceleration, duration):
            if vid not in held:
                send(vid, acceleration, duration)
        self.setAcceleration = setAcceleration
        self._vehicle = vehicle
        self._now, self._routes, self.snapshot = {}, {}, bool(snapshot)
        if way_m is not None:
            # the route from ROUTE_BEHIND_M behind the car on (read once, and again after it is set), and the car's
            # place in that list
            fetch, change, place, routes, first = (vehicle.getRoute, vehicle.setRoute, vehicle.getRouteIndex,
                                                   self._routes, {})

            def getRoute(vid):
                route = routes.get(vid)
                if route is None:
                    whole, start = fetch(vid), place(vid)
                    behind = 0.
                    while start > 0 and behind < ROUTE_BEHIND_M:
                        start -= 1
                        behind += way_m[whole[start]]
                    first[vid] = start
                    route = routes[vid] = tuple(whole[start:])
                return route

            def setRoute(vid, edges):
                routes.pop(vid, None)
                change(vid, edges)

            def getRouteIndex(vid):
                return place(vid) - first.get(vid, 0)
            self.getRoute, self.setRoute, self.getRouteIndex = getRoute, setRoute, getRouteIndex
        if snapshot:
            import libsumo
            codes = {name: getattr(libsumo.constants, variable) for name, variable in SNAPSHOT.items()}
            for vid in vehicle.getIDList():
                vehicle.subscribe(vid, tuple(codes.values()))
            for name, code in codes.items():
                setattr(self, name, self._reader(getattr(vehicle, name), code))
            if way_m is None:
                fetch, change, routes = vehicle.getRoute, vehicle.setRoute, self._routes

                def getRoute(vid):
                    route = routes.get(vid)
                    if route is None:
                        route = routes[vid] = fetch(vid)
                    return route

                def setRoute(vid, edges):
                    routes.pop(vid, None)
                    change(vid, edges)
                self.getRoute, self.setRoute = getRoute, setRoute
            self._refresh()

    def _reader(self, live, code):
        now = self._now

        def read(vid):
            row = now.get(vid)
            return live(vid) if row is None else row[code]
        return read

    def _refresh(self):
        self._now.clear()
        self._now.update(self._vehicle.getAllSubscriptionResults())

    def __getattr__(self, name):
        return getattr(self._vehicle, name)


class _Connection:
    def __init__(self, conn, held, snapshot=False, way_m=None):
        for name in dir(conn):
            if not name.startswith('_'):
                setattr(self, name, getattr(conn, name))
        self.vehicle = _Vehicles(conn.vehicle, held, snapshot, way_m)
        if snapshot:
            step, refresh = conn.simulationStep, self.vehicle._refresh

            def simulationStep(*args):
                result = step(*args)
                refresh()
                return result
            self.simulationStep = simulationStep
        self._conn = conn

    def __getattr__(self, name):
        return getattr(self._conn, name)


class _Json:
    """`json` for environments/highway_environment_v05, with the per-step action journal's line left out while the
    scene has no journal (_NoJournal): the line holds every car's whole report and took 18 ms a step to write out
    with 120 policy cars."""
    quiet = False

    def __init__(self, module):
        for name in dir(module):
            if not name.startswith('_'):
                setattr(self, name, getattr(module, name))
        dumps = module.dumps

        def quiet_dumps(value, *args, **kwargs):
            if _Json.quiet and type(value) is dict and len(value) == 3 and 'control_mode' in value \
                    and 'agents' in value:
                return ''
            return dumps(value, *args, **kwargs)
        self.dumps = quiet_dumps


_ORIGINAL = {}                 # the functions _install replaces, by name
_HELPER = {}                   # a helper process's lane graph


def _helper_start(network, through_lanes, reference):
    """A helper process: the scene's lane graph, set up as the scene's own."""
    if os.name == 'nt':                          # below normal priority, as every run on this workstation
        try:
            import ctypes
            kernel = ctypes.windll.kernel32
            kernel.GetCurrentProcess.restype = ctypes.c_void_p
            kernel.SetPriorityClass(ctypes.c_void_p(kernel.GetCurrentProcess()), 0x4000)
        except Exception:
            pass
    _install()
    graph = SandboxGraph(network, through_lanes, reference=reference)
    cache_lane_graph(graph)
    graph.__dict__.pop('occupancy_states', None)
    _HELPER['graph'] = graph


def _helper_work(blob, agents, elapsed, horizon_s):
    """{agent: (flow context, gap plan, lane neighbours)} for `agents` ({agent: its last request}), from every
    car's state (pickled `blob`). The same functions on the same states and map as in the scene's process, so the
    same numbers. A car for which one raises is left out: the scene's process works it out itself and raises where
    the environment would."""
    import pickle
    import time
    started = time.perf_counter()
    graph = _HELPER['graph']
    for cache in (graph._live_cache, graph._live_distances, graph.__dict__.setdefault('_live_progress', {})):
        if len(cache) > CACHE_ROUTES:
            cache.clear()
    states, routes = pickle.loads(blob)
    known = _HELPER.setdefault('routes', {})
    known.update(routes)
    for vid, state in states.items():
        state['route'] = known[vid]
    root = _States(states)
    loaded = time.perf_counter()
    out = {}
    for agent, request in agents.items():
        ego = root[agent]
        try:
            flow = _ORIGINAL['flow_context'](graph, ego, root)
            out[agent] = (flow, _ORIGINAL['gap_plan'](ego, flow),
                          graph.observe(agent, root.near(agent, CONTEXT_M), elapsed, horizon_s, request))
        except Exception:
            continue
    return out, (loaded - started, time.perf_counter() - loaded)


def _helper_loop(pipe, network, through_lanes, reference):
    _helper_start(network, through_lanes, reference)
    while True:
        try:                              # the scene's process gone (the viewer stops its server): leave quietly
            message = pipe.recv()
            if message is None:
                break
            pipe.send(_helper_work(*message))
        except (EOFError, OSError, KeyboardInterrupt):
            break


class _Helpers:
    """Processes that work out each policy car's flow context, gap plan and lane neighbours for a step's states
    while the scene's process would otherwise do it one car after another (measured with 120 policy cars among 600:
    about 120 ms of a 270 ms step). A car always goes to the same helper: the lane graph remembers its searches per
    pair of routes, so a helper that met the car's neighbours at the last step has them ready."""

    def __init__(self, count, network, through_lanes, reference):
        import multiprocessing
        context = multiprocessing.get_context('spawn')
        self.count, self.calls, self.seconds, self.send, self.load, self.work = count, 0, 0., 0., 0., 0.
        self.routes, self.synced = {}, [False] * count     # the routes the helpers have, and which helpers have them
        self.pipes, self.processes = [], []
        for _ in range(count):
            mine, theirs = context.Pipe()
            process = context.Process(target=_helper_loop, args=(theirs, str(network), through_lanes, reference),
                                      daemon=True)
            process.start()
            theirs.close()
            self.pipes.append(mine)
            self.processes.append(process)

    def fill(self, root, requests, elapsed, horizon_s, contexts):
        """Fill `root`'s flow contexts and gap plans and `contexts` ({(agent, last request): lane neighbours}) for
        the cars of `requests` ({agent: last request})."""
        import pickle
        import time
        hands = [{} for _ in self.pipes]
        for agent, request in requests.items():
            if agent in root:
                hands[int(agent.rsplit('_', 1)[1]) % self.count][agent] = request
        if not any(hands):
            return
        started = time.perf_counter()
        # A car's route goes to a helper once, and again when it is another route: the routes were most of the
        # states' bytes, and a route changes every minute or so. "Another" is by the object, which the scene's
        # connection keeps the same until the route is set (_Vehicles); without that every route goes every step.
        states, changed, every = {}, {}, {}
        for vid, state in root.items():
            slim = dict(state)
            route = every[vid] = slim.pop('route')
            if self.routes.get(vid) is not route:
                changed[vid] = route
            states[vid] = slim
        self.routes = every
        blobs = {}
        for k, (pipe, hand) in enumerate(zip(self.pipes, hands)):
            if not hand:
                self.synced[k] = False
                continue
            whole = not self.synced[k]
            if whole not in blobs:
                blobs[whole] = pickle.dumps((states, every if whole else changed), pickle.HIGHEST_PROTOCOL)
            pipe.send((blobs[whole], hand, elapsed, horizon_s))
            self.synced[k] = True
        sent = time.perf_counter()
        slowest = (0., 0.)
        for pipe, hand in zip(self.pipes, hands):
            if not hand:
                continue
            if not pipe.poll(120.):
                raise RuntimeError('A helper process did not answer')
            result, (load, work) = pipe.recv()
            slowest = max(slowest, (load + work, load))
            for agent, (flow, plan, context) in result.items():
                state = root[agent]
                found = root.flows[agent] = _Flow(flow)
                found.plans = {(id(state), .10): (state, plan)}
                contexts[(agent, requests[agent])] = context
        self.calls += 1
        self.seconds += time.perf_counter() - started
        self.send += sent - started
        self.load += slowest[1]
        self.work += slowest[0] - slowest[1]

    def close(self):
        for pipe in self.pipes:
            try:
                pipe.send(None)
                pipe.close()
            except (OSError, ValueError):
                pass
        for process in self.processes:
            process.join(2.)
            if process.is_alive():
                process.terminate()
        self.pipes, self.processes = [], []


def _install():
    """Work out a car's flow context and its gap plan once per set of states.

    The environment asks for a car's flow context about six times a step and for its gap plan twice (its mask, its
    reward target, its reports, the observation), and the driver once more; each is a function of the current
    states and the map only. On the whole model a car has a give-way lane somewhere on its route most of the time,
    where the gap plan tries 150 or so speed profiles. The functions are replaced in the modules that use them by
    ones that remember the answer for the states of one step (`_States`); with any other states they are the
    originals. Two reports are also cut short for a step's states: the per-step journal line (`_Json`) and the copy
    of each decision's record into the car's report (`report_copy`). Nothing in an environment or benchmark file is
    edited; the replacements live in this process only."""
    import importlib
    import traffic.highway_flow_context as context_module
    import traffic.highway_flow_rl_v14_rewards as v14
    if getattr(context_module.flow_context, 'sandbox', False):
        return
    original = context_module.flow_context
    _ORIGINAL.update(flow_context=original, gap_plan=v14.gap_plan)
    import json as json_module
    import environments.highway_environment_v05 as core
    import environments.highway_flow_rl_v04_env as v04_env
    core.json = _Json(json_module)
    full_copy = v04_env.deepcopy

    def report_copy(value, memo=None):
        """The environment's record of a decision (its observation, target, plan and context before the action) is
        deep-copied into the car's report at every step; with a step's states it is handed over as it is."""
        if type(value) is dict and 'observation117' in value and isinstance(value.get('ego_state'), _Kept):
            return value
        return full_copy(value) if memo is None else full_copy(value, memo)
    v04_env.deepcopy = report_copy

    def flow_context(graph, ego, states):
        if not isinstance(states, (_States, _View)):
            return original(graph, ego, states)
        root = _root(states)
        key = ego['id']
        if dict.get(root, key) is not ego:
            return original(graph, ego, states)
        found = root.flows.get(key)
        if found is None:
            found = root.flows[key] = _Flow(original(graph, ego, states))
            found.plans = {}
        return found
    flow_context.sandbox = True
    context_module.flow_context = flow_context
    for name in ('environments.highway_flow_env', 'environments.highway_flow_rl_v04_env',
                 'environments.highway_flow_rl_v05_env', 'environments.highway_flow_rl_v06_env',
                 'environments.highway_flow_rl_v11_env', 'environments.highway_flow_rl_v14_env'):
        module = importlib.import_module(name)
        if getattr(module, 'flow_context', None) is original:
            module.flow_context = flow_context
    plan = v14.gap_plan

    def gap_plan(state, context, *, previous_plan=None, switch_margin=.10, settings=v14.SETTINGS):
        plans = getattr(context, 'plans', None)
        if plans is None or previous_plan is not None or not isinstance(state, _Kept):
            return plan(state, context, previous_plan=previous_plan, switch_margin=switch_margin, settings=settings)
        key = (id(state), switch_margin)
        found = plans.get(key)
        if found is None:
            found = plans[key] = (state, plan(state, context, switch_margin=switch_margin, settings=settings))
        return dict(found[1])
    gap_plan.sandbox = True
    v14.gap_plan = gap_plan
    _install_signed_progress()


def _install_signed_progress():
    """The merge context's `_signed_progress` (traffic/highway_merge_context.py) with the same answers and fewer
    lanes searched. For each car of ours that has a give-way entry on its route, it is asked about every car in the
    car's view, with that car's route and ours joined into one route. On the lane graph's cached `distances`
    (traffic/live_loop.cache_lane_graph) every such pair is a new route: the cache misses, searches every lane of
    both routes without limit (hundreds), keeps the few within `limit` and stores the rest. At 2,000 cars with
    1,814 policy cars this was most of the merge context, about a third of a step (scale-stress-v01).

    Here the search stops at the limit. Dijkstra's distance to a lane within the limit is the same number however
    far the search goes on (it is reached by the same path, summed in the same order, through lanes that are all
    nearer), so the lane found and its distance are the cached version's exactly: the same start (0 forward, the
    anchor's length backward), the same shift and the same test against `limit`. The backward search goes the
    anchor's length (plus 1 m) further, because its distances are shifted back by that length before the test.
    Before the cache is in place (the environment's first observation), the original runs as before.
    tests/test_scale.py compares the two on a scene's calls."""
    import traffic.highway_flow_context as flow_module
    import traffic.highway_merge_context as merge_module
    original = merge_module._signed_progress
    if getattr(original, 'sandbox', False):
        return
    _ORIGINAL['signed_progress'] = original

    def signed_progress(graph, anchor, other, route, limit):
        search = (getattr(graph, '_live_original', None) or {}).get('distances')
        if search is None or not math.isfinite(limit) or anchor not in graph.lanes:
            return original(graph, anchor, other, route, limit)
        combined = tuple(other['route']) + tuple(route)
        lid = other['lane_id']
        found = _limited(graph, search, anchor, combined, True, 0., limit)
        if lid in found:
            value = found[lid] + -0.
            if lid == anchor or value <= limit:
                return value + other['lane_position']
        length = graph.lanes[anchor]['length']
        found = _limited(graph, search, anchor, combined, False, length, limit + length + 1.)
        if lid in found:
            value = found[lid] + -(length - 0.)
            if lid == anchor or value <= limit:
                return -(value + graph.lanes[lid]['length'] - other['lane_position'])
        return None

    def _limited(graph, search, anchor, combined, forward, start, bound):
        """The search from `anchor` up to `bound`, kept per (anchor, route, direction) as the cached `distances` is
        (the same pair of cars asks again next step). A search kept with a larger bound answers a smaller one: every
        lane it holds within the smaller bound has the same distance."""
        memo = graph.__dict__.setdefault('_live_progress', {})
        key = (anchor, combined, forward)
        kept = memo.get(key)
        if kept is None or kept[0] < bound:
            reach = max(bound, PROGRESS_REACH_M)
            kept = memo[key] = (reach, search(anchor, start, combined, forward=forward, limit=reach))
        return kept[1]
    signed_progress.sandbox = True
    merge_module._signed_progress = signed_progress
    flow_module._signed_progress = signed_progress


class _NoJournal:
    """Stands in for the environment's per-step action journal (a gzip file that would grow without end)."""

    def write(self, text):
        return len(text)

    def close(self):
        return None


class _View(dict):
    """The cars near one car. Going through it gives those cars only; a lookup by name finds any car of the
    scene (`parent`: all of them), so a driver that remembers a car by name still finds it."""
    __slots__ = ('parent', '_occupancy')

    def __missing__(self, key):
        return self.parent[key]

    def __contains__(self, key):
        return dict.__contains__(self.parent, key)

    def get(self, key, default=None):
        return dict.get(self.parent, key, default)

    def __deepcopy__(self, memo):
        return self

    def occupancy(self, graph, ego_id):
        """ContinuousMotionLaneGraph.occupancy_states over this view's cars (built once)."""
        if self._occupancy is None or self._occupancy[0] != ego_id:
            expanded, aliases = dict(self), {}
            for vid, state in dict.items(self):
                if vid == ego_id:
                    continue
                for lane in graph.occupied_lanes(state)[1:]:
                    key = f'{vid}\x00occupied:{lane}'
                    position = (state['lane_position'] / graph.lanes[state['lane_id']]['length']
                                * graph.lanes[lane]['length'])
                    expanded[key] = dict(state, id=key, lane_id=lane, lane_position=position)
                    aliases[key] = vid
            self._occupancy = (ego_id, expanded, aliases)
        return self._occupancy[1], self._occupancy[2]


class _States(dict):
    """Every car's state after a SUMO step, with a grid to find the cars near one car.

    The environment and the driver search for a car's neighbours by going through every car of the scene, and for
    the car behind they measure a route distance to each one: on a corridor of 60 cars that is nothing, on the
    whole model with 1,500 it is most of a step. Here each policy car is handed the cars near it instead:
    - its lane neighbours (the environment's `_context`) among the cars within CONTEXT_M in a straight line. Exact:
      a neighbour counts only within 120 m of road between bumpers, and road distance is never less than the
      straight line;
    - everything else (the merge context, the driver's own searches) among the cars within FOCUS_M. A car further
      away than that is not seen (the module text says what that changes). The driver plans a merge within 250 m
      of its point. A view lists its cars in the order of the scene's own states.
    The environment copies the whole state every step for its reports (`deepcopy`); a step's states are never
    changed after the step (the next step builds new ones), so the copy is the object itself."""

    def __init__(self, states):
        super().__init__({vid: _Kept(state) for vid, state in states.items()})
        self._grid, self._views, self.flows = None, {}, {}

    def __deepcopy__(self, memo):
        return self

    def near(self, vid, radius):
        key = (vid, radius)
        view = self._views.get(key)
        if view is None:
            if self._grid is None:
                grid = self._grid = {}
                for order, (other, state) in enumerate(self.items()):
                    grid.setdefault((int(state['x'] // CELL_M), int(state['y'] // CELL_M)), []).append((order, other))
            me = self[vid]
            x, y, reach = me['x'], me['y'], int(radius // CELL_M) + 1
            cx, cy = int(x // CELL_M), int(y // CELL_M)
            view = _View()
            view.parent, view._occupancy = self, None
            limit = radius * radius
            found = []
            if (2 * reach + 1) ** 2 <= len(self._grid):
                cells = (self._grid.get((ix, iy), ()) for ix in range(cx - reach, cx + reach + 1)
                         for iy in range(cy - reach, cy + reach + 1))
            else:                                    # a radius wider than the scene: every cell there is
                cells = self._grid.values()
            for cell in cells:
                for order, other in cell:
                    state = self[other]
                    if (state['x'] - x) ** 2 + (state['y'] - y) ** 2 <= limit:
                        found.append((order, other, state))
            found.sort()                             # in the order of the scene's own states
            for _, other, state in found:
                dict.__setitem__(view, other, state)
            self._views[key] = view
        return view


def _root(states):
    return states.parent if isinstance(states, _View) else states


class SandboxRoadGrade:
    """traffic/road_grade.RoadGrade for the whole model (built by `road_grade`).

    A corridor's grade is read from the model lanes of that corridor, the two nearest in plan. On the whole model
    roads cross over each other, so each SUMO lane reads only the model lanes of its own way and of the ways that
    meet it at its two ends (a junction lane: the ways that meet at its junction). A junction lane of no length
    (the model's ways meet end to end at most joins) gets the height of its one point."""

    _made = {}

    @classmethod
    def make(cls, network_path, manifest_path=None, *, spec=None):
        from traffic import road_grade as G
        key = (str(network_path), json.dumps(spec, sort_keys=True, default=str))
        if key not in cls._made:
            cls._made[key] = cls._build(G, network_path, manifest_path, G.AMERICANO_V14 if spec is None else spec)
        return cls._made[key]

    @staticmethod
    def _build(G, network_path, manifest_path, spec):
        import numpy as np
        grade = G.RoadGrade(network_path, None, spec=spec)
        manifest = json.loads(Path(manifest_path).read_text(encoding='utf-8'))
        if manifest.get('network_sha256') != _digest(network_path):
            raise ValueError('The road model manifest belongs to a different network')
        root = Path(__file__).resolve().parents[1]
        lanegraph = json.loads((root / manifest['lanegraph']).read_text(encoding='utf-8'))
        points = {}
        for lane in lanegraph['lanes']:
            points.setdefault(f"w{lane['way']}", []).append(dict(points=[tuple(map(float, q)) for q in lane['pts']]))
        net = ET.parse(network_path).getroot()
        ends, at_node = {}, {}
        for edge in net.findall('edge'):
            if edge.get('function') != 'internal':
                ends[edge.get('id')] = (edge.get('from'), edge.get('to'))
                for node in ends[edge.get('id')]:
                    at_node.setdefault(node, set()).add(edge.get('id'))
        surfaces = {}

        def surface(ways):
            key = frozenset(ways)
            if key not in surfaces:
                surfaces[key] = G.ModelSurface({f'{w}:{i}': lane for w in sorted(key)
                                                for i, lane in enumerate(points[w])})
            return surfaces[key]
        for edge in net.findall('edge'):
            eid = edge.get('id')
            if edge.get('function') == 'internal':
                ways = at_node[eid[1:].rsplit('_', 1)[0]]
            else:
                ways = {eid} | at_node[ends[eid][0]] | at_node[ends[eid][1]]
            model = surface(ways)
            for lane in edge.findall('lane'):
                shape = [tuple(map(float, q.split(',')[:2])) for q in lane.get('shape').split()]
                length = float(lane.get('length'))
                s = np.arange(-G.BEFORE_M, length + G.AFTER_M + 1e-9, G.SAMPLE_M)
                try:
                    xy = G._walk(shape, s * G._shape_scale(shape, length))
                except ValueError:                       # a junction lane of no length
                    xy = np.repeat(np.asarray(shape[:1], float), len(s), axis=0)
                grade.profiles[lane.get('id')] = (s, model.heights(xy, limit=None))
        grade.info = dict(source='model lane graph (whole model, each lane from its own and its joining ways)',
                          lanes=len(grade.profiles), sample_m=G.SAMPLE_M)
        return grade


class SandboxGraph(ContinuousMotionLaneGraph):
    """The environment's lane graph on the whole model. See the module text ("Lane names", "Yield entries")."""

    def __init__(self, path, through_lanes=4, reference=None):
        super().__init__(path, through_lanes)
        self._beside, self._identity, self._going_on = {}, {}, {}
        for via, (a, b) in self.bindings.items():
            key = (self.lanes[a]['edge'], self.lanes[a]['index'], self.lanes[b]['edge'])
            self._beside.setdefault(key, []).append(via)
        # lane to lane: the lanes a lane leads to, junction lanes skipped
        self.links = {lid: [] for lid, lane in self.lanes.items() if not lane['internal']}
        for via, (a, b) in self.bindings.items():
            if b not in self.links[a]:
                self.links[a].append(b)
        for lid in self.links:
            for target in self.successors[lid]:
                if not self.lanes[target]['internal'] and target not in self.links[lid]:
                    self.links[lid].append(target)
            self.links[lid].sort()
        states = {(c.get('from'), c.get('fromLane'), c.get('to'), c.get('toLane')): c.get('state')
                  for c in ET.parse(path).getroot().findall('connection')}
        if reference is not None:
            cut = ContinuousMotionLaneGraph(str(reference), through_lanes)
            entries = {}
            for source, entry in cut.yield_entries.items():
                for lane in (source, entry['target'], entry.get('via')):
                    if lane is None:
                        continue
                    if lane not in self.lanes or abs(self.lanes[lane]['length'] - cut.lanes[lane]['length']) > .5:
                        raise ValueError(f'{reference}: lane {lane} of a yield entry differs from the live network')
                a, b = source.rsplit('_', 1), entry['target'].rsplit('_', 1)
                entries[source] = dict(entry, zipper=states.get((a[0], a[1], b[0], b[1])) == 'Z')
            self.yield_entries = entries
        # A route may not end on a way with a lane that gives way: the environment's merge context needs the lane
        # the entry leads to on the route as well ("Minor link target absent from connected route").
        self.entry_edges = {self.lanes[source]['edge'] for source in self.yield_entries}
        # The lanes of a "ramp": a lane that gives way, and back from it the lanes that lead only to it, RAMP_TRIP_M
        # at most. A policy car on one is a merging car, as a car on a corridor's ramp is (SandboxEnv.trips).
        self.ramp_lanes = {}
        for source in sorted(self.yield_entries):
            lane, run = source, 0.
            while lane is not None and lane not in self.ramp_lanes:
                self.ramp_lanes[lane] = source
                run += self.lanes[lane]['length']
                if run >= RAMP_TRIP_M:
                    break
                before = [a for a, after in self.links.items() if lane in after]
                lane = before[0] if len(before) == 1 and self.links[before[0]] == [lane] else None
        # `allowed(route)` by index (see `allowed`)
        self._lanes_of_edge, self._bound_by_pair = {}, {}
        for lid, lane in self.lanes.items():
            self._lanes_of_edge.setdefault(lane['edge'], []).append(lid)
        for lid, (a, b) in self.bindings.items():
            self._bound_by_pair.setdefault((self.lanes[a]['edge'], self.lanes[b]['edge']), []).append(lid)
        self.conflict_m = self._conflicts(path)
        self.crossing, self.parting = self._crossings(path), self._partings(path)
        self.guarded = dict(self.parting)
        for lane, start in self.crossing.items():
            self.guarded[lane] = min(start, self.guarded.get(lane, math.inf))

    def allowed(self, route):
        """The same set as traffic/i110_policy_interface.LaneGraph.allowed (the lanes of the route's ways, and the
        junction lanes that join two consecutive ways of it), looked up by way instead of by going through every
        lane of the model. The original goes through all of the whole model's lanes and bindings, and tests each
        lane's way against the route list, at every call: at 2,000 cars with 1,780 policy cars that was 92% of the
        scene's start and about 36% of a step (py-spy). Only `distances` uses it, and it sorts what it takes from
        it, so the order of the set does not matter (tests/test_scale.py compares the two on every lane)."""
        lanes_of, bound = self._lanes_of_edge, self._bound_by_pair
        out = set()
        for edge in set(route):
            out.update(lanes_of.get(edge, ()))
        for pair in set(zip(route, route[1:])):
            out.update(bound.get(pair, ()))
        return out

    def _crossings(self, path):
        """{lane: from which position on it} for the lanes of, and the GUARD_M of road before, a junction where two
        paths cross on their way to different lanes.

        The benchmark's roads have merges only: two lanes into one, which the environment's give-way entry and the
        driver's merge plan handle. The model's loop lead road n129 funnels two 4-lane roads into 5 lanes over 62 m
        with three pairs of paths crossing (the model's own lane links). Nothing in the environment or the driver
        sees a car on a crossing path, so there SUMO drives a policy car, by its junction rules
        (SandboxEnv._guard)."""
        root = ET.parse(path).getroot()
        links = {}
        for connection in root.iter('connection'):
            via = connection.get('via')
            if via and not connection.get('from').startswith(':'):
                node, edge, lane = via[1:].rsplit('_', 2)
                links.setdefault(node, {})[int(edge) + int(lane)] = connection
        lanes = {}
        for junction in root.iter('junction'):
            here = links.get(junction.get('id'))
            if not here:
                continue
            crossing = set()
            for request in junction.findall('request'):
                i = int(request.get('index'))
                for k, bit in enumerate(request.get('foes')[::-1]):
                    if bit == '1' and i in here and k in here and \
                            (here[i].get('to'), here[i].get('toLane')) != (here[k].get('to'), here[k].get('toLane')):
                        crossing |= {i, k}
            if not crossing:
                continue
            for connection in here.values():      # every path of the junction: the merging ones meet the crossing ones
                self._guard_back(lanes, connection, GUARD_M)
        return lanes

    def _guard_back(self, lanes, connection, reach):
        """Into `lanes` ({lane: from which position}): the junction lane of `connection` and the `reach` metres of
        road before it."""
        source = f"{connection.get('from')}_{connection.get('fromLane')}"
        lanes[connection.get('via')] = 0.
        todo = [(source, 0.)]
        while todo:
            lane, run = todo.pop()
            length = self.lanes[lane]['length']
            start = max(0., length - (reach - run))
            if lane in lanes and lanes[lane] <= start:
                continue
            lanes[lane] = start
            if run + length < reach:
                for via, (before, after) in self.bindings.items():
                    if after == lane:
                        lanes[via] = 0.
                        todo.append((before, run + length + self.lanes[via]['length']))

    def _partings(self, path):
        """{lane: from which position on it} for the junction lanes of, and the PART_M of road before, every place
        where two paths leave one lane for different ways (the middle lane of a road that splits).

        The two paths start as one and part slowly: at node n102 they are 40 m long and end 4 m apart, so a car
        standing on the first 20 m of one is in the way of a car taking the other. They are different lanes, so
        neither the environment nor the driver sees that car as the car ahead: with 2,000 cars, when a queue stood
        back through n102, policy cars drove into SUMO cars there five times in ten minutes (10 to 19 mph into
        cars at 0 to 6 mph). SUMO's own cars stop behind such a car. So there SUMO drives a policy car, as at a
        crossing (SandboxEnv._guard): in a two-car check SUMO's follower stopped 2.5 m behind a car held 7, 12
        and 18 m into the other path, and a car told to keep its speed hit it each time."""
        root = ET.parse(path).getroot()
        leaving = {}
        for connection in root.iter('connection'):
            if connection.get('via') and not connection.get('from').startswith(':'):
                leaving.setdefault((connection.get('from'), connection.get('fromLane')), []).append(connection)
        lanes = {}
        for paths in leaving.values():
            if len({c.get('to') for c in paths}) > 1:
                for connection in paths:
                    self._guard_back(lanes, connection, PART_M)
        return lanes

    def _conflicts(self, path, spacing_m=2.9):
        """{shared lane: metres before its start where a give-way lane's path and the other path into it are
        `spacing_m` apart}: traffic/ramp_driver.conflict_from_geometry's measure, for every merge of the network
        (that function reads a corridor's lanes by name)."""
        root = ET.parse(path).getroot()
        shapes = {lane.get('id'): [tuple(map(float, q.split(',')[:2])) for q in lane.get('shape').split()]
                  for lane in root.iter('lane')}
        into = {}
        for via, (a, b) in self.bindings.items():
            into.setdefault(b, []).append((a, via))
        out = {}
        for source, entry in self.yield_entries.items():
            target = entry['target']
            others = [(a, via) for a, via in into.get(target, ()) if a != source]
            if not others or not entry.get('via'):
                continue
            ramp = shapes[source] + shapes[entry['via']]
            main = shapes[others[0][0]] + shapes[others[0][1]]
            cum = [0.]
            for a, b in zip(ramp, ramp[1:]):
                cum.append(cum[-1] + math.dist(a, b))

            def point(d):
                at = cum[-1] - d
                for i in range(len(ramp) - 1):
                    if cum[i] <= at <= cum[i + 1]:
                        f = (at - cum[i]) / max(cum[i + 1] - cum[i], 1e-9)
                        return (ramp[i][0] + f * (ramp[i + 1][0] - ramp[i][0]),
                                ramp[i][1] + f * (ramp[i + 1][1] - ramp[i][1]))
                return None

            def spacing(q):
                best = math.inf
                for a, b in zip(main, main[1:]):
                    ax, ay = b[0] - a[0], b[1] - a[1]
                    t = max(0., min(1., ((q[0] - a[0]) * ax + (q[1] - a[1]) * ay) / max(ax * ax + ay * ay, 1e-12)))
                    best = min(best, math.dist(q, (a[0] + t * ax, a[1] + t * ay)))
                return best
            d, found = 0., None
            while d <= cum[-1]:
                q = point(d)
                if q is not None and spacing(q) >= spacing_m:
                    found = float(math.ceil(d))
                    break
                d += .1
            out[target] = float(math.floor(cum[-1])) if found is None else found
        return out

    def occupancy_states(self, states, ego_id=None):
        """The cars near `ego_id` with their second lanes (see _States), when the environment's states are given."""
        if ego_id is not None and isinstance(states, _View):
            return states.occupancy(self, ego_id)
        if ego_id is not None and isinstance(states, _States):
            return states.near(ego_id, FOCUS_M).occupancy(self, ego_id)
        return super().occupancy_states(states, ego_id)

    def identity(self, lid):
        found = self._identity.get(lid)
        if found is None:
            found = self._identity[lid] = self._identify(lid)
        return dict(found)

    def _identify(self, lid):
        lane = self.lanes[lid]
        if lane['internal']:
            binding = self.bindings.get(lid)
            if not binding:
                return {'kind': 'internal_unknown', 'id': lid}
            a, b = (self.identity(x) for x in binding)
            return a if a == b else dict(kind='transition', source=a, destination=b)
        if lid in self.ramp_lanes:
            return dict(kind='ramp', edge=lane['edge'], index=lane['index'])
        return dict(kind='through', index_from_right=lane['index'])

    def adjacent(self, lid, delta):
        lane = self.lanes[lid]
        if not lane['internal']:
            return super().adjacent(lid, delta)
        binding = self.bindings.get(lid)
        if not binding:
            return None, False
        a, b = binding
        target = self.lanes[a]['index'] + delta
        if not 0 <= target < len(self.edges[self.lanes[a]['edge']]):
            return None, True
        choices = self._beside.get((self.lanes[a]['edge'], target, self.lanes[b]['edge']), ())
        return (choices[0], True) if len(choices) == 1 else (None, False)

    # routes along a lane ------------------------------------------------------------------------------------------
    def going_on(self, keep):
        """The lanes of `keep`'s ways from which a car can drive on for ever without a lane change: each has a link
        to another such lane. The rest lead, by their own links, only to a way off the model (an exit) or to a
        lane's end: 47 of the model's 296 circulating lanes, the right lane of two loops among them."""
        key = frozenset(keep)
        found = self._going_on.get(key)
        if found is None:
            lanes = {lane for edge in key for lane in self.edges[edge]}
            while True:
                dead = {lane for lane in lanes if not any(nxt in lanes for nxt in self.links[lane])}
                if not dead:
                    break
                lanes -= dead
            found = self._going_on[key] = frozenset(lanes)
        return found

    def lane_route(self, lane, rng, keep, planned=(), edges=ROUTE_EDGES):
        """Ways ahead of `lane` (a normal lane), the lane's own way first, following the lane's links to lanes that
        go on around the model (`going_on`): where a lane leads to two ways, the planned one (`planned`: the car's
        ways ahead as they stand) if it is one of them, else one at random. Where the car's lane leads only off the
        model, the route goes on from the nearest lane beside it that does not, from that way on (the car has to
        change lane, and is told so as early as can be). Where no lane of the way goes on (a ramp that feeds an
        exit-only lane), any link to a circulating way will do. `keep`: the ways a car may be sent to (the
        circulating ones). Returns (ways, lanes: the lane the route takes on each way)."""
        planned = list(planned)
        on = self.going_on(keep)
        ways, lanes = [self.lanes[lane]['edge']], [lane]
        while len(ways) < edges or (ways[-1] in self.entry_edges and len(ways) < edges + 8):
            current = lanes[-1]
            members = self.edges[self.lanes[current]['edge']]
            index = self.lanes[current]['index']
            options = []
            for wanted in (lambda l: l in on, lambda l: self.lanes[l]['edge'] in keep):
                options = [l for l in self.links[current] if wanted(l)]
                if not options:                  # go on from the nearest lane beside it that has such a link
                    beside = sorted((abs(self.lanes[m]['index'] - index), m) for m in members
                                    if any(wanted(l) for l in self.links[m]))
                    if beside:
                        options = [l for l in self.links[beside[0][1]] if wanted(l)]
                if options:
                    break
            if not options:
                break
            want = planned[len(ways)] if len(ways) < len(planned) else None
            chosen = [l for l in options if self.lanes[l]['edge'] == want]
            pick = chosen[0] if chosen else rng.choice(options)
            ways.append(self.lanes[pick]['edge'])
            lanes.append(pick)
        return ways, lanes

    def follows(self, lane, ways):
        """Number of ways of `ways` (the car's ways ahead, its own first) the car reaches by staying in its lane's
        links, and whether the lane it stops in has a link at all (False: its lane ends there)."""
        current, count = lane, 1
        for way in ways[1:]:
            step = [l for l in self.links[current] if self.lanes[l]['edge'] == way]
            if not step:
                return count, bool(self.links[current])
            current, count = step[0], count + 1
        return count, True


def sumo_driver(profile, seed, slot, drivers=None):
    """One SUMO car's own settings: its type's (`profile`: tau, accel, decel, speedFactor and whatever else the
    type sets) with the car's draws (DRIVERS). The draw depends on the scene's seed and the car's place number only,
    so a car drives the same way whichever cars are the policy's.

    The car's top speed is the benchmark's 60 mph times its speed draw, so a fast driver does go faster than 60 mph
    on a main lane and a slow one slower: with the one top speed every type has, a draw over 1 changed nothing there
    (the environment sets every lane's limit to 60 mph at most)."""
    d = DRIVERS if drivers is None else drivers
    if d.get('traits'):          # a trait set of traffic/driver_traits.py: drawn there, from the set alone
        from traffic import driver_traits
        return driver_traits.draw(d, profile, seed, slot)
    rng = random.Random(f'{DRIVER_SALT}:{d.get("draws", d["name"])}:{int(seed)}:{slot}')
    while True:
        f = rng.gauss(1., d['speed_dev'])
        if d['speed_cut'][0] <= f <= d['speed_cut'][1]:
            break
    out = dict(profile)
    out.update(speedFactor=round(profile['speedFactor'] * f, DRIVER_DIGITS), maxSpeed=round(CAP * f, DRIVER_DIGITS),
               tau=round(profile['tau'] * rng.uniform(*d['tau']), DRIVER_DIGITS),
               accel=round(profile['accel'] * rng.uniform(*d['accel']), DRIVER_DIGITS),
               decel=round(profile['decel'] * rng.uniform(*d['decel']), DRIVER_DIGITS),
               lcSpeedGain=round(rng.uniform(*d['lc_speed_gain']), DRIVER_DIGITS))
    out['draw'] = round(f, 4)
    return out


def place(graph, keep, total, ours, seed, road_share=None, cars_per_km=None, start=None):
    """Start places for `total` cars over every circulating lane, `ours` of them the policy's, spread evenly, or,
    with `road_share` (low, high), each way's places taken with its own weight drawn between the two, so some roads
    start fuller than others. With `cars_per_km` ({way: cars per lane-km}, `route_shares`) a way's places are
    taken in proportion to the cars it holds in the long run, so the scene does not start with its quiet roads as
    full as its busy ones and spend its first minutes evening that out.

    As the SUMO-only scene places them (traffic/la_live.LaLive._place): places START_GAP_M apart bumper to bumper,
    in random order, each at least START_END_M before its lane's end, with START_AHEAD_M of road ahead along the
    lane's own links. The policy's cars are drawn among the places on lanes that go on around the model
    (`SandboxGraph.going_on`). Returns rows: dict(vehicle_id, controlled, lane_id, edge, lane, position, speed,
    ways)."""
    rng = random.Random(seed)
    pitch = LENGTH + START_GAP_M
    spots = []
    for edge in sorted(keep):
        for lane in graph.edges[edge]:
            length = graph.lanes[lane]['length']
            usable = length - 2 * pitch
            if usable <= 0:
                continue
            if start is not None:
                # random places (traffic/driver_traits.START_RANDOM): anywhere along the lane's usable stretch, each
                # lane with as many candidates as cars `min_gap_m` apart would fit; `free` below keeps that gap
                scatter = random.Random(f'{DRIVER_SALT}:{start.get("draws", start["name"])}:{int(seed)}:{lane}')
                for k in range(int(usable // (LENGTH + start['min_gap_m'])) + 1):
                    spots.append((lane, round(pitch + LENGTH + scatter.uniform(0., usable), 2)))
                continue
            for k in range(int(usable // pitch) + 1):
                spots.append((lane, pitch + k * pitch + LENGTH))
    rng.shuffle(spots)
    taken = {}

    def free(lane, position):
        """Random places only: no car already placed on the lane within a car's length plus the smallest gap."""
        if start is None:
            return True
        near = LENGTH + start['min_gap_m']
        if graph.lanes[lane]['length'] - position < start.get('end_clear_m', 0.):
            return False        # too near the lane's end to stop there if its first goal leads off another lane
        if any(abs(position - other) < near for other in taken.get(lane, ())):
            return False
        taken.setdefault(lane, []).append(position)
        return True
    if road_share is not None or cars_per_km is not None:
        weights = random.Random(f'{DRIVER_SALT}:roads:{int(seed)}')
        weight = {edge: (weights.uniform(*road_share) if road_share is not None else 1.)
                  * (max(cars_per_km.get(edge, 0.), 1e-3) if cars_per_km is not None else 1.) for edge in sorted(keep)}
        # weighted order without replacement: the place with the smallest -log(u) / weight comes first
        order = random.Random(f'{DRIVER_SALT}:order:{int(seed)}')
        spots = [spot for _, spot in sorted(
            ((-math.log(1. - order.random()) / weight[graph.lanes[spot[0]]['edge']], spot) for spot in spots),
            key=lambda pair: pair[0])]
    def start_row(lane, position):
        length = graph.lanes[lane]['length']
        if length - position < START_END_M:
            return None
        ways, lanes = graph.lane_route(lane, rng, keep)
        ahead = length - position + sum(graph.lanes[l]['length'] for l in lanes[1:])
        if len(ways) < ROUTE_MIN_AHEAD or ahead < START_AHEAD_M:
            return None
        # no lane change needed for START_AHEAD_M: the lane's own links reach that far
        reach, current = length - position, lane
        for nxt in lanes[1:]:
            if nxt not in graph.links[current]:
                break
            reach, current = reach + graph.lanes[nxt]['length'], nxt
            if reach >= START_AHEAD_M:
                break
        if reach < START_AHEAD_M:
            return None
        speed = min([START_SPEED] + [.9 * graph.speed_limits[l] for l in lanes[:3]])
        return lane, position, speed, ways
    chosen, used = [], len(spots)
    for at, (lane, position) in enumerate(spots):
        if len(chosen) == total:
            used = at
            break
        row = start_row(lane, position)
        if row is not None and free(lane, position):
            chosen.append(row)
    # the policy's cars start on lanes that go on around the model (no lane change is forced on them at the start)
    on = graph.going_on(keep)
    able = [k for k, row in enumerate(chosen) if row[0] in on]
    if len(able) < ours:
        # more policy cars are asked for than there are cars on their lanes (a share near 100%): places on the
        # other lanes are given up, the last drawn first, for the next places on the policy's lanes
        spare = [k for k, row in enumerate(chosen) if row[0] not in on]
        for lane, position in spots[used:]:
            if len(able) >= ours or not spare:
                break
            if lane not in on:
                continue
            row = start_row(lane, position)
            if row is not None and free(lane, position):
                k = spare.pop()
                chosen[k] = row
                able.append(k)
    mine = set(rng.sample(able, min(ours, len(able))))
    rows, agent = [], 0
    profiles = sorted(PROFILES)
    for k, (lane, position, speed, ways) in enumerate(chosen):
        controlled = k in mine
        vid = f'agent_{agent}' if controlled else f'sumo_{k}'
        agent += int(controlled)
        rows.append(dict(slot=f'sandbox_{k}', route='main', edge=graph.lanes[lane]['edge'],
                         lane=graph.lanes[lane]['index'], lane_id=lane, position=float(position), speed=float(speed),
                         depart=0., initial_cohort=True, driver_profile=None if controlled else profiles[k % 3],
                         vehicle_id=vid, controlled=controlled, ways=list(ways)))
        if start is not None and start.get('speed'):
            rows[-1]['depart_speed'] = start['speed']      # e.g. 'max': SUMO's fastest safe speed behind its leader
    return rows


def write_demand(path, rows, seed, *, controlled_car_follow_model='ACC', profiles=None, manifest=None,
                 drivers=None, shares=None):
    """The routes file of a sandbox scene: the benchmark's vehicle types and every car with its own route. SUMO's
    cars get a random route over the circulating ways (they change lanes by SUMO's model); the policy's keep the
    route along their lane that `place` gave them. With `drivers` (DRIVERS) each of SUMO's cars has a type of its
    own, named `<its driver type>.<its id>`, with the values `sumo_driver` drew; the row keeps them as `driver`."""
    rng = random.Random(seed + 7919)
    root = ET.Element('routes')
    vehicle_types(root, controlled_car_follow_model, profiles)
    by_name = PROFILES if profiles is None else profiles
    common = {key: value for key, value in root.find("vType[@id='native_balanced']").attrib.items()
              if key not in ('id', *by_name['native_balanced'])}
    for row in sorted(rows, key=lambda r: (r['edge'], -r['position'], r['lane'])):
        if drivers is not None and not row['controlled']:
            own = sumo_driver(by_name[row['driver_profile']], seed, row['slot'], drivers)
            row['driver'] = dict(own, type=f"{row['driver_profile']}.{row['vehicle_id']}")
            kind = ET.SubElement(root, 'vType', id=row['driver']['type'],
                                 **dict(common, **{key: str(value) for key, value in own.items()
                                                   if key not in ('draw', 'params')}))
            for key, value in own.get('params', {}).items():
                ET.SubElement(kind, 'param', key=key, value=str(value))
    for row in sorted(rows, key=lambda r: (r['edge'], -r['position'], r['lane'])):
        ways = row['ways'] if row['controlled'] or manifest is None else \
            next_ways(manifest, row['ways'][:2], rng, shares)
        kind = 'controlled' if row['controlled'] else row.get('driver', {}).get('type', row['driver_profile'])
        vehicle = ET.SubElement(root, 'vehicle', id=row['vehicle_id'], type=kind,
                                depart='0.0', departLane=str(row['lane']), departPos=f'{row["position"]:.2f}',
                                departSpeed=row.get('depart_speed') or f'{row["speed"]:.2f}')
        ET.SubElement(vehicle, 'route', edges=' '.join(ways))
        for key, value in (('research.origin', 'sandbox'), ('research.population_slot', row['slot']),
                           ('research.initial_cohort', 'true')):
            ET.SubElement(vehicle, 'param', key=key, value=value)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    scenario = dict(schema=SCHEMA, staged=True, name='la-sandbox', physical_seed=int(seed), traffic_mode='initial',
                    total=len(rows), ours=sum(r['controlled'] for r in rows),
                    description='Whole LA model, every car placed once and circulating; not a benchmark row.')
    return DemandManifest(rows, scenario)


class SandboxEnv(LiveLoopEnv):
    """The live scene's environment on the whole model: every car placed once, none recycled."""

    sandbox_rows = ()            # the scene's cars (`place`), set before reset
    sandbox_manifest = None      # the network's manifest (its circulating ways)
    sandbox_drivers = None       # SUMO's drivers one by one (DRIVERS), or None: three types, every car of a type alike
    sandbox_shares = None        # where a way leads to two, the share of SUMO's cars for each (`route_shares`)
    sandbox_approaches = None    # ...and which of the two a car takes by the lane it is in (`approaches`)
    route_goals = None           # traffic/route_guard.GoalRoutes: fixed routes for the policy cars, or None

    def _controlled_agents(self):
        return tuple(r['vehicle_id'] for r in self.sandbox_rows if r['controlled'])

    def _apply_episode_speed_limit(self):
        """With a driver set whose `limits` is 'network' (traffic/driver_traits.LIMITS_NETWORK), every lane gets the
        network's own limit back after the benchmark's 60 mph ceiling was applied: the model's mainline is 65 mph
        and its ramps and connectors 45 mph (OpenStreetMap's tags), which the ceiling had cut to 60 and 45."""
        super()._apply_episode_speed_limit()
        if (self.sandbox_drivers or {}).get('limits') != 'network' or getattr(self, '_network_limits', False):
            return
        if not getattr(self, '_speed_limits_applied', False):
            return
        import xml.etree.ElementTree as ET
        native = {lane.get('id'): float(lane.get('speed')) for lane in ET.parse(self.network).getroot().iter('lane')}
        lane_api = self.conn.lane
        for lane_id in lane_api.getIDList():
            if lane_id in native and abs(lane_api.getMaxSpeed(lane_id) - native[lane_id]) > 1e-6:
                lane_api.setMaxSpeed(lane_id, native[lane_id])
                self.graph.speed_limits[lane_id] = native[lane_id]
        self._network_limits = True

    def _sumo_extra_args(self):
        args = list(super()._sumo_extra_args())
        if (self.sandbox_drivers or {}).get('pass_on_right'):
            args += ['--lanechange.overtake-right', 'true']
        return args

    def _write_demand(self, path, seed):
        self.population_manifest = write_demand(
            path, self.sandbox_rows, self.live_seed or seed,
            controlled_car_follow_model=getattr(self, 'controlled_car_follow_model', 'ACC'),
            profiles=self.human_profiles, manifest=self.sandbox_manifest, drivers=self.sandbox_drivers,
            shares=self.sandbox_shares)
        self.merge_agents = ()

    def _advance(self):
        result = super()._advance()
        if FAST:
            self.states = _States(self.states)
        self._context_memo = {}
        if FAST:
            helpers = getattr(self, 'helpers', None)
            previous = getattr(self, 'previous', None)
            if helpers is not None and previous and len(self.agents) >= WORKERS_FROM:
                helpers.fill(self.states, {a: previous[a][0] for a in self.agents if a in previous},
                             self.time - self.start_time, self.horizon * .1, self._context_memo)
        if getattr(self, '_guarded', None) is not None:
            self._guard()
        if JUNCTION_HOLD:
            self._junction_hold()
        return result

    def _junction_hold(self):
        """No lane change starts so late before a junction of NO_CHANGE_FROM that it would end inside it (see
        JUNCTION_HOLD)."""
        v, edge = self.conn.vehicle, self.conn.edge
        lengths = self.__dict__.setdefault('_hold_lengths', {})
        counts = self.__dict__.setdefault('junction_hold_counts', {'held_car_steps': 0, 'cars': 0})
        seen = self.__dict__.setdefault('_hold_seen', set())
        for way in NO_CHANGE_FROM:
            try:
                cars = edge.getLastStepVehicleIDs(way)
            except Exception:
                continue
            for car in cars:
                try:
                    lane = v.getLaneID(car)
                    length = lengths.get(lane)
                    if length is None:
                        length = lengths[lane] = self.conn.lane.getLength(lane)
                    left = length - v.getLanePosition(car)
                    if left > JUNCTION_HOLD_M + JUNCTION_HOLD_S * v.getSpeed(car):
                        continue
                    if abs(v.getLateralLanePosition(car)) > .15:
                        counts['mid_change_car_steps'] = counts.get('mid_change_car_steps', 0) + 1
                        continue                  # a change begun before the hold: it ends before the junction
                    v.changeLane(car, v.getLaneIndex(car), JUNCTION_HOLD_KEEP_S)
                except Exception:
                    continue
                counts['held_car_steps'] += 1
                if car not in seen:
                    seen.add(car)
                    counts['cars'] += 1

    def step(self, actions):
        """The environment's step. It ends every car's episode when any two cars of the scene touch; here the scene
        goes on, so the cars on the road stay under the policy (the contact is counted in the scene's health)."""
        result = super().step(actions)
        present = [a for a in self.possible_agents if a in self.states]
        if len(present) != len(self.agents):
            self.agents = present
            for agent in present:                    # the ended episode closed every car's trip record
                merging = self.graph.ramp_lanes.get(self.states[agent]['lane_id']) is not None
                self._new_record(agent, merging)
            self.obs = self._observations()
            self._loop['kept_after_contact'] += 1
        return result

    def _lane_rejection_causes(self, agent, context, delta):
        """The environment's own reasons to refuse a lane change, and one more with LANE_CLAIMS on: another policy car
        is already moving into the same lane beside this one ('lane_claimed'). Each policy car checks the target
        lane's cars, but a car that is still in the next lane over, on its way into the same lane, is not in the
        target lane yet. At 100% share with 1,000 and 2,000 cars, pairs of policy cars placed level with each other
        two lanes apart both moved into the empty lane between them and touched 2.4 s in (scale-stress-v01). The
        environment starts each car's manoeuvre in turn within a step, so the first car to ask keeps the lane and
        a car level with it waits; it may ask again next step."""
        causes = super()._lane_rejection_causes(agent, context, delta)
        if delta and LANE_CLAIMS and not causes and self.maneuvers:
            claim = self._lane_claimed(agent, delta)
            if claim is not None:
                causes = list(causes) + ['lane_claimed']
                loop = getattr(self, '_loop', None)
                if loop is not None:
                    loop['lane_claimed'] = loop.get('lane_claimed', 0) + 1
        return causes

    def _lane_claimed(self, agent, delta):
        """The policy car already moving into the lane this car would move into, level with it (bumper to bumper
        within LANE_CLAIM_S of the slower car's speed plus LANE_CLAIM_M), or None."""
        state = self.states[agent]
        target, known = self.graph.adjacent(state['lane_id'], delta)
        if target is None:
            return None
        lanes = self.graph.lanes
        edge = lanes[state['lane_id']]['edge']
        for other, maneuver in self.maneuvers.items():
            if other == agent or maneuver['target_lane'] != target:
                continue
            o = self.states.get(other)
            if o is None or lanes[o['lane_id']]['edge'] != edge:
                continue
            ahead = o['lane_position'] - state['lane_position']
            length = o['length'] if ahead >= 0. else state['length']
            gap = abs(ahead) - length
            if gap < LANE_CLAIM_M + LANE_CLAIM_S * min(state['speed'], o['speed']):
                return other
        return None

    def _merged_for(self, agent):
        """Seconds since the car's merge was complete (0 if it is not a merging car, or has not merged yet)."""
        tracker = self.merge_trackers.get(agent)
        done = tracker.merge_complete_time_s if tracker is not None else None
        return 0. if done is None else self.time - done

    def trim(self):
        """Cut back what the environment records at every step for an episode's report. An episode has an end; this
        scene has none, and nothing here reads the records (measured before this: 0.7 MB a step at 600 cars, and a
        step that got slower by the minute). Kept: each car's last row (the next step compares with it)."""
        for trace in self.flow_metrics.traces.values():
            del trace[:-1]
        del self.occupancy_samples[:-1]
        present = self.states
        for store in (self.flow_metrics.traces, self.flow_metrics.previous_commands,
                      self.flow_metrics.native_intervals):
            for vid in [vid for vid in store if vid not in present]:
                del store[vid]
        for log in (getattr(self, 'fixture_event_log', None), getattr(self, 'v14_cut_in_metrics', {}).get('events')):
            if isinstance(log, list):
                del log[:-200]

    def _new_record(self, agent, merging):
        from traffic.highway_v05_metrics import PostMergeTracker
        tracker = PostMergeTracker(vehicle_id=agent, window_s=self.stabilization_seconds)
        self.route_trackers[agent] = tracker
        self.merge_agents = tuple(a for a in self.merge_agents if a != agent) + ((agent,) if merging else ())
        if merging:
            self.merge_trackers[agent] = tracker
        else:
            self.merge_trackers.pop(agent, None)
        getattr(self, '_window_interventions', {}).pop(agent, None)

    def _guard(self):
        """Near a junction where paths cross (SandboxGraph._crossings), and on a lane two paths leave for different
        ways (SandboxGraph._partings), SUMO drives a policy car: its own speed mode
        (safe speed, right of way at junctions) and its own car-following, the policy's acceleration command left
        out (_Vehicles). Elsewhere the environment's control modes, as at a reset."""
        guarded, v = self.graph.guarded, self.conn.vehicle
        if not guarded:
            return
        for agent in self.agents:
            state = self.states.get(agent)
            if state is None:
                continue
            inside = state['lane_position'] >= guarded.get(state['lane_id'], math.inf)
            if inside != (agent in self._guarded):
                v.setSpeedMode(agent, GUARD_SPEED_MODE if inside else CONTROL['speed_mode'])
                (self._guarded.add if inside else self._guarded.discard)(agent)
                self._loop['guarded'] += int(inside)

    def _context(self, a):
        """The environment's own (traffic/i110_policy_interface.LaneGraph.observe), among the cars within CONTEXT_M
        of the car, and worked out once per step and request (it is asked for about eight times a step)."""
        states = self.states
        if not isinstance(states, (_States, _View)):
            return super()._context(a)
        key = (a, self.previous[a][0])
        found = self._context_memo.get(key)
        if found is None:
            found = self._context_memo[key] = self.graph.observe(
                a, _root(states).near(a, CONTEXT_M), self.time - self.start_time, self.horizon * .1,
                self.previous[a][0])
        return found

    def trips(self):
        """A policy car that has come onto a give-way lane starts a merge trip: a new trip record that marks it a
        merging car, as the live corridor gives a car put back on its ramp (traffic/live_loop.LiveLoopEnv.loop_tick,
        step 2). The environment's merge-speed target is worked out for merging cars only. Returns the cars that
        started one, with their first observation of the trip; the caller clears the driver's memory of them."""
        graph, started = self.graph, []
        for agent in self.agents:
            state = self.states.get(agent)
            if state is None:
                continue
            lane = state['lane_id']
            source = graph.ramp_lanes.get(lane)
            trip = self._trip.get(agent)
            if source is not None and (trip is None or trip[0] != source):
                self._trip[agent] = (source, self.time)
                started.append(agent)
            elif source is None and trip is not None and trip[0] is not None \
                    and not graph.lanes[lane]['internal']:
                self._trip[agent] = (None, trip[1])      # through the merge: the same ramp may start a new trip
            elif trip is None or (trip[0] is None and agent not in self.maneuvers
                                  and (self.time - trip[1] > TRACKER_S or self._merged_for(agent) > TRIP_END_S)):
                # no merge for a long while, or its merge is done and graded: a fresh record that is not a merging
                # car's. The environment keeps every sample of a merging car since its merge, and goes through
                # them at every step.
                self._trip[agent] = (None, self.time)
                self._new_record(agent, False)
        if not started:
            return {}
        for agent in started:
            self._new_record(agent, True)
            for memory in ('_faded', '_target_inputs', '_augmented'):
                getattr(self, memory, {}).pop(agent, None)
        everyone, self.agents = self.agents, started
        try:
            raw = self._observations()
        finally:
            self.agents = everyone
        self.obs.update(raw)
        self._loop['trips'] += len(started)
        return self._augment(self._fade({agent: raw[agent] for agent in started}))

    def loop_setup(self, rng):
        self.ledger = _OpenLedger()
        if self.journal is not None:
            self.journal.close()
        self.journal = _NoJournal()
        self._trip, self._guarded = {}, set()
        lanes = self.graph.lanes
        self.conn = _Connection(self.conn, self._guarded, snapshot=FAST, way_m={
            way: lanes[ids[0]]['length'] for way, ids in self.graph.edges.items() if ids})
        _Json.quiet = True
        cache_lane_graph(self.graph)
        if FAST:
            # the live loop's per-step occupancy cache covers every car of the scene; the graph's own is local
            self.graph.__dict__.pop('occupancy_states', None)
        self._keep = set(self.sandbox_manifest['circulating_edges'])
        self._loop = dict(rng=rng, added=0, removed=0, recycled=0, recycled_ours=0, deficit=0, extended=0,
                          replanned=0, trips=0, kept_after_contact=0, guarded=0)

    def loop_tick(self):
        """No car is added or removed. Every 0.5 s: a SUMO car with three ways or fewer left gets more (as on the
        SUMO-only scene); a policy car's route is planned again along its own lane when it is short, or when the
        lane the car is in no longer leads where the route goes (it has changed lane)."""
        if self.steps % TRIM_STEPS == 0:
            self.trim()
        if self.steps % 5:
            return {}
        v, loop, graph = self.conn.vehicle, self._loop, self.graph
        for cache in (getattr(graph, '_live_cache', None), getattr(graph, '_live_distances', None),
                      getattr(graph, '_live_progress', None)):
            if cache is not None and len(cache) > CACHE_ROUTES:      # routes never repeat on a loop: keep it bounded
                cache.clear()
        ours = set(self.agents)
        committed = getattr(self, 'committed', ())  # cars whose routes another layer plans (traffic/goal_legs)
        for vid, state in self.states.items():
            route = state['route']
            at = v.getRouteIndex(vid)
            if vid not in ours:
                plan = None
                if self.sandbox_approaches is not None and vid not in committed:
                    lane = graph.lanes[state['lane_id']]
                    if not lane['internal']:
                        plan = self.sandbox_approaches.get(lane['edge'])
                        if plan is None:
                            self._chosen.pop(vid, None)
                        elif self._chosen.get(vid) == plan['split']:
                            if (lane['edge'] == plan['split'] and state['speed'] < LATE_MPS
                                    and lane['length'] - state['lane_position'] < LATE_M and at + 1 < len(route)):
                                other = late_way(plan, lane['index'], route[at + 1])
                                if other is not None:    # it stands at the end of a lane that leads the other way
                                    v.setRoute(vid, next_ways(self.sandbox_manifest, [lane['edge'], other],
                                                              loop['rng'], self.sandbox_shares))
                                    loop['late'] = loop.get('late', 0) + 1
                                    continue
                            plan = None
                if plan is not None:             # first seen before a split: its way there by the lane it is in
                    self._chosen[vid] = plan['split']
                    want = list(plan['ways']) + [way_by_lane(plan, lane['index'], loop['rng'])]
                    if list(route[at:at + len(want)]) != want and route[at] == want[0]:
                        v.setRoute(vid, next_ways(self.sandbox_manifest, want, loop['rng'], self.sandbox_shares))
                        loop['by_lane'] = loop.get('by_lane', 0) + 1
                        continue
                if len(route) - at <= 3:
                    v.setRoute(vid, next_ways(self.sandbox_manifest, list(route[at:]), loop['rng'],
                                              self.sandbox_shares))
                    loop['extended'] += 1
                continue
            if self.route_goals is not None:     # a fixed route: kept, lengthened, and re-planned only after a miss
                new = self.route_goals.tick(self, vid, state, self.time)
                if new is not None and len(new) >= 2:
                    v.setRoute(vid, new)
                continue
            lane = state['lane_id']
            if graph.lanes[lane]['internal'] or vid in self.maneuvers or vid in committed:
                continue
            goal_plan = getattr(self, 'goal_plan', None)   # a policy car's goal route, if a layer gives it one
            planned = goal_plan(vid, graph.lanes[lane]['edge']) if goal_plan is not None else None
            ahead = list(route[at:])
            if not ahead or ahead[0] != graph.lanes[lane]['edge']:
                continue
            reach, open_end = graph.follows(lane, ahead)
            short = len(ahead) < ROUTE_MIN_AHEAD
            if reach == len(ahead) and not short:
                continue
            if reach < len(ahead) and not open_end and not short:
                continue                         # its lane ends on the way: the route already goes on beside it
            ways, _ = graph.lane_route(lane, loop['rng'], self._keep, planned=planned or ahead)
            if ways != ahead and len(ways) >= 2:
                v.setRoute(vid, ways)
                loop['replanned' if reach < len(ahead) else 'extended'] += 1
        return {}

    def present(self):
        return self.conn.vehicle.getIDCount()

    def set_total(self, total):
        """The sandbox keeps the cars it started with."""
        return self.present()


class Sandbox(LiveLoop):
    """One SUMO run of the whole LA model with the interface of experiments/live_traffic_server.py: `total` cars,
    `ours` of them the policy's, placed once. See the module text."""

    human_profiles = LIVE_MERGE_PROFILES

    def __init__(self, out, total=600, ours=120, seed=1, backend='libsumo', workers=None, drivers=DRIVERS,
                 routes='balanced', goals=False, route_guard=False):
        from traffic.live_runtime import ROOT
        # goals: the policy cars keep fixed routes (traffic/route_guard.GoalRoutes) instead of following their lane;
        # route_guard: their lane commands go through traffic/route_guard.RouteGuard
        self.goals, self.use_route_guard, self.route_guard = bool(goals), bool(route_guard), None
        self.drivers = drivers           # None: the three driver types, every car of a type alike
        # 'balanced': SUMO's cars pick their next way by `route_shares` and start where cars are in the long run;
        # 'even': equal odds at every split and an even start, as the scene first was
        shares, network_dir, self.reference = shared_files(ROOT)
        self.routes = shares if routes == 'balanced' else None
        self.workers = WORKERS if workers is None else int(workers)
        self.helpers = None
        self.manifest = json.loads((network_dir / 'manifest.json').read_text(encoding='utf-8'))
        self.approach = None if self.routes is None else approaches(
            self.manifest, _network_tables(network_dir, set(self.manifest['circulating_edges'])),
            self.routes['shares'])
        network = (f'{SANDBOX_DIR}/network.net.xml', _digest(network_dir / 'network.net.xml'))
        super().__init__(out, total=total, ours=ours, seed=seed, backend=backend, row=LA_ROW, network=network)

    def restart(self, total, ours, seed=None):
        import numpy as np
        from traffic import ramp_driver
        if self.env is not None:
            self.env.close()
        if getattr(self, 'carlog', None) is not None:
            self.carlog.close()
        total, ours = int(total), int(ours)
        if not 0 <= ours <= min(NAMES, total):
            raise ValueError(f'Policy cars: 0 to {min(NAMES, total)}')
        _install()
        ramp_driver.OURS = frozenset(f'agent_{i}' for i in range(NAMES))
        self.scene += 1
        seed = self.scene if seed is None else int(seed)
        directory = self.out / f'scene-{self.scene:03d}'
        directory.mkdir(parents=True, exist_ok=True)
        rows = None
        for attempt in range(4):
            row = dict(self.row_template, controlled_count=1, total_vehicles=24, horizon_steps=10 ** 7, seed=seed,
                       hivemind={})
            # the environment builds its road grade from a corridor's lanes; the whole model's is SandboxRoadGrade
            from environments import highway_flow_rl_v14_env as v14_env
            standard, v14_env.RoadGrade = v14_env.RoadGrade, SandboxRoadGrade.make
            try:
                env = self.base.env_for(self.cfg, row, directory, env_class=SandboxEnv)
            finally:
                v14_env.RoadGrade = standard
            env.graph = SandboxGraph(env.network, env.graph.through_lanes, reference=self.reference)
            if rows is None:
                rows = place(env.graph, set(self.manifest['circulating_edges']), total, ours, seed,
                             road_share=None if self.drivers is None else self.drivers.get('road_share'),
                             start=None if self.drivers is None else self.drivers.get('start'),
                             cars_per_km=None if self.routes is None else self.routes['cars_per_km'])
            env.sandbox_rows, env.sandbox_manifest, env.sandbox_drivers = rows, self.manifest, self.drivers
            env.sandbox_shares = None if self.routes is None else self.routes['shares']
            env.sandbox_approaches, env._chosen = self.approach, {}
            env.helpers = self._helpers(env, ours)
            env.possible_agents = [f'agent_{i}' for i in range(NAMES)]
            env.live_total, env.live_ours, env.live_seed = len(rows), ours, seed
            env.human_profiles = self.human_profiles
            env.controlled_count = sum(r['controlled'] for r in rows)
            env.total_vehicles = len(rows)
            self.env = self.P._W['env'] = env
            refused = self._refused(env, directory, seed)
            if not refused:
                break
            rows = _renumber([r for r in rows if r['vehicle_id'] not in refused])
            env.close()
        else:
            raise RuntimeError('SUMO kept refusing start places')
        self.obs, _ = env.reset(seed=seed)
        env.loop_setup(random.Random(seed))
        self.route_guard = None
        if self.goals or self.use_route_guard:
            from traffic import route_guard
            keep = set(self.manifest['circulating_edges'])
            lanes = route_guard.RouteLanes(env.graph, keep)
            rng = random.Random(seed + 7919)
            if self.goals:
                shares = env.sandbox_shares
                env.route_goals = route_guard.GoalRoutes(
                    lanes, keep, draw=lambda ways, n: next_ways(self.manifest, ways, rng, shares, min_edges=n, add=0),
                    along=lambda lane, planned: env.graph.lane_route(lane, rng, keep, planned=planned))
            if self.use_route_guard:
                self.route_guard = route_guard.RouteGuard(lanes)
        self.driver_name = ZIPPER_DRIVER
        self.driver = _driver(self.P, self.driver_name, CLOSE_FOLLOWING[self.close_following])
        if self.route_guard is not None:         # the driver's commands go through the route layer
            from traffic.route_guard import RouteTeacher
            self.driver = RouteTeacher(self.driver, self.route_guard)
        self.obs.update(env.trips())
        self.agents_all = list(env._controlled_agents())
        self.np = np
        self.placed = dict(asked=total, placed=len(rows), ours=len(self.agents_all))
        self.health = dict(scene=self.scene, total=len(rows), ours=len(self.agents_all), steps=0, decisions=0,
                           sumo_drivers='three types' if self.drivers is None else self.drivers['name'],
                           sumo_routes='equal odds' if self.routes is None else 'balanced shares',
                           collisions=0, hard_brakes_ours=0, teleports=0, policy=f'{self.driver_name} (whole model)',
                           cars_at_start=len(rows))
        from traffic.live_carlog import CarLog
        cars = max(len(self.agents_all), 1)
        self.carlog = CarLog(directory, summary_every=100 * cars, keep_samples=LOG_SAMPLES,
                             lines=int(LOG_LINES_S * 10) * cars)
        return self

    def _helpers(self, env, ours):
        if not (FAST and self.workers and ours >= WORKERS_FROM):
            return None
        if getattr(self, 'helpers', None) is None:
            self.helpers = _Helpers(self.workers, env.network, env.graph.through_lanes, self.reference)
        return self.helpers

    def close(self):
        if getattr(self, 'helpers', None) is not None:
            self.helpers.close()
            self.helpers = None
        super().close()

    def _refused(self, env, directory, seed):
        """The start places SUMO does not take (a throwaway run of two steps with the scene's own routes file):
        their cars are left out of the scene, so that every car of the scene is on the road from its first step."""
        from traffic.sumo_backend import find_sumo_binary
        from traffic import sumo_coupling
        probe = directory / 'probe'
        probe.mkdir(exist_ok=True)
        routes = probe / 'routes.rou.xml'
        env._write_demand(routes, seed)
        import libsumo
        libsumo.start([str(find_sumo_binary()), '-n', str(env.network), '-r', str(routes), '--seed', str(seed),
                       '--step-length', '.1', '--no-step-log', 'true', '--no-warnings', 'true',
                       '--time-to-teleport', '-1', '--eager-insert', 'true'])
        try:
            for _ in range(3):
                libsumo.simulationStep()
            present = set(libsumo.vehicle.getIDList())
        finally:
            libsumo.close()
        return {r['vehicle_id'] for r in env.sandbox_rows} - present

    # how policy cars follow each other: a name of CLOSE_FOLLOWING. 'gap06' since December 9, 2026 (the user: "focus
    # on the policy cars utilizing the benefits we can get from vehicles communicating"); checked in runs of 2 and 3
    # minutes only (documentation/la-sandbox-v01.md)
    close_following = 'gap06'
    last_infos, last_records = {}, {}        # of the last step that had a policy car (none: a scene of SUMO's cars)

    def step(self):
        """One decision for every policy car, one SUMO step, then the routes."""
        from traffic import v15_rule_expert as v3
        env, driver = self.env, self.driver
        agents = [a for a in env.agents if a in env.states]
        if agents:
            driver._new_episode(env)
            if getattr(driver, 'hive', {}).get('calls'):
                driver._begin_tick(env)              # messages are delivered with every car of the scene in view
            chosen, records = {}, []
            index, scale = v3.SETTINGS['ceiling_input'], v3.SETTINGS['ceiling_scale_m_s2']
            everything = env.states
            try:
                for agent in agents:
                    ceiling = float(self.obs[agent][index]) * scale
                    if isinstance(everything, _States):
                        env.states = everything.near(agent, FOCUS_M)
                    request, lane, record = driver.decide(env, agent, ceiling)
                    chosen[agent] = self.np.array([v3.normalized(request), lane], self.np.float32)
                    records.append(record)
            finally:
                env.states = everything
            nxt, rewards, term, trunc, infos = env.step(chosen)
            self.carlog.record(env.time, env.conn, infos, list(chosen))
            c = self.carlog.count
            self.health.update(overrides_ours=c['overrides'], safety_overrides_ours=c['safety_overrides'],
                               safety_override_share_ours=round(c['safety_overrides'] / max(c['car_steps'], 1), 5),
                               stopped_free_ours=c['stopped_free'], jerk_over_10_ours=c['jerk_over_10'],
                               override_share_ours=round(c['overrides'] / max(c['car_steps'], 1), 5))
            self.health['decisions'] += len(chosen)
            if env.helpers is not None and env.helpers.calls:
                h = env.helpers
                self.health['helpers_ms'] = round(1000. * h.seconds / h.calls, 1)
                # of which: sending, and the slowest helper's reading of the states and its work
                self.health['helpers_detail_ms'] = [round(1000. * value / h.calls, 1)
                                                    for value in (h.send, h.load, h.work)]
            self.obs = {a: nxt[a] for a in env.agents if a in nxt}
            self.last_infos, self.last_records = infos, dict(zip(chosen, records))
            for a in chosen:
                s = env.states.get(a)
                if s is not None and s['acceleration'] <= -4.5 + 1e-6:
                    self.health['hard_brakes_ours'] += 1
        else:
            env._advance()
            env.steps += 1
        env.loop_tick()
        started = env.trips()
        self.obs.update(started)
        for agent in started:
            forget(driver, agent)
        self.obs = {a: o for a, o in self.obs.items() if a in env.agents}
        self.health['steps'] += 1
        self.health['collisions'] = int(env.stats.get('collisions', 0))
        self.health['teleports'] = int(env.stats.get('teleports', 0))
        return env.states

    def command(self, cmd, value, most=None):
        """The live server's settings, as this scene means them. No car is added to or taken from a running scene:
        another number of cars, or of policy cars, is a new scene. `share` is the policy's share of every car, in
        percent. Other commands are the server's own (None)."""
        total, ours = self.health['total'], self.health['ours']
        if cmd == 'total':
            total = max(1, int(value) if most is None else min(int(value), most))
            ours = min(ours, total)
        elif cmd == 'ours':
            ours = max(0, min(int(value), total))
        elif cmd == 'share':
            ours = round(max(0., min(float(value), 100.)) / 100. * total)
        else:
            return None
        self.restart(total, ours)
        return dict(event='new scene', cmd=cmd, value=value,
                    note=f'{self.health["total"]} cars, {self.health["ours"]} driven by the policy')

    def frame(self):
        env = self.env
        ours = set(env.agents)
        cars = []
        v = env.conn.vehicle
        for vid in v.getIDList():
            x, y, z = v.getPosition3D(vid)
            cars.append([vid, round(x, 3), round(y, 3), round(z, 3), round(v.getAngle(vid), 2),
                         round(v.getSpeed(vid), 2), int(vid in ours), int(vid in env.maneuvers)])
        along_lane_sections(cars, v, env.network, env.states)
        on_model_road(cars)
        return dict(t=round(env.time, 2), cars=cars, present=env.present(), ours_on_road=len(ours),
                    health=dict(self.health), density={},
                    loop={k: v for k, v in env._loop.items() if isinstance(v, int)})


# Close following between two policy cars that hear each other (the user, December 9, 2026: "they should be able
# to stay very close to other policy cars because they should instantly get feedback if the surrounding vehicles are
# accelerating, braking, or switching lanes"). It is the hive-mind track's gap table (traffic/hivemind_gaps.py, the
# environment's own switch environments/hivemind_env.HivemindEnv.hive_gaps): behind a policy car whose status
# message is fresh the follower keeps the short gap, uses that car's planned acceleration, and the environment's
# following bound for the pair is the table's braking arithmetic. Behind one of SUMO's cars, or a policy car that
# has gone quiet, the gap is the environment's 1.5 s as before. 'gap06': 0.6 s, with 0.3 s allowed for the message
# and the brakes (experiments/hivemind_pool's `-gap06` settings). 'gap02': the close line's 0.2 s with 0.1 s
# (its `-close02` settings; 7.9 m at 60 mph).
CLOSE_FOLLOWING = dict(
    off=None,
    gap06=dict(enabled=True, join_slow_m_s=2., short_gap_s=.6),
    gap02=dict(enabled=True, join_slow_m_s=2., short_gap_s=.2, delay_s=.1, stale_ease_m_s2=1.5, stale_ramp_s=.5,
               line_easing='head', line_ahead=True, k_gap=.5, k_speed=3.),
)


def _driver(P, name, close=None):
    """The live corridor scene's driver (experiments/hivemind_pool._driver's settings), with the merge's conflict
    point taken per merge: on a corridor the driver measures it once from the corridor's one ramp
    (traffic/ramp_driver._conflict_for); here every merge has its own (SandboxGraph.conflict_m), and at each
    decision the car is given the one of the merge nearest along its path."""
    from experiments.hivemind_pool import hive_settings
    from traffic import ramp_driver

    class WholeModel(ramp_driver.RampMergeV20):
        def _distances(self, env, vehicle):
            """The lanes ahead on a vehicle's route and the distance to each lane's start, LAP_M ahead at most."""
            if self._dist_time is None or abs(self._dist_time - env.time) > 1e-9:
                self._dist, self._dist_time = {}, env.time
            if vehicle not in self._dist:
                s = env.states[vehicle]
                self._dist[vehicle] = {lane: d for lane, d in env.graph.distances(
                    s['lane_id'], s['lane_position'], s['route']).items() if d <= LAP_M}
            return self._dist[vehicle]

        def decide(self, env, agent, ceiling):
            table = getattr(env.graph, 'conflict_m', None)
            if table:
                best = None
                for lane, distance in self._distances(env, agent).items():
                    if lane in table and (best is None or abs(distance) < best[0]):
                        best = (abs(distance), table[lane])
                self.ramp['conflict_m'] = ramp_driver.CONFLICT_FALLBACK_M if best is None else best[1]
            return super().decide(env, agent, ceiling)

    hive = dict(hive_settings(name, {}))
    if close:
        hive['gaps'] = dict(close)
    return WholeModel(lambda: P._W.get('env'), hive=hive, name=name)


def _renumber(rows):
    """Rows with the policy's cars named agent_0 ... again, in order, after some rows were left out."""
    out, agent = [], 0
    for row in rows:
        if row['controlled']:
            row = dict(row, vehicle_id=f'agent_{agent}')
            agent += 1
        out.append(row)
    return out
