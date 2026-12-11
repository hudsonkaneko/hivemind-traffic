"""Live loop test: the I-110 MLK merge run without end, with the hive-mind policy driving a chosen share of the cars.

The user, December 3, 2026: "make a new branch that is responsible for testing if the policy works in the simulation
and runs properly", with a slider for how many vehicles are on the road and how many the policy controls versus
SUMO, and the I-110 road looped so "a run of cars [is] just perpetually running and looping back around" with "a
good density of cars at all times on all parts of the road".

**What this is.** The benchmark's own environment (environments/hivemind_env.HivemindEnv, the class every hive-mind
step runs) on the benchmark's I-110 network, with the benchmark's driver `rule:hivemind-v05`, changed in three ways
by the subclass `LiveLoopEnv`:

1. **Traffic is laid out by this module**, not drawn from a row's seed: `total` cars spread evenly over every lane of
   the whole road (sb1 to sb5) and a share on the MLK ramp, `ours` of them cars of ours (agent_0, agent_1, ...,
   spread through the traffic), the rest SUMO's IDM drivers of the benchmark's three profiles. Any total is allowed
   (the benchmark allows 8, 16 or 24); cars of ours are at most 24, the number of slots the policy and the
   environment are built with (environments/highway_environment_v05.MAX_AGENTS).
2. **The road loops by recycling.** A car within `recycle_m` of the end of sb5 is taken off and put back at the
   start: on sb1 (any lane SUMO finds free), or with probability `ramp_share` at the start of the MLK ramp, so the
   ramp merge keeps happening. A SUMO car comes back under a new id (`<id>.<lap>`); a car of ours comes back under
   its own id one step later (SUMO will not take an id back in the step it was removed) and is handed back to the
   policy once SUMO has placed it. A car of ours going back on the ramp first waits off the road until it has room
   to start at speed (`_ramp_hold`; it still counts toward the total). SUMO places a returning car only where its own insertion rules find room, so
   the loop never creates an overlap; while the start is full a car waits in SUMO's insertion queue and still counts
   toward the total. The network is not changed: a closed SUMO ring would need a return edge, and the environment's
   lane graph measures every route to its last edge, which a cyclic route does not have.
3. **The total can change while it runs** (`set_total`). A raise puts SUMO cars into free gaps along the road
   (`free_places`: the middle of a gap, at the slower neighbour's speed, keeping 2 s to the cars ahead and behind,
   so SUMO's insertion check passes and nobody brakes for the new car); asked-for cars with no gap yet wait and are
   tried again every second. At highway speed and a 2 s gap the road holds about 100 cars, so a raise beyond what
   fits starts a new scene packed at the new total (experiments/live_traffic_server.py, OVERFLOW). A lower total
   takes waiting cars off first, then SUMO cars at random. The number of our cars is set when the scene starts;
   `LiveLoop.restart` starts a new scene with a new number.

Nothing here is a benchmark row or a result: no gate, no ledger, no held-out row. It tests that the policy runs, and
runs properly, in an open-ended scene. `LiveLoop.health` says what "properly" is measured by.
"""
from __future__ import annotations

import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

from environments.hivemind_env import HivemindEnv
from traffic.highway_v05_demand import CAP, LENGTH, MAIN_ROUTE, MIN_GAP, PROFILES, RAMP_ROUTE, DemandManifest
from traffic.live_profiles import LIVE_MERGE_PROFILES

SCHEMA = 'live_loop_v01'
MAX_OURS = 24
DEAD_END_CLEAR_M = 40.
START_MAX = 120                 # a new scene's fallback start size, when SUMO refuses a packed start
# initial_speed_m_s: at most 0.9 of the MLK ramp's 13.41 m/s limit (SUMO aborts a start above a lane's limit)
SETTINGS = dict(ramp_share=.12, ramp_cap=8, recycle_m=12., initial_speed_m_s=12., min_pitch_m=LENGTH + MIN_GAP + 1.,
                ramp_sumo=False, rejoin_ramp_share=.97, rejoin_wait_s=None,
                rejoin_cost=.3, rejoin_cost_per_s=0., rejoin_cost_wait_s=None, rejoin_main_over_m_s=.5,
                rejoin_native=True, rejoin_lane_by_pace=True,
                rejoin_entry=dict(zip_front_s=1.3, rear_s=2.6, no_give=True, stream_back_m=420.),
                rejoin_ramp_headway_s=4.,
                rejoin_hole=dict(after_s=10., hole_s=5.5, every_s=12., full=.95, wait_s=8.),
                rejoin_beside=35.)
# rejoin_entry.rear_s 2.6 s and rejoin_hole (steps 12 and 13 of documentation/merge-slowdowns-v01.md, December 8;
# 2.2 s and no hole before). A ramp car passes the merge point at the ramp's 45 mph in a lane at 54 to 55 mph, so the
# car 2.2 s behind it eased 3 to 4 mph; at 2.6 s it does not, but by itself that is 16 to 21% fewer ramp entries and
# 3 to 7 runs of 64 with an empty ramp: the loop puts each car back in the lane with the most room, so the joined
# lane can be one even 2.2 s stream with no hole all run. rejoin_hole: once a ramp car of ours has waited `after_s`,
# no car goes back in the joined lane until its last car is `hole_s` down the road, then not again for `every_s`;
# meanwhile a main-road car, ours or SUMO's, goes back only where it starts at `full` of the lane's pace, and waits
# off the road if nowhere does (`_main_place`; up to `wait_s`). Both, unused seeds 617 to 680 against neither:
# passes that lost 3 mph or more 34 to 11 of about 2,250 (20 seeds lower, 3 higher), SUMO cars' 21 to 1, ramp
# entries 531 to 678, no run with fewer than 4 (one with none before), longest wait 143 to 90 s; cars waited off
# the road for a start about 20 car-seconds a run. Tested on the Adams corridor only.
# rejoin_beside 35 m (step 15 of that note, December 8; None: off, as before): one of SUMO's cars put back within
# 35 m behind a slower car in the lane to its left starts at that car's speed (`_beside_speed`). SUMO's drivers may
# not pass on the right, and started faster they braked to that speed at 3 to 4.5 m/s^2 in the road's first 100 m.
# Unused seeds 745 to 808 against None: SUMO cars braking so there 371 to 0, passes through the merge area that
# lost 3 mph or more 14 to 10 (3 seeds lower, none higher), ramp entries 657 to 648.
# rejoin_entry.zip_front_s 1.3 s (step 10 of documentation/merge-slowdowns-v01.md, December 8; 1.1 s before): the gap
# the hole check asks behind the car in front of the hole. A ramp car that entered 10 to 20 m behind that car trimmed
# 5 to 6 mph when it gave up 3 mph on the approach. Unused seeds 425 to 488: our cars' passes that lost 3 mph or more
# 40 to 27 (11 seeds lower, 2 higher), ramp cars' that lost 5 mph or more 6 to 2, 7.5% fewer ramp entries. 1.6 s
# bought one more such pass for 17% fewer entries on the design seeds.
# rejoin_ramp_headway_s (step 9 of that note, December 8): a car of ours also waits until this long after the last
# one went back on the ramp (None: no such wait, as before). Ramp cars that entered 2 s apart slowed one behind the
# other: the first to fit its hole, the next for the first, by more. Alone it changed little (ramp passes that lost
# 5 mph or more 9 to 7 on 32 design seeds); with driver v19-ramp, see ZIPPER_DRIVER's note.
# ramp_sumo: whether SUMO's own cars use the ramp. They do not (December 4, 2026): on the Adams corridor the ramp
# joins the right lane through a 43 m junction lane it must yield at, and a SUMO car that stopped at the line waited
# for a gap to cross all of it from standstill; the road's 2-3 s gaps never were one, so the first SUMO ramp car
# stood there for the whole 620 s run and the ramp's cars of ours queued behind it. The benchmark row the scene
# borrows (A1-adams-16of16) has only cars of ours, which the policy merges; so does the live ramp now.
# rejoin_ramp_share, rejoin_wait_s: a car of ours goes back on the ramp only when it can start at this share of the
# ramp's clear-road start speed or more, and waits off the road for that for at most this long (None: no wait, as
# before December 8, 2026). Without the wait a car put back while the one before it was still at the top of the ramp
# started at a standstill, and so did the cars behind it: 8 of 220 ramp entries on live seeds 41 to 56, in three
# chains (documentation/ramp-put-back-v01.md).
# rejoin_cost: the timed entry. A car of ours with room to start goes back on the ramp only when the driver's own
# merge plan for a car entering now costs at most this much more than on an empty road (`LiveLoop._entry_check`,
# traffic/ramp_driver.RampMerge.entry_cost: the plan's cost counts the car's own slowing, the seconds it asks cars
# of ours to give, and the braking it expects of the SUMO car behind its gap), plus `rejoin_cost_per_s` for every
# second it has waited, and at the latest after `rejoin_cost_wait_s`. None: off, it goes back as soon as it has
# room. A car enters the ramp at the ramp's top speed, so on the ramp it can only slow to meet a gap: on live
# seeds 73 to 88, 91 of the 256 passes that lost 10 mph or more in the merge area trace back to a ramp car braking
# for its gap (documentation/merge-slowdowns-v01.md).
# Since December 8 (step 2 of that note): rejoin_ramp_share 0.97, not 0.75, and the timed entry more patient, 0.05
# a second for up to 20 s, not 0.15 for up to 10 s. A quarter of the ramp cars had started under 36 mph behind the
# car before them, the entry's cost being measured at that start speed, and half reached the merge point under
# 40 mph with the faster traffic behind dropping to their speed. On 16 seeds no setting was chosen on (105 to 120):
# passes that lost 10 mph or more 179 to 116, passes under 30 mph 71 to 16, ramp cars at the merge point under
# 40 mph 45 to 19, as many put-backs (224, 221), no collision; the wait before a put-back 3.6 s to 7.1 s.
# Since step 5 of that note (December 8), a strict meter: rejoin_cost_per_s 0 and rejoin_cost_wait_s 120, so a car
# goes back only when its plan costs at most `rejoin_cost` over an empty road's, however long it has waited up to
# 2 minutes. With the limit rising 0.05 a second for 20 s a car that found no hole went in anyway and a main-road
# car gave way at speed: those entries were most of what was left. On 16 seeds no setting was chosen on (169 to
# 184): passes that lost 10 mph or more 79 to 14, 20 mph or more 18 to 0, under 30 mph 17 to 0, no collision. The
# cost: 17% fewer ramp entries (219 to 182), the wait before one 6.9 s to 14.9 s on average, 14 of 182 waits of a
# minute or more, the longest 91 s. The waiting car is off the road; on a real ramp it is the meter's queue.
# rejoin_entry (step 6 of that note, December 8): settings of the driver that hold for the entry check alone
# (traffic/ramp_driver.RampMerge.entry_cost; None: the driver's own). The check asks for a hole the car fits by
# the environment's following bound with nobody giving way: 1.1 s behind the hole's front car (the driver plans
# 0.8 s), 2.2 s ahead of the car behind (1.0 s; a car at 60 mph behind one at 45 mph needs 56 m by the bound,
# 2.1 s), no car asked to give (`no_give`), and the main road in view for 420 m, all of its first section (the
# driver looks 300 m: a car 300 to 320 m back arrives inside the 2.2 s and was not seen, which is why the first
# form of this check did not hold on seeds 89 to 104). Before it, 57 of 173 ramp cars came through the point
# with under 5 m to spare behind them by that bound, and 6 of those 57 cost the car behind 10 mph or more (2 of
# the other 116). Once on the ramp the car drives by the driver's own settings.
# Step 7 of that note: no entry goes round the check. rejoin_wait_s and rejoin_cost_wait_s are None, no limit
# (they were 6 s and 120 s): a car with no room to start at the ramp's speed used to go in slowly after 6 s
# without the check, and a car that had waited 2 minutes went in whatever its plan cost; the runs of slowed cars
# that were left followed those entries (seed 214 after four forced entries, seed 243 after three slow ones, seed
# 291 six passes and 34 stopped steps). Steps 6 and 7 together on 32 seeds no setting was chosen on (265 to 296):
# passes that lost 5 mph or more 269 to 93 (30 seeds lower, 2 higher), 10 mph or more 26 to 4 (11 lower, 1
# higher), 20 mph or more 2 to 0, under 30 mph 2 to 0, no ramp car lost 10 mph, no collision, no stop. The cost:
# 17% fewer ramp entries (392 to 324), the wait before one 13.9 s to 23.4 s on average, 27 of 324 a minute or
# more, and 3.4 cars of ours a run still waiting off the road at 180 s (1.6 before).
# rejoin_main_over_m_s, rejoin_native, rejoin_lane_by_pace (step 3 of that note, December 8): the start of the
# main road. A car of ours goes back no faster than the mean speed of the cars on its lane plus this (None: SUMO's
# 'max', as before); SUMO's own cars go back as ours do, on the lane `_rejoin_place` picks and no faster than their
# IDM takes gently behind that lane's last car (False: SUMO's best lane at 'max', as before); and the lane picked is
# the one with the highest such start speed (False: the lane's speed is left out of the choice). At 'max' our cars
# went back at 59 mph in lanes moving at 54 to 55, and SUMO's cars braked at 3 m/s^2 or more in their first 0.3 s
# behind the car ahead (845 such steps in the road's first 50 m on seeds 73 to 88, three quarters of all their
# hard braking on the corridor). On 16 seeds no setting was chosen on (137 to 152): that braking 625 to 105 steps,
# passes that lost 10 mph or more in the merge area 101 to 48, no collision, the road's flow unchanged (4,305 and
# 4,287 cars an hour). The merge-area gain comes with the lane choice and not with the speed: 7% fewer cars start
# in the lane the ramp joins (1,340 to 1,245 an hour), the other two lanes take them and run 1 mph slower; with
# the lane choice as before (rejoin_lane_by_pace False) the passes that lost 10 mph or more were 101 and 101.
RAMP_ENTRY_BRAKE_M_S2 = 2.5                  # see LiveLoopEnv._rejoin_speed (the ramp driver's plan braking limit)
ROW_SET, ROW = 'hivemind-train', 181         # the I-110 case the scene borrows: network, limits, radio settings
LA_ROW = 20                                   # hivemind-train row 20, A1-adams-16of16: the LA model's Adams on-ramp
# The live scene's driver: v05 with the ramp merge that picks its gap early and never waits at the line
# (traffic/ramp_driver.py; the user, December 4, 2026: "yes build the ramp driver"). v05 stopped at the Adams ramp
# end and met cars in its 43 m junction (documentation/live-scene-smoothness-v01.md). Not a benchmark driver.
DRIVER = 'rule:hivemind-v09-ramp'
# Where the corridor's merge node is a SUMO zipper node (traffic/la_live.LaPolicyLoop, the SUMO scene): v12-ramp
# planning for SUMO's zipper rule. v09-ramp there slowed to 7 mph and braked hard in 26 of 48 staged merges; v14-ramp
# in 5, lowest 20 mph (documentation/ramp-zipper-driver-v01.md; the user, December 6, 2026: "keep amking changes until you get
# reasonable improvement in both visual and statistics"). The physics scene keeps its priority node and `DRIVER`.
# v15-ramp since December 7 (the user: "ok let's go again. analyze what the issue is, find papers, then implement"):
# on 16 seeds of this scene that no setting was chosen on, against v14-ramp, our hard-braking steps 168 to 65, ramp
# passes under 11 mph 25 to 14, the merge area's delay 8% less, no collision; the 48 staged merges drive the same
# (documentation/ramp-commit-driver-v01.md).
# v16-ramp since December 7 (the user: "also fix the ramp car after u make the videos"): at 1,500 cars a ramp car
# of ours beside a line of our main-road cars lost gap after gap and stopped at the end of the ramp. On 16 seeds no
# setting was chosen on, against v15-ramp: ramp passes under 20 mph 14 to 4, lowest pass 5 to 19 mph, our
# hard-braking steps 172 to 148, no collision, no stop (documentation/ramp-stall-driver-v01.md).
# v17-ramp with the timed entry (SETTINGS' rejoin_cost 0.3) since December 8 (the user: "keep working until there
# aren't any more slowdowns boht statistically and visually on the merge ramps"): on 16 seeds no setting was chosen
# on (89 to 104), against v16-ramp, passes through the merge area that lost 10 mph or more 370 to 243, 20 mph or
# more 173 to 104, firm braking 178 to 73, hard braking 61 to 25, mean speed through the area 44.4 to 46.1 mph, no
# collision; our cars wait 5 s on average before going back on the ramp (documentation/merge-slowdowns-v01.md).
# v18-ramp since December 8, the same request: v17-ramp with our main-road cars keeping to the pace of the stream
# ahead. On 64 seeds no setting was chosen on (297 to 360), against v17-ramp with the scene's settings as they are
# now: passes that lost 5 mph or more 205 to 62, 10 mph or more 7 to 2, hard-braking passes 44 to 28, no collision;
# mean speed through the area 53.0 to 51.7 mph and 7% fewer passes through the joined lane (the same document).
# v19-ramp with 4 s between ramp entries (SETTINGS' rejoin_ramp_headway_s) since December 8, the same request:
# v18-ramp reading the stream's pace 420 m ahead. On 64 seeds no setting was chosen on (361 to 424), against
# v18-ramp: passes that lost 5 mph or more 51 to 25, none that lost 10 mph in either, no collision; 5% fewer ramp
# entries, the wait before one 18.0 to 22.8 s on average (the same document, section 25).
# v20-ramp since December 8, the same request: v19-ramp kept to 45 mph while the stream ahead is slower (a run's
# first minute). On 128 seeds no setting was chosen on (681 to 808), against v19-ramp: passes that lost 5 mph or
# more 9 to 1, 3 mph or more 22 to 10, no collision, ramp entries 1,356 to 1,377 (the same document, section 34).
ZIPPER_DRIVER = 'rule:hivemind-v20-ramp'
CONTROL = dict(speed_mode=96, lane_change_mode=0)  # traffic/highway_flow_rl_v14_rewards.CONTROL, read at runtime


def routes():
    """{route id: edges}: the main road from each of its edges, and the ramp."""
    out = {f'main_{i}': MAIN_ROUTE[i:] for i in range(len(MAIN_ROUTE))}
    out['ramp'] = RAMP_ROUTE
    return out


def layout(graph, total, ours, seed, s=SETTINGS):
    """The scene's cars as demand rows: `total` cars over every lane of sb1-sb5 and the ramp, `ours` of them ours.

    Cars go into evenly spaced places (by lane length) in random order, so every part of the road starts equally
    full. Raises ValueError if the road cannot hold `total` cars at `min_pitch_m` apart."""
    if not 0 <= ours <= min(MAX_OURS, total):
        raise ValueError(f'Cars of ours: 0 to {min(MAX_OURS, total)}')
    rng = random.Random(seed)
    ramp_lane = next(l for l, lane in graph.lanes.items() if lane['edge'] == RAMP_ROUTE[0] and not lane['internal'])
    lanes = [(i, lid) for i, edge in enumerate(MAIN_ROUTE) for lid, lane in sorted(graph.lanes.items())
             if lane['edge'] == edge and not lane['internal']]
    if s.get('ramp_sumo', True):
        lanes.append((None, ramp_lane))
    capacity = []
    for index, lid in lanes:
        length = graph.lanes[lid]['length']
        usable = length - 2 * s['min_pitch_m']
        # a lane that ends (sb3's auxiliary lane) and the ramp, which ends at a junction it must yield at, keep
        # their last 40 m clear: SUMO refuses a car that starts too close to the end to stop
        if (graph.lanes[lid]['edge'] != MAIN_ROUTE[-1] and not graph.successors.get(lid)) or index is None:
            usable -= DEAD_END_CLEAR_M
        if usable > 0:
            capacity.append((index, lid, length, usable))
    room = sum(u for *_, u in capacity)
    if total * s['min_pitch_m'] > room:
        raise ValueError(f'{total} cars do not fit: the road holds about {int(room // s["min_pitch_m"])}')
    spots, pitches = [], []
    for index, lid, length, usable in capacity:
        count = int(round(total * usable / room)) + 1
        pitch = usable / count
        pitches.append(pitch)
        spots += [(index, lid, s['min_pitch_m'] + pitch * (k + .5)) for k in range(count)]
    # every car starts at one speed its gap makes safe for the most cautious profile (2.0 s headway): SUMO checks
    # that a follower can brake for the car it inserts, so a fast car behind a slow one blocks the insertion
    speed = max(2., min(s['initial_speed_m_s'], (min(pitches) - LENGTH - MIN_GAP) / 2.))
    rng.shuffle(spots)
    spots = spots[:total]
    # cars of ours spread through the scene: every (total / ours)-th place in road order
    spots.sort(key=lambda spot: (spot[0] if spot[0] is not None else -1, spot[2], spot[1]))
    mine = {round((k + .5) * total / ours - .5) for k in range(ours)} if ours else set()
    rows, agent = [], 0
    profiles = sorted(PROFILES)
    for k, (index, lid, position) in enumerate(spots):
        controlled = k in mine
        vid = f'agent_{agent}' if controlled else f'sumo_{k}'
        agent += int(controlled)
        route = 'ramp' if index is None else f'main_{index}'
        rows.append(dict(slot=f'live_{k}', route=route, edge=0, lane=graph.lanes[lid]['index'], lane_id=lid,
                         position=float(position), speed=float(speed), depart=0.,
                         initial_cohort=True, driver_profile=None if controlled else profiles[k % len(profiles)],
                         vehicle_id=vid, controlled=controlled))
    return rows


def vehicle_types(root, controlled_car_follow_model='ACC', profiles=None):
    """The benchmark's vehicle types (traffic/hivemind_stage.write's); `profiles`: the SUMO drivers' car-following
    settings by type name (the benchmark's PROFILES when None)."""
    common = dict(length=str(LENGTH), minGap=str(MIN_GAP), emergencyDecel='9', maxSpeed=str(CAP), speedDev='0',
                  sigma='0')
    ET.SubElement(root, 'vType', id='controlled', carFollowModel=controlled_car_follow_model, tau='1.5', accel='2',
                  decel='4.5', speedFactor='1', **common)
    for name, profile in (PROFILES if profiles is None else profiles).items():
        ET.SubElement(root, 'vType', id=name, carFollowModel='IDM',
                      **{key: str(value) for key, value in profile.items()}, **common)


def write(path, graph, total, ours, seed, *, controlled_car_follow_model='ACC', s=SETTINGS, profiles=None):
    rows = layout(graph, total, ours, seed, s)
    root = ET.Element('routes')
    vehicle_types(root, controlled_car_follow_model, profiles)
    for name, edges in routes().items():
        ET.SubElement(root, 'route', id=name, edges=' '.join(edges))
    order = {name: i for i, name in enumerate(routes())}
    for row in sorted(rows, key=lambda r: (order[r['route']], -r['position'], r['lane'])):
        vehicle = ET.SubElement(root, 'vehicle', id=row['vehicle_id'],
                                type='controlled' if row['controlled'] else row['driver_profile'],
                                route=row['route'], depart='0.0', departLane=str(row['lane']),
                                departPos=f'{row["position"]:.2f}', departSpeed=f'{row["speed"]:.2f}')
        for key, value in (('research.origin', row['route']), ('research.population_slot', row['slot']),
                           ('research.initial_cohort', 'true')):
            ET.SubElement(vehicle, 'param', key=key, value=value)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    scenario = dict(schema=SCHEMA, staged=True, name='live-loop', physical_seed=int(seed), traffic_mode='initial',
                    total=total, ours=ours, settings=dict(s),
                    description='Live loop test: cars spread over the whole road, recycled from the end of sb5 to '
                                'the start. Not a benchmark row.')
    return DemandManifest(rows, scenario)


def cache_lane_graph(graph):
    """Speed only, same answers: the lane graph's `allowed(route)` (traffic/i110_policy_interface.LaneGraph) is a pure
    function of the route on a graph that never changes, yet it is rebuilt from every lane at each of about 11,000
    calls per step (profiled at 60 cars: 7 of 10 s). This graph instance gets a per-route cache that hands back a
    copy, since `distances` adds to the set it gets. No environment file is edited (their hashes are pinned by the
    benchmark's runners)."""
    if getattr(graph, '_live_cache', None) is not None:
        return
    graph._live_cache = {}
    original = graph.allowed

    def allowed(route):
        key = tuple(route)
        hit = graph._live_cache.get(key)
        if hit is None:
            hit = graph._live_cache[key] = frozenset(original(route))
        return set(hit)
    graph.allowed = allowed

    # `distances` (Dijkstra over about 40 lanes, about 83,000 calls per step with 24 cars of ours) depends on the
    # car's position only through one shift applied to every path, and on `limit` only through which lanes are kept
    # (a lane is reached exactly when its own distance is within the limit). So the search is cached per (lane,
    # route, direction) at zero shift and the shift and limit applied after. Results equal the original's to
    # floating-point rounding, in the same order (tests/test_live_loop.py compares them on a live scene's calls).
    graph._live_distances = {}
    search = graph.distances

    def distances(lid, position, route, *, forward=True, limit=math.inf):
        if lid not in graph.lanes or not math.isfinite(position) or position < 0:
            raise ValueError('Unknown lane or invalid front-bumper lane position')
        key = (lid, tuple(route), bool(forward))
        base = graph._live_distances.get(key)
        if base is None:
            zero = 0. if forward else graph.lanes[lid]['length']
            items = tuple(search(lid, zero, route, forward=forward).items())
            rank = sorted(range(len(items)), key=lambda i: items[i][1])
            base = graph._live_distances[key] = (items, [items[i][1] for i in rank], rank)
        items, ranked, rank = base
        shift = -position if forward else -(graph.lanes[lid]['length'] - position)
        if limit == math.inf or len(items) < 8:
            out = {}
            for target, distance in items:
                value = distance + shift
                if target == lid or value <= limit:
                    out[target] = value
            return out
        # The same lanes in the same order, without going through every lane of the route: `distance + shift` never
        # falls as `distance` rises, so the lanes kept are the first ones by distance (found by halving, with the
        # very test above), put back in the search's order. On the whole model a route has hundreds of lanes and
        # a neighbour search keeps the few within 130 m (scale-stress-v01: this loop was 16% of a step at 1,800
        # policy cars).
        lo, hi = 0, len(ranked)
        while lo < hi:
            mid = (lo + hi) // 2
            if ranked[mid] + shift <= limit:
                lo = mid + 1
            else:
                hi = mid
        keep = rank[:lo]
        if 0 not in keep:                         # the start lane is always kept; the search put it first
            keep.append(0)
        out = {}
        for i in sorted(keep):
            target, distance = items[i]
            out[target] = distance + shift
        return out
    graph.distances = distances

    # `occupancy_states` (environments/highway_environment_v05.ContinuousMotionLaneGraph) adds every off-centre
    # car's second lane and is rebuilt for each neighbour query of each car of ours (about 1,000 per step). Within
    # one step the states do not change, so it is built once per states dict and, for an ego with no second lane
    # (almost always), handed back as is; otherwise the ego's own extra entries are left out, as the original does.
    expand = getattr(graph, 'occupancy_states', None)
    if expand is not None:
        memo = {}

        def occupancy_states(states, ego_id=None):
            if memo.get('states') is not states or memo.get('size') != len(states):
                expanded, aliases = expand(states)
                memo.update(states=states, size=len(states), expanded=expanded, aliases=aliases,
                            by_car={})
                for key, vid in aliases.items():
                    memo['by_car'].setdefault(vid, []).append(key)
            own = memo['by_car'].get(ego_id)
            if not own:
                return memo['expanded'], memo['aliases']
            drop = set(own)
            return ({k: v for k, v in memo['expanded'].items() if k not in drop},
                    {k: v for k, v in memo['aliases'].items() if k not in drop})
        graph.occupancy_states = occupancy_states
    graph._live_original = dict(allowed=original, distances=search, occupancy_states=expand)


class _OpenLedger:
    """Stands in for the benchmark's trip ledger (traffic/trip_accounting.TripLedger), which refuses any car not in
    the episode's declared cohort: the loop brings SUMO cars back under new ids. The live scene keeps no trip
    accounts; it is not a benchmark row."""

    def observe(self, *args, **kwargs):
        return None


class LiveLoopEnv(HivemindEnv):
    """HivemindEnv with the live scene's traffic, the recycling loop and a changeable total. See the module text."""

    live_total = live_ours = None
    live_seed = 0
    human_profiles = None        # the SUMO drivers' settings (LiveLoop sets LIVE_MERGE_PROFILES); None: the benchmark's

    def _write_demand(self, path, seed):
        self.population_manifest = write(path, self.graph, self.live_total, self.live_ours, self.live_seed or seed,
                                         controlled_car_follow_model=getattr(self, 'controlled_car_follow_model',
                                                                             'ACC'),
                                         profiles=self.human_profiles)
        self.merge_agents = tuple(r['vehicle_id'] for r in self.population_manifest
                                  if r['controlled'] and r['route'] == 'ramp')

    def _sumo_extra_args(self):
        # SUMO's insertion queue is per edge and, by default, a car that cannot be placed holds up every later car of
        # that edge (smoke-02: 86 cars waited behind blocked mid-road inserts while sb1 ran nearly empty). Eager
        # insertion tries each waiting car on its own.
        return list(super()._sumo_extra_args()) + ['--eager-insert', 'true']

    # the loop ---------------------------------------------------------------------------------------------------
    def loop_setup(self, rng):
        self.ledger = _OpenLedger()
        cache_lane_graph(self.graph)
        self._loop = dict(rng=rng, lap={}, waiting={}, rejoin={}, removed_natives=0, recycled=0, recycled_ours=0,
                          added=0, removed=0, rejoined=0, serial=0, deficit=0, target=None, placed={})
        self._end_edge = MAIN_ROUTE[-1]
        self._end_length = min(lane['length'] for lane in self.graph.lanes.values()
                               if lane['edge'] == self._end_edge and not lane['internal'])

    def _route_back(self, ours=True):
        # A returning car goes to the ramp with probability ramp_share, unless the ramp already holds ramp_cap cars
        # (on or waiting for it). SUMO's ramp cars yield at the ramp end and drain slowly into a busy road; without
        # the cap the ramp became a standing queue (Adams corridor, 0 cars of ours: 22 of 23 ramp cars stopped at
        # 150 s).
        if self._loop['rng'].random() >= SETTINGS['ramp_share']:
            return 'main_0'
        if not ours and not SETTINGS['ramp_sumo']:
            return 'main_0'
        on_ramp = sum(1 for state in self.states.values()
                      if self.graph.lanes.get(state['lane_id'], {}).get('edge') == RAMP_ROUTE[0])
        waiting = sum(1 for route in self._loop['waiting'].values() if route == 'ramp')
        return 'ramp' if on_ramp + waiting < SETTINGS['ramp_cap'] else 'main_0'

    def _native_type(self, vid):
        try:
            return self.conn.vehicle.getTypeID(vid)
        except Exception:
            return sorted(PROFILES)[0]

    def _add_native(self, route, *, pos='base', lane='best', speed='max', type_id=None, base=None):
        loop = self._loop
        loop['serial'] += 1
        vid = f'{base or "sumo_new"}.{loop["serial"]}'
        self.conn.vehicle.add(vid, route, typeID=type_id or sorted(PROFILES)[loop['serial'] % len(PROFILES)],
                              depart='now', departLane=lane, departPos=pos, departSpeed=speed)
        return vid

    def _rejoin_speed(self, route):
        """A car of ours goes back on the main road at SUMO's 'max'; on the ramp no faster than it could stop by the
        ramp's end at RAMP_ENTRY_BRAKE_M_S2 (a car joining a short street on-ramp comes in slowly: on the 55 m NW-loop
        ramp, cars put back at 17-19 m/s met cars of ours in the junction twice in four SUMO runs, December 5). On
        the Adams and Pasadena ramps this is above the ramp's limit."""
        if route != 'ramp':
            return 'max'
        limit, _, speed = self._ramp_start()
        return 'max' if speed >= limit else f'{speed:.2f}'

    def _ramp_start(self):
        """(the ramp's limit, the start speed on a clear ramp, the start speed now) for a car of ours going back on
        the ramp. The last is the clear-road speed, or less behind the ramp's last car (`_rejoin_behind`)."""
        from traffic import v15_rule_expert as v3
        lane = f'{RAMP_ROUTE[0]}_0'
        limit = self.conn.lane.getMaxSpeed(lane)
        stop = math.sqrt(2. * RAMP_ENTRY_BRAKE_M_S2 * self.conn.lane.getLength(lane))
        # Nor faster than the driver's own curve rule allows at the ramp's start (a ramp that starts on a curve: on
        # Pasadena cars put back at SUMO's 'max' braked for it at once, 359 of the physics run's 1,503 flags in the ramp's
        # first 100 m, xfer-pas-01, December 5). The rule gives 12.9 m/s there; Adams, centre and NW loop are unchanged.
        curve = v3.curve_cap(list(v3.lane_curvatures(self.conn.lane.getShape(lane))))
        clear = min(limit, stop, curve)
        return limit, clear, min(clear, self._rejoin_behind(lane, limit))

    put_back_wait = True          # the physics scene keeps its put-backs as they were (traffic/live_physics.py)

    def _ramp_hold(self, agent):
        """True while a car of ours waiting to go back on the ramp should wait another tick: another car of ours has
        been sent to the ramp and SUMO has not placed it yet (the lane's list does not show it), or the car could
        only start under `rejoin_ramp_share` of the ramp's clear-road start speed. After `rejoin_wait_s` it goes back
        at whatever speed the ramp allows (a ramp queued to its top), counted in `rejoin_slow`. With room to start,
        the timed entry: it waits while entering now would cost its merge plan more than `rejoin_cost` over an
        empty road's (`entry_check`, set by the scene; see SETTINGS)."""
        loop, share, limit = self._loop, SETTINGS['rejoin_ramp_share'], SETTINGS['rejoin_cost']
        if not self.put_back_wait or (share is None and limit is None):
            return False
        held = loop.setdefault('held', {})
        since = held.setdefault(agent, self.time)
        waited = self.time - since
        unplaced = any(route == 'ramp' and other not in self.states for other, route in loop['rejoin'].items())
        _, clear, speed = self._ramp_start()
        blocked = loop.setdefault('no_room', {})         # since when it has had no room to start, this time
        if share is not None and (unplaced or speed < share * clear - 1e-9):
            since, wait = blocked.setdefault(agent, self.time), SETTINGS['rejoin_wait_s']
            if wait is None or self.time - since < wait:       # None: it waits for room however long
                loop['rejoin_held_ticks'] = loop.get('rejoin_held_ticks', 0) + 1
                return True
            del held[agent], blocked[agent]
            loop['rejoin_slow'] = loop.get('rejoin_slow', 0) + 1
            loop['ramp_released'] = self.time
            return False
        blocked.pop(agent, None)
        headway, last = SETTINGS['rejoin_ramp_headway_s'], loop.get('ramp_released')
        if headway is not None and last is not None and self.time - last < headway - 1e-9:
            loop['rejoin_headway_ticks'] = loop.get('rejoin_headway_ticks', 0) + 1
            return True                                       # one car a meter cycle: the last one went too lately
        # room to start: the timed entry (SETTINGS' rejoin_cost)
        check = getattr(self, 'entry_check', None)
        if limit is not None and check is not None and not unplaced:
            excess = check(agent, speed)
            if excess is not None:
                over = SETTINGS['rejoin_cost_wait_s']         # None: never in over the limit
                if excess > limit + SETTINGS['rejoin_cost_per_s'] * waited and (over is None or waited < over):
                    loop['rejoin_timed_ticks'] = loop.get('rejoin_timed_ticks', 0) + 1
                    return True
                loop.setdefault('entry_excess', []).append(
                    (round(self.time, 1), agent, round(min(excess, 99.), 3), round(waited, 1)))
        del held[agent]
        loop['ramp_released'] = self.time
        return False

    def _hole_lanes(self):
        """{the joined lane at the start of the main road} while the loop leaves a hole in it for a waiting ramp car of
        ours, else an empty set (SETTINGS' rejoin_hole: after_s, hole_s, every_s, full, wait_s; None: never). Cars
        going back to the start, ours and SUMO's, take another lane meanwhile if it has a start at its pace, and wait
        off the road if not (`_main_place`). A hole starts once a ramp car of ours has waited `after_s` and `every_s`
        have passed since the last hole was finished; it is finished when the lane's last car is `hole_s` of its
        own travel from the start (or the lane is empty)."""
        hole = SETTINGS['rejoin_hole']
        if hole is None or not self.put_back_wait:
            return set()
        loop, lane = self._loop, f'{MAIN_ROUTE[0]}_0'
        state = loop.setdefault('hole', dict(open=False, last=-math.inf))
        if not state['open']:
            longest = max((self.time - since for since in loop.get('held', {}).values()), default=0.)
            if longest < hole['after_s'] or self.time - state['last'] < hole['every_s']:
                return set()
            state['open'] = True
        veh = self.conn.vehicle
        cars = [(veh.getLanePosition(c) - veh.getLength(c), veh.getSpeed(c))
                for c in self.conn.lane.getLastStepVehicleIDs(lane)]
        if cars:
            rear, speed = min(cars)
            if rear < hole['hole_s'] * max(speed, 1.):
                return {lane}
        state['open'], state['last'] = False, self.time
        loop['rejoin_holes'] = loop.get('rejoin_holes', 0) + 1
        return set()

    def _main_place(self, key, route, avoid, hole):
        """(departLane, departSpeed) for the car `key` going back now, or None while it waits a tick. Without
        SETTINGS' rejoin_hole, on the ramp and in the physics scene: `_rejoin_place`, never None. With it a main-road
        car goes in only where it starts at `full` of the lane's pace or more, never in a lane the loop keeps a hole
        in; after `wait_s` it goes in as before (counted in `rejoin_main_slow`). A car sent to the next lane behind a
        car just put there started at 29 to 32 mph, and SUMO's cars in the joined lane, which may not pass it on the
        right, braked at 4.5 m/s^2 beside it (step13:h55, seed 584, 81.4 s, December 8)."""
        settings, loop = SETTINGS['rejoin_hole'], self._loop
        if route == 'ramp' or settings is None or not self.put_back_wait:
            return self._rejoin_place(route, avoid=avoid)
        since = loop.setdefault('main_since', {})
        if self.time - since.setdefault(key, self.time) < settings['wait_s']:
            place = self._rejoin_place(route, avoid=set(avoid) | hole, full=settings['full'])
            if place is None:
                loop['rejoin_main_ticks'] = loop.get('rejoin_main_ticks', 0) + 1
                return None
        else:
            place = self._rejoin_place(route, avoid=avoid)
            loop['rejoin_main_slow'] = loop.get('rejoin_main_slow', 0) + 1
        del since[key]
        return place

    def _rejoin_place(self, route, avoid=(), full=None):
        """(departLane, departSpeed) for a car of ours going back. The ramp: SUMO's best lane at `_rejoin_speed`. The
        main road: the lane of the route's first edge with the highest start speed (ties: the most room behind its last
        car; never a lane id in `avoid`, and SUMO's best lane at 'max' when every lane is), at no more than the driver's
        curve rule at the edge's start and `_rejoin_behind`. At SUMO's 'max' a car put back on the NW loop's main road at 26.8 m/s braked at 2.8 m/s^2 at once for a curve its rule held to 19.6
        (567 of the physics run's 1,030 flags in sb1's first 50 m; slip-nwloop-01, December 6)."""
        if route == 'ramp':
            return 'best', self._rejoin_speed(route)
        from traffic import v15_rule_expert as v3
        edge = MAIN_ROUTE[int(route.split('_')[1])]
        best = None
        for index in range(self.conn.edge.getLaneNumber(edge)):
            lane = f'{edge}_{index}'
            limit = self.conn.lane.getMaxSpeed(lane)
            curve = v3.curve_cap(list(v3.lane_curvatures(self.conn.lane.getShape(lane))))
            clear = min(limit, curve, self._rejoin_behind(lane, limit))
            pace = self._lane_pace(lane, limit)
            speed = min(clear, pace)
            ids = self.conn.lane.getLastStepVehicleIDs(lane)
            room = min((self.conn.vehicle.getLanePosition(c) - self.conn.vehicle.getLength(c) for c in ids),
                       default=math.inf)
            if lane in avoid:
                continue
            if full is not None and clear < full * min(limit, curve, pace) - 1e-9:
                continue                      # `full`: only a lane with a start at that share of its pace (else None)
            key = (round(speed if SETTINGS['rejoin_lane_by_pace'] else clear, 1), room)
            if best is None or key > best[0]:
                best = (key, index, speed, limit)
        if best is None:
            return None if full is not None else ('best', 'max')
        _, index, speed, limit = best
        return str(index), 'max' if speed >= limit else f'{speed:.2f}'

    def _native_back(self, vid, route, type_id, avoid=(), place=None):
        """Put SUMO's car `vid`, taken off the end of the road, back at the start: (its new id, the lane it was given
        or None when SUMO picks). With `rejoin_native` it starts as a car of ours does (`_rejoin_place`: the lane
        with the highest start speed, at no more than the speed an IDM takes gently behind that lane's last car);
        SUMO's 'max' is the highest safe speed, not a comfortable one, and a car started at it braked at once. On
        the ramp, with the setting off and in the physics scene: SUMO's best lane at 'max', as before."""
        base = vid.split('.')[0]
        if not SETTINGS['rejoin_native'] or not self.put_back_wait or route == 'ramp':
            return self._add_native(route, type_id=type_id, base=base), None
        lane, speed = self._rejoin_place(route, avoid=avoid) if place is None else place
        lane_id = None if lane == 'best' else f"{MAIN_ROUTE[int(route.split('_')[1])]}_{lane}"
        # SUMO refuses a start above the type's own top speed on the lane (its speedFactor): 'max' there
        top = None if lane_id is None else (self.conn.lane.getMaxSpeed(lane_id)
                                            * self.conn.vehicletype.getSpeedFactor(type_id))
        if speed != 'max' and top is not None and float(speed) >= top:
            speed = 'max'
        beside = None if lane_id is None else self._beside_speed(lane_id)
        if beside is not None and beside < (top if speed == 'max' else float(speed)):
            speed = f'{beside:.2f}'
        return self._add_native(route, lane=lane, speed=speed, type_id=type_id, base=base), lane_id

    def _beside_speed(self, lane_id):
        """The speed of the last car in the lane to the left of `lane_id`, less 0.05 m/s, if its rear is within
        SETTINGS' rejoin_beside metres of where a car put back on `lane_id` has its front; None if not, with no
        lane to the left, or with the setting None. One of SUMO's cars starts no faster than that: SUMO's drivers
        may not pass on the right, and put back faster than a car that near in the next lane they brake to its
        speed at up to 4.5 m/s^2 within 0.3 s (seeds 617 to 648, 2,532 put-backs: 171 of the 268 with such a car
        within 30 m braked, 4 of the others; none of the 919 in the left lane)."""
        within = SETTINGS['rejoin_beside']
        edge, index = lane_id.rsplit('_', 1)
        if within is None or int(index) + 1 >= self.conn.edge.getLaneNumber(edge):
            return None
        veh = self.conn.vehicle
        cars = [(veh.getLanePosition(c) - veh.getLength(c), veh.getSpeed(c))
                for c in self.conn.lane.getLastStepVehicleIDs(f'{edge}_{int(index) + 1}')]
        if not cars:
            return None
        rear, speed = min(cars)
        return max(0., speed - .05) if rear - LENGTH <= within else None

    def _lane_pace(self, lane, limit):
        """The mean speed of the cars on `lane` plus `rejoin_main_over_m_s` (up to `limit`): the fastest a car goes
        back on a main-road lane that has cars on it. `limit` on an empty lane, with the setting off, and in the
        physics scene. SUMO's 'max' put our cars back at 59 mph in lanes moving at 54 to 55 mph (live seeds 105 to
        120): they shed that 5 mph behind the lane's traffic before any merge."""
        over = SETTINGS['rejoin_main_over_m_s']
        if over is None or not self.put_back_wait or not self.conn.lane.getLastStepVehicleNumber(lane):
            return limit
        return min(limit, self.conn.lane.getLastStepMeanSpeed(lane) + over)

    def _rejoin_behind(self, lane, limit):
        """The fastest start speed (up to `limit`) behind the last car on `lane` at which the driver's IDM asks no more
        than its gentle braking and the environment's following bound holds with the driver's margin; `limit` with
        no car on the lane. On the 37 m NW-loop street ramp a car put back at its stopping speed (13.6 m/s) behind a
        queued car braked at the environment's limit at once: 688 of the four SUMO runs' 1,057 hard brakes were in the
        ramp's first 20 m (fin-nwloop-*, December 6)."""
        from traffic import v15_rule_expert as v3
        s, ids = v3.SETTINGS, self.conn.lane.getLastStepVehicleIDs(lane)
        if not ids:
            return limit
        veh = self.conn.vehicle
        cars = [(veh.getLanePosition(c) - veh.getLength(c), veh.getSpeed(c)) for c in ids]
        rear, leader = min(cars)
        room = rear - LENGTH
        if room > s['idm_range_m']:
            return limit
        bound = (leader + .5 * (room - 2.5) - s['bound_margin_m_s']) / 1.75
        lo, hi = 0., limit
        if v3.idm_interaction(hi, leader, room) < -s['gentle_brake_m_s2']:
            for _ in range(30):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if v3.idm_interaction(mid, leader, room) >= -s['gentle_brake_m_s2'] else (lo, mid)
            hi = lo
        return max(0., min(hi, bound))

    def loop_tick(self):
        """After a step: recycle cars at the end of the road, put waiting cars of ours back (a ramp car once it has
        room to start at speed, `_ramp_hold`), hand returned cars of ours back to the policy. Returns {car of ours that rejoined this tick: its policy observation}."""
        loop, v = self._loop, self.conn.vehicle
        # 1. cars of ours removed last tick go back in now (their id is free again)
        # A lane given to a car of ours not yet placed is not given to another: SUMO's lane lists do not show a car
        # added but not yet inserted, and a second car put on the same lane in the same tick went in 3.25 m behind the
        # first at 21 m/s and braked at 4.5 m/s^2 (SUMO ub-centre-36-s1, 36.3 s, December 6).
        pending = loop.setdefault('rejoin_lane', {})
        for agent in [a for a in pending if a not in loop['rejoin']]:
            del pending[agent]
        held = loop.setdefault('native_lane', {})
        for vid in [n for n in held if n in self.states or self.time - held[n][1] > 2.]:
            del held[vid]
        hole = self._hole_lanes()
        for agent, route in list(loop['waiting'].items()):
            if route == 'ramp' and self._ramp_hold(agent):
                continue
            place = self._main_place(agent, route, set(pending.values()) | {l for l, _ in held.values()}, hole)
            if place is None:
                continue
            lane, speed = place
            v.add(agent, route, typeID='controlled', depart='now', departLane=lane, departPos='base',
                  departSpeed=speed)
            loop['rejoin'][agent] = route
            if lane != 'best':
                pending[agent] = f"{MAIN_ROUTE[int(route.split('_')[1])]}_{lane}"
            del loop['waiting'][agent]
        # SUMO's cars taken off the end while the loop keeps main-road cars waiting for a start at pace (rejoin_hole)
        for item in list(loop.get('native_wait', ())):
            vid, route, type_id = item
            place = self._main_place(vid, route, set(pending.values()) | {l for l, _ in held.values()}, hole)
            if place is None:
                continue
            new, lane_id = self._native_back(vid, route, type_id, place=place)
            if lane_id:
                held[new] = (lane_id, self.time)
            loop['native_wait'].remove(item)
        # 2. cars of ours SUMO has placed again: back to the policy, in the environment's control modes
        rejoined = []
        for agent in list(loop['rejoin']):
            if agent in self.states:
                v.setSpeedMode(agent, CONTROL['speed_mode'])
                v.setLaneChangeMode(agent, CONTROL['lane_change_mode'])
                self.previous[agent] = (0., 0)
                self.last_change[agent] = -5.
                self.maneuvers.pop(agent, None)
                dict.clear(self.inbox[agent])
                # its post-merge intervention count starts again with the new tracker (a stale count made the
                # next difference negative and the environment raised; found by the physics run, December 4)
                getattr(self, '_window_interventions', {}).pop(agent, None)
                # a new trip: fresh post-merge records, and a ramp car is a merge car again (the v12 speed target
                # reads its merge tracker), as the environment sets both up at a reset
                from traffic.highway_v05_metrics import PostMergeTracker
                tracker = PostMergeTracker(vehicle_id=agent, window_s=self.stabilization_seconds)
                self.route_trackers[agent] = tracker
                ramp = loop['rejoin'][agent] == 'ramp'
                if ramp:
                    self.merge_trackers[agent] = tracker
                else:
                    self.merge_trackers.pop(agent, None)
                self.merge_agents = tuple(a for a in self.merge_agents if a != agent) + ((agent,) if ramp else ())
                if agent not in self.agents:
                    self.agents.append(agent)
                del loop['rejoin'][agent]
                loop['rejoined'] += 1
                rejoined.append(agent)
        # 3. the end of the road: off, and back at the start
        for vid, state in list(self.states.items()):
            lane = self.graph.lanes.get(state['lane_id'])
            if lane is None or lane['edge'] != self._end_edge:
                continue
            if state['lane_position'] < self._end_length - SETTINGS['recycle_m']:
                continue
            route = self._route_back(ours=vid in self.possible_agents)
            if vid in self.possible_agents:
                v.remove(vid)
                if vid in self.agents:
                    self.agents.remove(vid)
                self.maneuvers.pop(vid, None)
                loop['waiting'][vid] = route
                loop['recycled_ours'] += 1
            else:
                type_id = self._native_type(vid)
                v.remove(vid)
                if (SETTINGS['rejoin_hole'] is not None and SETTINGS['rejoin_native'] and self.put_back_wait
                        and route != 'ramp'):
                    loop.setdefault('native_wait', []).append((vid, route, type_id))      # placed in step 1
                else:
                    new, lane_id = self._native_back(vid, route, type_id,
                                                     set(pending.values()) | {l for l, _ in held.values()})
                    if lane_id:
                        held[new] = (lane_id, self.time)
                loop['recycled'] += 1
        # 4. once a second of simulated time: a car put in a gap that SUMO has not placed within 2 s is taken back
        # (the gap closed), and cars the total asked for that had no room yet are tried again
        if int(round(self.time * 10)) % 10 == 0:
            if loop['placed']:
                pending = set(self.conn.simulation.getPendingVehicles())
                for vid, when in list(loop['placed'].items()):
                    if vid not in pending:
                        del loop['placed'][vid]
                    elif self.time - when >= 2.:
                        v.remove(vid)
                        del loop['placed'][vid]
                        loop['deficit'] += 1
            if loop['deficit']:
                self._fill(loop['deficit'])
        if not rejoined:
            return {}
        # the environment's own observation chain for a car that has just come back: raw (its `obs`), the v06 fade
        # and the v12 target features, each started afresh for that car as at a reset
        raw = self._observations()
        self.obs = raw
        for agent in rejoined:
            for memory in ('_faded', '_target_inputs', '_augmented'):
                getattr(self, memory, {}).pop(agent, None)
        return self._augment(self._fade({agent: raw[agent] for agent in rejoined}))

    # the total --------------------------------------------------------------------------------------------------
    def present(self):
        """Cars in the scene: on the road, waiting in SUMO's insertion queue, or ours between the end and start."""
        pending = len(self.conn.simulation.getPendingVehicles())
        return (len(self.states) + pending + len(self._loop['waiting']) + len(self._loop.get('native_wait', ()))
                + self._loop.get('deficit', 0))

    def free_places(self, count, headway_s=2.):
        """Up to `count` places where a car fits now: (route, lane index, front position, speed), roomiest first.

        Places are spread evenly through each gap between two cars in one lane (or a car and a lane end, kept 10 m
        clear) on sb1-sb5 and the ramp, never on a lane that ends (sb3's auxiliary lane). A new car takes the
        slower neighbour's speed (the lane's limit at a lane end) and keeps MIN_GAP plus `headway_s` of that speed
        (2 s: the most cautious human profile's) to the cars ahead and behind, plus the 0.1 s step's movement, so
        SUMO's insertion check passes and nobody brakes for it."""
        lanes = {}
        for state in self.states.values():
            lanes.setdefault(state['lane_id'], []).append(state)
        cache = self._loop.setdefault('lane_info', {})
        candidates = []
        for edge in MAIN_ROUTE + (tuple(RAMP_ROUTE[:1]) if SETTINGS['ramp_sumo'] else ()):
            route = 'ramp' if edge == RAMP_ROUTE[0] else f'main_{MAIN_ROUTE.index(edge)}'
            for lane_id, lane in self.graph.lanes.items():
                if lane['edge'] != edge or lane['internal']:
                    continue
                if lane_id not in cache:
                    ends = edge != MAIN_ROUTE[-1] and not self.conn.lane.getLinks(lane_id)
                    # 0.9 of the limit: a driver profile's speed factor can put its top speed under the lane's
                    cache[lane_id] = (ends, min(.9 * self.conn.lane.getMaxSpeed(lane_id), SETTINGS['initial_speed_m_s']))
                ends, limit = cache[lane_id]
                if ends:
                    continue
                cars = sorted(lanes.get(lane_id, ()), key=lambda st: st['lane_position'])
                rears = [(10., limit)] + [(c['lane_position'], c['speed']) for c in cars]
                fronts = [(c['lane_position'] - c['length'], c['speed']) for c in cars] + [(lane['length'] - 10., limit)]
                for (rear, v_rear), (front, v_front) in zip(rears, fronts):
                    speed = max(0., min(v_rear, v_front, limit))
                    spacing = MIN_GAP + headway_s * speed + 2. + .1 * speed
                    room = front - rear - spacing
                    k = int(room // (LENGTH + spacing)) if room > 0 else 0
                    if k <= 0:
                        continue
                    pitch = (front - rear) / (k + 1)
                    for j in range(1, k + 1):
                        candidates.append((pitch, route, lane['index'], rear + j * pitch + LENGTH / 2., speed))
        candidates.sort(reverse=True)
        return [(route, index, position, speed) for _, route, index, position, speed in candidates[:count]]

    def set_total(self, total):
        """Add SUMO cars in free gaps along the road (as many as fit now; the rest wait for room and are put in
        on later ticks), or take SUMO cars off at random, toward `total`."""
        loop, rng = self._loop, self._loop['rng']
        loop['target'] = int(total)
        difference = int(total) - self.present()
        if difference > 0:
            self._fill(difference)
        elif difference < 0:
            # cars still waiting for room go first (they are not on the road), then SUMO cars on the road
            cancelled = min(loop['deficit'], -difference)
            loop['deficit'] -= cancelled
            difference += cancelled
            pending = list(self.conn.simulation.getPendingVehicles())
            natives = [vid for vid in self.states if vid not in self.possible_agents]
            rng.shuffle(natives)
            for vid in (pending + natives)[:-difference]:
                self.conn.vehicle.remove(vid)
                loop['removed'] += 1
        return self.present()

    def _fill(self, wanted):
        """Put up to `wanted` SUMO cars into free gaps now; what does not fit is kept as the deficit."""
        loop = self._loop
        placed = 0
        for route, index, position, speed in self.free_places(wanted):
            try:
                vid = self._add_native(route, pos=f'{position:.2f}', lane=str(index), speed=f'{speed:.2f}')
            except Exception:                       # SUMO refused the place outright: counted as no room yet
                continue
            loop['placed'][vid] = self.time
            loop['added'] += 1
            placed += 1
        loop['deficit'] = max(0, wanted - placed)
        return placed


def section_density(env):
    """Cars per km per lane on each edge of the road now (the loop's 'good density everywhere' check)."""
    out = {}
    for edge in MAIN_ROUTE + RAMP_ROUTE[:1]:
        lanes = [lane for lane in env.graph.lanes.values() if lane['edge'] == edge and not lane['internal']]
        length = lanes[0]['length']
        cars = sum(1 for s in env.states.values() if env.graph.lanes.get(s['lane_id'], {}).get('edge') == edge)
        out[edge] = dict(cars=cars, per_km_lane=round(cars / (length / 1000.) / len(lanes), 1))
    return out


def forget(driver, agent):
    """A car of ours starting a new trip: the driver's memory of that car goes (December 4, 2026).

    The benchmark gives each car one trip, so the drivers keep per-car records for a whole episode: v12's merge and
    yield state, the hive-mind's call manager, refusals, holds and bonds. In the live loop a car comes back at the
    start, and its last trip's records stayed. Every dict on the driver keyed by the car loses that key, one level
    down too ({asker: {car: ...}}); a dict not keyed by cars is untouched (pop of a missing key does nothing)."""
    seen = set()

    def clear(value, depth):
        if id(value) in seen or depth > 1:
            return
        seen.add(id(value))
        if isinstance(value, dict):
            value.pop(agent, None)
            for inner in value.values():
                if isinstance(inner, dict):
                    clear(inner, depth + 1)
    for value in vars(driver).values():
        clear(value, 0)


class LiveLoop:
    """The live scene: environment, driver, and one decision every 0.1 s of simulated time."""

    human_profiles = LIVE_MERGE_PROFILES   # the SUMO drivers of the scene (LivePhysicsLoop keeps the benchmark's)

    def __init__(self, out, total=60, ours=8, seed=1, backend='libsumo', row=ROW, network=None, entries_from=None):
        """`network`: (path from the project root, sha256) of a live-only copy of the row's network, or None.
        `entries_from`: the corridor whose network as cut gives the lane graph its yield entries, when `network` is
        a copy with a zipper merge node (`traffic/la_live.declare_ramp_entries`); None: the network's own."""
        import sys
        root = Path(__file__).resolve().parents[1]
        if str(root) not in sys.path:
            sys.path.insert(0, str(root))
        from experiments import hivemind_pool  # noqa: F401  (registers the drivers and the environment class)
        from experiments import v15_pool as P
        P._worker_setup(backend, 24, Path(out) / 'policy-unused')
        self.P, self.cfg, self.out = P, P._W['cfg'], Path(out)
        self.row_template = P._W['rows'][ROW_SET][row]
        self.entries_reference = None
        if entries_from is not None:
            from traffic import la_live
            self.entries_reference = la_live.priority_network(root, entries_from, self.row_template['case']['network'])
        if network is not None:
            self.row_template = dict(self.row_template, case=dict(self.row_template['case'], network=str(network[0]),
                                                                    network_sha256=network[1]))
        self.base = P._W['base']
        self.env = self.driver = None
        self.scene = 0
        self.restart(total, ours, seed)

    def restart(self, total, ours, seed=None):
        import numpy as np
        if self.env is not None:
            self.env.close()
        if getattr(self, 'carlog', None) is not None:
            self.carlog.close()
        total, ours = int(total), int(ours)
        if not 0 <= ours <= min(MAX_OURS, total):
            raise ValueError(f'Cars of ours: 0 to {min(MAX_OURS, total)}')
        self.scene += 1
        seed = self.scene if seed is None else int(seed)
        # The environment checks the benchmark's population sizes at construction; the live scene's own sizes are
        # set right after, before reset writes the demand. SUMO places a packed start of up to ~250 cars on most
        # seeds; when it refuses one (a controlled-spawn timeout), the scene starts with fewer (START_MAX, 80,
        # then 40 cars) and the rest join in the free gaps.
        starts = list(dict.fromkeys(min(total, n) for n in (total, START_MAX, 80, 40)))
        for start in starts:
            row = dict(self.row_template, controlled_count=max(ours, 1), total_vehicles=24, horizon_steps=10 ** 7,
                       seed=seed, hivemind={})
            directory = self.out / f'scene-{self.scene:03d}'
            directory.mkdir(parents=True, exist_ok=True)
            env = self.base.env_for(self.cfg, row, directory, env_class=LiveLoopEnv)
            env.live_total, env.live_ours, env.live_seed = start, ours, seed
            if self.entries_reference is not None:
                from traffic import la_live
                la_live.declare_ramp_entries(env, self.entries_reference)
            env.human_profiles = self.human_profiles
            env.controlled_count, env.total_vehicles = ours, start
            self.env = self.P._W['env'] = env
            try:
                self.obs, _ = env.reset(seed=seed)
                break
            except (RuntimeError, ValueError) as error:   # spawn timeout, or more cars than the layout holds
                if start == starts[-1]:
                    raise
                env.close()
        env.loop_setup(random.Random(seed))
        if total > start:
            env.set_total(total)
        self.driver_name = ZIPPER_DRIVER if self.entries_reference is not None else DRIVER
        self.driver = self.P._driver(self.driver_name)
        env.entry_check = self._entry_check
        self.agents_all = list(env._controlled_agents())
        from experiments.run_highway_flow_rl_v12 import OBSERVATION_SIZE
        self.observation_size = OBSERVATION_SIZE
        self.np = np
        self.health = dict(scene=self.scene, total=total, ours=ours, steps=0, decisions=0, collisions=0,
                           hard_brakes_ours=0, teleports=0)
        from traffic.live_carlog import CarLog
        self.carlog = CarLog(directory)
        if getattr(env, 'physical_agents', None):
            def motion(car, env=env):
                try:
                    driven = car in env.physical_agents and not env.physical_released and car in env.driver.active()
                except AttributeError:
                    driven = False
                return 'physx' if driven else 'sumo'
            self.carlog.motion = motion
        return self

    def _entry_check(self, agent, speed):
        """What going back on the ramp now at `speed` would cost the car's merge plan over an empty road's, by the
        driver's own planner (None: this driver has none). See SETTINGS' rejoin_cost."""
        cost = getattr(self.driver, 'entry_cost', None)
        if cost is None:
            return None
        return cost(self.env, agent, f'{RAMP_ROUTE[0]}_0', float(LENGTH), float(speed), tuple(RAMP_ROUTE),
                    settings=SETTINGS.get('rejoin_entry'))

    def step(self):
        """One decision for every car of ours on the road, one SUMO step, then the loop's recycling."""
        import torch
        np, env = self.np, self.env
        agents = list(env.agents)
        if agents:
            size = self.observation_size
            local = torch.tensor(np.stack([np.asarray(self.obs[a], np.float32) if a in agents and a in self.obs
                                           else np.zeros(size, np.float32) for a in self.P_AGENTS]))
            with torch.no_grad():
                actions, *_ = self.driver.act(local)
            chosen = {a: actions[i].numpy() for i, a in enumerate(self.P_AGENTS) if a in agents}
            nxt, rewards, term, trunc, infos = env.step(chosen)
            self.carlog.record(env.time, env.conn, infos, list(chosen))
            c = self.carlog.count
            self.health.update(overrides_ours=c['overrides'], safety_overrides_ours=c['safety_overrides'],
                               safety_override_share_ours=round(c['safety_overrides'] / max(c['car_steps'], 1), 5),
                               stopped_free_ours=c['stopped_free'],
                               jerk_over_10_ours=c['jerk_over_10'],
                               override_share_ours=round(c['overrides'] / max(c['car_steps'], 1), 5))
            self.health['decisions'] += len(chosen)
            self.obs = {a: nxt[a] for a in env.agents if a in nxt}
            for a in chosen:
                s = env.states.get(a)
                if s is not None and s['acceleration'] <= -4.5 + 1e-6:
                    self.health['hard_brakes_ours'] += 1
        else:
            env._advance()
            env.steps += 1
        rejoined = env.loop_tick()
        self.obs.update(rejoined)
        for agent in rejoined:
            forget(self.driver, agent)
        self.obs = {a: o for a, o in self.obs.items() if a in env.agents}
        self.health['steps'] += 1
        self.health['collisions'] = int(env.stats.get('collisions', 0))
        self.health['teleports'] = int(env.stats.get('teleports', 0))
        return env.states

    P_AGENTS = tuple(f'agent_{i}' for i in range(MAX_OURS))

    def frame(self):
        """What the viewer draws: every car's pose, and the scene's numbers."""
        env, v = self.env, self.env.conn.vehicle
        cars = []
        for vid in v.getIDList():          # SUMO's cars now (the loop may have taken some off since the step)
            x, y, z = v.getPosition3D(vid)
            cars.append([vid, round(x, 3), round(y, 3), round(z, 3), round(v.getAngle(vid), 2),
                         round(v.getSpeed(vid), 2), int(vid in self.P_AGENTS), int(vid in env.maneuvers)])
        return dict(t=round(env.time, 2), cars=cars, present=env.present(), ours_on_road=len(env.agents),
                    health=dict(self.health), density=section_density(env),
                    loop={k: v for k, v in env._loop.items() if isinstance(v, int)})

    def close(self):
        if getattr(self, 'carlog', None) is not None:
            self.carlog.close()
            self.carlog = None
        if self.env is not None:
            self.env.close()
