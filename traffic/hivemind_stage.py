"""Hive-mind showcase: staged traffic. Cars placed by hand for a demonstration, not drawn from a seed.

The user, December 2, 2026: "Yes, build it", in answer to "Build the close line first, about 8 m apart at 60 mph,
with up to 200 s of SUMO checks?" (documentation/hivemind-showcase-driving-v01.md, piece 1).

The benchmark's traffic comes from traffic/highway_v05_demand.py, which spreads the cars over the lanes from the
row's seed and keeps a human driver's distance between any two of them. No seed gives eight of our cars in one lane,
so a line of eight has to be staged. This module writes such a scene in the benchmark's own file format: the same
vehicle types, the same route, the same parameters on every car. Only the places differ, and they are stated, not
drawn.

**A staged scene is a demonstration. It is not a benchmark row and its outcome is not a result.**

A scene is a dict (`check` says what is allowed):

    dict(schema='hivemind_stage_v01', name='close-line', speed_m_s=26.,
         groups=(dict(name='line', lane=2, cars=8, front_m=390., gap_s=.2, close=True),
                 dict(name='left', lane=3, cars=4, front_m=390., gap_s=1.8)))

- every group is a row of cars in one through lane (`lane` counts from the right, 0 first), on the route's first
  edge, the first car's front end `front_m` along it and the others behind it;
- the gap between two cars of a group is 2.5 m + `gap_s` x the scene's speed, the form every following rule here
  uses;
- a group's cars are ours unless it names a human driver's `profile` (one of the benchmark's three). Our cars are
  numbered agent_0, agent_1, ... group by group, each group from its first car back;
- a `close` group is a line that follows by the gap table (traffic/hivemind_gaps.py): `members` gives its cars, and
  only they follow closely. Its cars are written with SUMO's insertion checks off, because SUMO would not place a
  car 8 m behind another at 60 mph. Every other car is placed with SUMO's checks on, so a group that is not close
  must start at 1.5 s or more;
- a `ramp` group starts on the on-ramp (`RAMP_LANE`, the road's `mlk_on`) instead of a through lane, on the
  benchmark's own ramp route, its first car's front end `front_m` along the ramp. It has no `lane`, and there is
  at most one. Its cars of ours are the scene's merging cars, as the benchmark's ramp cars are. A close ramp group's
  cars are members of the scene's close line (piece 3, the merge into the line, December 3, 2026);
- a group may have its own `speed_m_s` (a ramp's limit is lower than the road's); else it starts at the scene's.

The cars all depart at time 0, so the whole scene is on the road after SUMO's first step and the first movement of
any car of ours is its driver's own decision (the environment switches SUMO's own car-following off for our cars
before the first decision).
"""
from __future__ import annotations

import xml.etree.ElementTree as ET

from traffic.highway_v05_demand import (CAP, LENGTH, MAIN_ROUTE, MIN_GAP, PROFILES, RAMP_ROUTE, DemandManifest,
                                        _lane_limit, _through_paths)

SCHEMA = 'hivemind_stage_v01'
STANDSTILL_M = 2.5              # the gap at rest in every following rule here (the vehicle type's minGap)
ORDINARY_GAP_S = 1.5            # the environment's own following rule between any two cars
EDGE_MARGIN_M = 10.             # no car starts this close to either end of the edge
RAMP_LANE = 'mlk_on_0'          # the on-ramp's lane, the first edge of the benchmark's ramp route (RAMP_ROUTE)
_GROUP = dict(name=None, lane=None, cars=None, front_m=None, gap_s=None, close=False, profile=None, ramp=False,
              speed_m_s=None)


def _number(value):
    return not isinstance(value, bool) and isinstance(value, (int, float))


def check(stage):
    """A scene's dict with every group's defaults filled in, or ValueError saying what is wrong with it."""
    if not isinstance(stage, dict) or stage.get('schema') != SCHEMA:
        raise ValueError(f'A staged scene is a dict with schema {SCHEMA!r}')
    unknown = set(stage) - {'schema', 'name', 'speed_m_s', 'groups'}
    if unknown:
        raise ValueError(f'Unknown scene keys {sorted(unknown)}')
    speed = stage.get('speed_m_s')
    if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not 0. < speed <= CAP:
        raise ValueError(f'speed_m_s is over 0 and at most {CAP}')
    groups = []
    for raw in stage.get('groups') or ():
        unknown = set(raw) - set(_GROUP)
        if unknown:
            raise ValueError(f'Unknown group keys {sorted(unknown)}')
        g = dict(_GROUP, **raw)
        if not g['name'] or not isinstance(g['name'], str):
            raise ValueError('Every group has a name')
        if not isinstance(g['ramp'], bool):
            raise ValueError(f'{g["name"]}: ramp is True or False')
        if g['ramp'] and g['lane'] is not None:
            raise ValueError(f'{g["name"]}: a ramp group starts on the ramp and has no lane')
        for key, low in ((('cars', 1),) if g['ramp'] else (('lane', 0), ('cars', 1))):
            if isinstance(g[key], bool) or not isinstance(g[key], int) or g[key] < low:
                raise ValueError(f'{g["name"]}: {key} is a whole number, {low} or more')
        for key in ('front_m', 'gap_s'):
            if not _number(g[key]) or g[key] < 0.:
                raise ValueError(f'{g["name"]}: {key} is a number, 0 or more')
        if g['speed_m_s'] is not None and (not _number(g['speed_m_s']) or not 0. < g['speed_m_s'] <= CAP):
            raise ValueError(f'{g["name"]}: speed_m_s is over 0 and at most {CAP}, or left out')
        if g['profile'] is not None and g['profile'] not in PROFILES:
            raise ValueError(f'{g["name"]}: profile is one of {sorted(PROFILES)}, or left out for cars of ours')
        if g['close'] and g['profile'] is not None:
            raise ValueError(f'{g["name"]}: only cars of ours follow closely')
        if not g['close'] and g['gap_s'] < ORDINARY_GAP_S:
            raise ValueError(f'{g["name"]}: a group that is not close starts at {ORDINARY_GAP_S} s or more')
        groups.append(g)
    if not groups:
        raise ValueError('A scene has at least one group')
    through = [g['lane'] for g in groups if not g['ramp']]
    if len({g['name'] for g in groups}) != len(groups) or len(set(through)) != len(through):
        raise ValueError('Group names differ, and so do their lanes')
    if len(groups) - len(through) > 1:
        raise ValueError('A scene has at most one ramp group')
    return dict(schema=SCHEMA, name=str(stage.get('name') or 'staged'), speed_m_s=float(speed), groups=groups)


def gap_m(group, speed):
    """The gap between two cars of a group, bumper to bumper."""
    return STANDSTILL_M + group['gap_s'] * speed


def speed_of(stage, group):
    """The speed a group's cars start at: its own, or the scene's."""
    return float(stage['speed_m_s'] if group['speed_m_s'] is None else group['speed_m_s'])


def ids(stage):
    """{group name: its cars' ids, first car first}. Ours are agent_0, agent_1, ... in group order."""
    stage, out, agent = check(stage), {}, 0
    for g in stage['groups']:
        if g['profile'] is None:
            out[g['name']] = tuple(f'agent_{agent + i}' for i in range(g['cars']))
            agent += g['cars']
        else:
            out[g['name']] = tuple(f'stage_{g["name"]}_{i}' for i in range(g['cars']))
    return out


def members(stage):
    """The cars that follow by the gap table: every `close` group's, in order. Empty if the scene has none."""
    stage, names = check(stage), ids(stage)
    return tuple(car for g in stage['groups'] if g['close'] for car in names[g['name']])


def counts(stage):
    """(cars of ours, all cars) of a scene: what its row declares to the environment."""
    stage = check(stage)
    return (sum(g['cars'] for g in stage['groups'] if g['profile'] is None), sum(g['cars'] for g in stage['groups']))


def layout(graph, stage, ceiling=CAP):
    """The scene's cars as the benchmark's demand rows (traffic/highway_v05_demand.write_demand's), front to back
    within each group. Raises ValueError if a car does not fit on the first edge or the speed is over a limit."""
    stage, names = check(stage), ids(stage)
    paths = _through_paths(graph)
    rows = []
    for g in stage['groups']:
        if g['ramp']:
            if RAMP_LANE not in graph.lanes:
                raise ValueError(f'{g["name"]}: the road has no on-ramp ({RAMP_LANE})')
            lane_id, route = RAMP_LANE, 'ramp'
        else:
            if g['lane'] >= len(paths):
                raise ValueError(f'{g["name"]}: the road has {len(paths)} through lanes')
            lane_id, route = paths[g['lane']][0], 'main'
        length, speed = graph.lanes[lane_id]['length'], speed_of(stage, g)
        if speed > _lane_limit(graph, lane_id, ceiling) + 1e-9:
            raise ValueError(f'{g["name"]}: its speed is over the lane\'s limit')
        pitch = LENGTH + gap_m(g, speed)
        for i, vehicle_id in enumerate(names[g['name']]):
            position = g['front_m'] - i * pitch
            if not max(EDGE_MARGIN_M, LENGTH + MIN_GAP) <= position <= length - EDGE_MARGIN_M:
                raise ValueError(f'{g["name"]}: car {i} would start at {position:.1f} m of a {length:.1f} m edge')
            rows.append(dict(slot=f'{g["name"]}_{i}', route=route, edge=0, lane=graph.lanes[lane_id]['index'],
                             lane_id=lane_id, position=float(position), speed=speed, depart=0.,
                             initial_cohort=True, driver_profile=g['profile'], vehicle_id=vehicle_id,
                             controlled=g['profile'] is None, group=g['name'], close=bool(g['close'])))
    return rows


def write(path, graph, stage, *, controlled_count, total_vehicles, speed_limit_m_s=None, horizon_seconds=None,
          controlled_car_follow_model='Krauss', seed=0):
    """Write the scene as a SUMO routes file and return its rows with the scene's description.

    The vehicle types and the parameters on each car are the benchmark's (traffic/highway_v05_demand.write_demand).
    A close group's cars carry `insertionChecks="none"`; nothing else is added."""
    if controlled_car_follow_model not in ('ACC', 'Krauss'):
        raise ValueError('Controlled car-following model must be ACC or Krauss')
    stage = check(stage)
    ours, everyone = counts(stage)
    if (ours, everyone) != (controlled_count, total_vehicles):
        raise ValueError(f'The scene has {ours} cars of ours of {everyone}; the row declares {controlled_count} of '
                         f'{total_vehicles}')
    ceiling = CAP if speed_limit_m_s is None else min(CAP, float(speed_limit_m_s))
    rows = layout(graph, stage, ceiling)
    root = ET.Element('routes')
    common = dict(length=str(LENGTH), minGap=str(MIN_GAP), emergencyDecel='9', maxSpeed=str(CAP), speedDev='0',
                  sigma='0')
    ET.SubElement(root, 'vType', id='controlled', carFollowModel=controlled_car_follow_model, tau='1.5', accel='2',
                  decel='4.5', speedFactor='1', **common)
    for name, profile in PROFILES.items():
        ET.SubElement(root, 'vType', id=name, carFollowModel='IDM',
                      **{key: str(value) for key, value in profile.items()}, **common)
    ET.SubElement(root, 'route', id='main', edges=' '.join(MAIN_ROUTE))
    if any(row['route'] == 'ramp' for row in rows):
        ET.SubElement(root, 'route', id='ramp', edges=' '.join(RAMP_ROUTE))
    # SUMO wants departures sorted by time; at equal times the cars go in by route and front to back, as the
    # benchmark's do
    for row in sorted(rows, key=lambda item: (item['route'], -item['position'], item['slot'])):
        attributes = dict(id=row['vehicle_id'], type='controlled' if row['controlled'] else row['driver_profile'],
                          route=row['route'], depart='0.0', departEdge='0', departLane=str(row['lane']),
                          departPos=str(row['position']), departSpeed=str(row['speed']))
        if row['close']:
            attributes['insertionChecks'] = 'none'
        vehicle = ET.SubElement(root, 'vehicle', **attributes)
        for key, value in (('research.origin', row['route']), ('research.population_slot', row['slot']),
                           ('research.initial_cohort', 'true')):
            ET.SubElement(vehicle, 'param', key=key, value=value)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    scenario = dict(schema=SCHEMA, staged=True, name=stage['name'], physical_seed=int(seed),
                    traffic_mode='initial', speed_limit_m_s=speed_limit_m_s, resolved_speed_ceiling_m_s=ceiling,
                    horizon_seconds=horizon_seconds, through_lanes=len(_through_paths(graph)),
                    stage=stage, close_members=list(members(stage)),
                    description='Staged for a demonstration: every car placed by hand, none drawn from the seed. '
                                'Not a benchmark row.',
                    spawn_rule='All cars depart at time 0. A close group is placed with SUMO\'s insertion checks '
                               'off; every other car with them on.')
    return DemandManifest(rows, scenario)
