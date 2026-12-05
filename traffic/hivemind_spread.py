"""The per-car spread background: each background car with its own speed, acceleration, braking and reaction time.

The user, December 4, 2026: "Yes, build it", to "Build the per-car spread background here?". The main session's
view and this session's weighing came first (documentation/hivemind-spread-background-v01.md). Variation among
SUMO's background cars is useful for the paper's share sweep and the live scene, but as a separate, named
background, never as the benchmark's own.

Today the benchmark's demand writer (traffic/highway_v05_demand.py, PROFILES) gives each background car one of three
driver types: cautious, balanced or attentive. There is no randomness inside a type: the writer sets speedDev and
sigma to 0, and SUMO 1.27.1's IDM has no random term (no sigma), so every cautious car drives exactly like every
other.

`idm-spread-v1` keeps each car's type and gives the car its own values around the type's:
- desired speed: the type's speedFactor x f, where f is drawn from a normal distribution with mean 1 and deviation
  0.08 and cut to 0.84 to 1.16 (redrawn outside). The vType's maxSpeed, the benchmark's 60 mph ceiling, still
  caps every car;
- acceleration: the type's accel x a, a uniform in 0.85 to 1.15;
- braking (SUMO's decel, which IDM uses as its comfortable deceleration): the type's decel x b, b uniform in 1.00
  to 1.15, so never below the types' 4.5 m/s^2;
- reaction time (SUMO's tau, which IDM uses as its desired time gap): the type's tau x t, t uniform in 0.85 to
  1.15, never above 2.0 s.

The two limits are the demand writer's start check. It spaces the starting cars and caps the ramp's starting speed
assuming no background driver reacts more slowly than the slowest type (2.0 s) or brakes more softly than the
softest (4.5 m/s^2) (highway_v05_demand._ramp_insertion_speed and its spawn gap rule). Inside the limits, that check
still holds for every car. Cautious drivers are at 2.0 s already, so their reaction times only get shorter: half of
their draws end at 2.0 s.

**A car's own start speed.** The demand writer gives every car a start speed, up to 0.92 of its start lane's limit,
and SUMO refuses a car whose start speed is above its start lane's limit times its speed factor
(MSEdge::validateDepartSpeed, SUMO 1.27.1, for a type with no speed deviation). The types' factors (0.94 and up)
never meet that; a drawn factor (from 0.79) can. So a car's speed factor is raised, where needed, to just cover its own start
speed on its start lane, with the lane's limit as the episode sets it. The start itself is never changed, and since
the start is the same at every share, so is the raise. The record keeps the drawn factor beside the written one. The
SUMO code check of December 4, 2026 found this: a car on the first LA row tried was refused at the first step.

Everything else of the type is kept: IDM, length 4.8 m, minimum gap 2.5 m, emergency braking 9 m/s^2, maxSpeed, and
speedDev and sigma at 0. Our own cars ('controlled') are untouched. Lane-change behaviour is not varied in v1.

**The draws.** Each car's four values come from numpy's generator, seeded with this module's salt, the variant's
draw number, the road, the row's seed and the car's slot. The slot is the car's place in the row's traffic
(`research.population_slot`), fixed before any car is made ours. The road is the row's network, by the checksum its
case pins (`network_sha256`). So:
- a background car gets the same values whichever cars are ours, and the share sweep stays matched;
- the same row always gives the same values;
- the same seed on another road gives other values. The development sets use the same 25 seeds on each of their three
  roads, and without the road a slot would draw the same values on all three.

SUMO draws nothing. The values are written into the routes file, one vType per background car, named
`<type>.<vehicle id>`, so libsumo and TraCI read the same numbers. The three types' own vTypes are then taken out of
the file. Nothing uses them any more, and a later rewrite that expects them, such as the pool's 'krauss'
background, fails loudly instead of changing types no car uses. A file with no background car is left byte for byte
as written.

`verify` reads each car's values back from SUMO once the episode has started; HivemindEnv calls it.
"""
from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET

import numpy as np

from traffic.highway_v05_demand import PROFILES

NAME = 'idm-spread-v1'
NAMES = (NAME,)
SALT = 20261204                    # the day the user said "Yes, build it"
SPEED_DEV = .08                    # f ~ normal(1, 0.08), cut to SPEED_CUT and drawn again outside it
SPEED_CUT = (.84, 1.16)
ACCEL = (.85, 1.15)                # a ~ uniform
DECEL = (1., 1.15)                 # b ~ uniform: braking only gets firmer
TAU = (.85, 1.15)                  # t ~ uniform, then the cap
TAU_MAX_S = max(p['tau'] for p in PROFILES.values())      # 2.0 s: the start check's slowest reaction
DECEL_MIN = min(p['decel'] for p in PROFILES.values())    # 4.5 m/s^2: its softest braking
VALUES = ('speedFactor', 'accel', 'decel', 'tau')
DIGITS = 4                         # each value as written into the file, and as SUMO reads it
CONTROLLED = 'controlled'
SLOT = 'research.population_slot'
TOLERANCE = 1e-9                   # SUMO's value against the file's, both parsed from the same decimal text
_TRIES = 1000


def _parse(background):
    """(name, draw, road) of a background given as dict(name=..., road=..., draw=...); draw 0 if not given."""
    if not isinstance(background, dict):
        raise ValueError(f'A background is given as dict(name=..., road=..., draw=...), not {background!r}')
    name, draw, road = background.get('name'), background.get('draw', 0), background.get('road')
    extra = sorted(set(background) - {'name', 'draw', 'road'})
    if extra:
        raise ValueError(f'Unknown background settings {extra}')
    if name not in NAMES:
        raise ValueError(f'Unknown background {name!r}; expected one of {NAMES}')
    if isinstance(draw, bool) or not isinstance(draw, int) or draw < 0:
        raise ValueError(f'The draw number must be a non-negative integer, not {draw!r}')
    _road(road)
    return name, draw, road


def _road(road):
    if not isinstance(road, str) or not road:
        raise ValueError(f"The road must be named (the case's network checksum), not {road!r}")


def _words(text):
    digest = hashlib.sha256(str(text).encode('utf-8')).digest()
    return [int.from_bytes(digest[i:i + 4], 'little') for i in range(0, 16, 4)]


def _rng(road, seed, slot, draw):
    _road(road)
    if isinstance(seed, bool) or not isinstance(seed, (int, np.integer)) or seed < 0:
        raise ValueError(f'The row seed must be a non-negative integer, not {seed!r}')
    return np.random.default_rng(np.random.SeedSequence([SALT, int(draw), *_words(road), int(seed), *_words(slot)]))


def _cut_normal(rng, mean, deviation, low, high):
    for _ in range(_TRIES):
        value = float(rng.normal(mean, deviation))
        if low <= value <= high:
            return value
    raise RuntimeError(f'No draw inside {low} to {high} in {_TRIES} tries')


def car_values(profile, road, seed, slot, draw=0):
    """One background car's four values: its type's, each times its own draw, inside the start check's limits."""
    if profile not in PROFILES:
        raise ValueError(f'Unknown driver type {profile!r}')
    p = PROFILES[profile]
    rng = _rng(road, seed, slot, draw)
    f = _cut_normal(rng, 1., SPEED_DEV, *SPEED_CUT)
    a = float(rng.uniform(*ACCEL))
    b = float(rng.uniform(*DECEL))
    t = float(rng.uniform(*TAU))
    return dict(speedFactor=round(p['speedFactor'] * f, DIGITS), accel=round(p['accel'] * a, DIGITS),
                decel=round(max(DECEL_MIN, p['decel'] * b), DIGITS), tau=round(min(TAU_MAX_S, p['tau'] * t), DIGITS))


def _number(text):
    return float(text)


def _check_types(types, used):
    """The three types as the writer wrote them: IDM, no randomness, and PROFILES' values. Refuses anything else."""
    for profile in sorted(used):
        vtype = types.get(profile)
        if vtype is None:
            raise ValueError(f'Driver type {profile!r} is used but not defined in the routes file')
        if vtype.get('carFollowModel') != 'IDM':
            raise ValueError(f'Driver type {profile!r} is {vtype.get("carFollowModel")}, not IDM: '
                             'the spread is drawn around the benchmark\'s IDM types only')
        for key in ('speedDev', 'sigma'):
            if _number(vtype.get(key, 'nan')) != 0.:
                raise ValueError(f'Driver type {profile!r} has {key}={vtype.get(key)}; expected 0')
        for key, value in PROFILES[profile].items():
            if not math.isclose(_number(vtype.get(key, 'nan')), value, rel_tol=0., abs_tol=1e-12):
                raise ValueError(f'Driver type {profile!r} has {key}={vtype.get(key)}; PROFILES has {value}')


def summary(cars):
    """Per driver type and over all background cars: how many, how many had their speed factor raised for their start
    speed, and each value's least, mean and greatest."""
    def stats(rows):
        out = dict(cars=len(rows), speed_raised_for_start=sum(row['speedFactor'] > row['drawn_speedFactor']
                                                               for row in rows))
        for key in VALUES:
            values = [row[key] for row in rows]
            out[key] = dict(min=min(values), mean=round(sum(values) / len(values), 6), max=max(values)) if values \
                else None
        return out
    by_type = {}
    for car in cars.values():
        by_type.setdefault(car['type'], []).append(car)
    return dict(all=stats(list(cars.values())), by_type={k: stats(v) for k, v in sorted(by_type.items())})


def _start_lane(vehicle, routes):
    """The lane a vehicle of the writer's file starts on: its route's departEdge-th edge, lane departLane."""
    edges = routes[vehicle.get('route')]
    edge, lane = int(vehicle.get('departEdge', '0')), vehicle.get('departLane')
    if not lane or not lane.isdigit():
        raise ValueError(f'Vehicle {vehicle.get("id")!r} has no numbered start lane ({lane!r})')
    return f'{edges[edge]}_{lane}'


def start_floor(depart_speed, limit):
    """The least speed factor that lets a car start at `depart_speed` on a lane with this limit, at the file's
    precision and rounded up."""
    if not limit > 0.:
        raise ValueError(f'A lane limit must be positive, not {limit!r}')
    return math.ceil(depart_speed / limit * 10 ** DIGITS - 1e-9) / 10 ** DIGITS


def apply(path, seed, background, lane_limits):
    """Give every background car in the routes file at `path` its own vType with its own values.

    `seed` is the row's seed, the one the demand writer drew the row's traffic from, and `background` names the
    variant and the road. `lane_limits` is every lane's limit as the episode sets it, for the start-speed rule.
    Returns the record kept in the episode's report: the background's name, draw and road, the seed, every background
    car's type, slot, drawn speed factor and values, and a summary. The file is rewritten only if it has a background
    car."""
    name, draw, road = _parse(background)
    tree = ET.parse(path)
    root = tree.getroot()
    children = list(root)
    types = {child.get('id'): child for child in children if child.tag == 'vType'}
    vehicles = [child for child in children if child.tag == 'vehicle']
    if any(v.get('type') not in PROFILES and v.get('type') != CONTROLLED for v in vehicles):
        unknown = sorted({v.get('type') for v in vehicles} - set(PROFILES) - {CONTROLLED})
        raise ValueError(f'Vehicles of unknown types {unknown}')
    background_cars = [v for v in vehicles if v.get('type') != CONTROLLED]
    routes = {child.get('id'): child.get('edges').split() for child in children if child.tag == 'route'}
    record = dict(name=name, draw=draw, road=road, seed=int(seed), cars={})
    if not background_cars:
        record['summary'] = summary({})
        record['file_changed'] = False
        return record
    used = {v.get('type') for v in background_cars}
    _check_types(types, used)
    made = []
    for vehicle in background_cars:
        vid, profile = vehicle.get('id'), vehicle.get('type')
        slots = [p.get('value') for p in vehicle.findall('param') if p.get('key') == SLOT]
        if len(slots) != 1 or not slots[0]:
            raise ValueError(f'Vehicle {vid!r} has no single {SLOT}')
        values = car_values(profile, road, seed, slots[0], draw)
        drawn = values['speedFactor']
        floor = start_floor(float(vehicle.get('departSpeed')), lane_limits[_start_lane(vehicle, routes)])
        values['speedFactor'] = max(drawn, floor)
        type_id = f'{profile}.{vid}'
        if type_id in types:
            raise ValueError(f'The routes file already defines {type_id!r}')
        attributes = dict(types[profile].attrib, id=type_id, **{key: repr(value) for key, value in values.items()})
        made.append(ET.Element('vType', attributes))
        vehicle.set('type', type_id)
        ET.SubElement(vehicle, 'param', key='research.background', value=name if not draw else f'{name}#{draw}')
        record['cars'][vid] = dict(type=profile, slot=slots[0], drawn_speedFactor=drawn, **values)
    # the per-car types go where the three types were, ahead of the routes and vehicles that use them; all three
    # types come out, used or not, since no car uses them any more
    present = [types[profile] for profile in PROFILES if profile in types]
    first = min(children.index(element) for element in present)
    for element in present:
        root.remove(element)
    for offset, element in enumerate(made):
        root.insert(first + offset, element)
    if any(t.get('id') in PROFILES for t in root.iter('vType')):
        raise AssertionError('A driver type is still defined after the rewrite')
    tree.write(path, encoding='utf-8', xml_declaration=True)
    record['summary'] = summary(record['cars'])
    record['file_changed'] = True
    return record


def verify(conn, cars):
    """Each background car's four values as SUMO has them, against the values written for it. Cars not in the
    simulation are listed, not checked. Raises on any difference over TOLERANCE."""
    present = set(conn.vehicle.getIDList())
    read = dict(speedFactor=conn.vehicle.getSpeedFactor, accel=conn.vehicle.getAccel,
                decel=conn.vehicle.getDecel, tau=conn.vehicle.getTau)
    checked, absent, largest = 0, [], 0.
    for vid in sorted(cars):
        if vid not in present:
            absent.append(vid)
            continue
        for key, get in read.items():
            error = abs(float(get(vid)) - cars[vid][key])
            largest = max(largest, error)
            if error > TOLERANCE:
                raise RuntimeError(f'SUMO has {key}={get(vid)} for {vid}; the routes file has {cars[vid][key]}')
        checked += 1
    return dict(checked=checked, absent=absent, largest_difference=largest)
