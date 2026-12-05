"""The per-car spread background's offline check: every development row's traffic file, written with and without
the spread, checked line by line. No SUMO runs: the demand writer and the rewrite are plain Python.

For each row of the two twin row sets (`hivemind-p1+idm-spread-v1`, 90 rows, and `hivemind-train+idm-spread-v1`,
240 rows), the row's environment is built the way the pool builds it (experiments/hivemind_pool._env_for, so the
row's `background` is what switches the spread on), and its traffic file is written twice. The first write is with
the spread off, as the plain row set has it; the second is with the spread on. It is then written once more with the
spread on, to check that it comes out the same. The checks:
- **limits:** each background car's speed factor, acceleration, braking and reaction time lie within their type's
  bounds, and no reaction time is over 2.0 s and no braking under 4.5 m/s^2 (the demand writer's start check);
- **the file:** every vehicle's type is defined before it is used and none of the three plain types is left. Our
  cars keep the 'controlled' type. Apart from its type and one added `research.background` parameter, every car is
  exactly as the plain file has it: start lane, place, speed and time;
- **rows where every car is ours:** the file is left byte for byte as written;
- **the same row twice:** the same bytes;
- **shares:** rows of one road and one seed differ only in which cars are ours. Each car that is a background car in
  several of them must have the same values in each;
- **SUMO's schema:** every attribute of every per-car type is one that SUMO's installed route schema declares;
- **start speeds:** every background car can start at its own start speed: its start lane's limit (as the episode
  sets it) times its speed factor is at least its start speed. SUMO refuses the car otherwise. Where the drawn factor
  falls short it is raised just enough, and the check counts those cars.

It also measures, without a check to pass, what the draws come to:
- **the values:** each driver type's values over its distinct cars. A car seen at several shares, the same car with
  the same values, is counted once;
- **top speeds:** each car's top speed on each lane limit along its route, with its type's speed factor and with its
  own. SUMO's rule is the lower of the car's maxSpeed and the lane's limit times its speed factor
  (MSLane::getVehicleMaxSpeed, SUMO 1.27.1). The lane limits are the episode's: the map's, capped by the row's speed
  ceiling, as the environment sets them when the episode starts. Where a lane's limit is the cars' own maxSpeed,
  a speed factor over 1 cannot raise a car's top speed.

The result goes to documentation/evidence/hivemind-spread/offline-check-v01.json, and the files to
outputs/hivemind-mappo/spread-01/offline-check/ (not in Git).

usage: python experiments/hivemind_spread_check.py
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

OUT = ROOT / 'outputs' / 'hivemind-mappo' / 'spread-01' / 'offline-check'
EVIDENCE = ROOT / 'documentation' / 'evidence' / 'hivemind-spread' / 'offline-check-v01.json'
SCHEMA = 'hivemind_spread_offline_check_v01'
XSD = '{http://www.w3.org/2001/XMLSchema}'


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def schema_attributes():
    """The attributes SUMO's installed route schema declares for a vType, or None if it is not installed."""
    spec = importlib.util.find_spec('sumo_data')
    for location in (spec.submodule_search_locations or []) if spec else []:
        path = Path(location) / 'data' / 'xsd' / 'types' / 'route.xsd'
        if path.exists():
            vtype = next(t for t in ET.parse(path).getroot().iter(f'{XSD}complexType') if t.get('name') == 'vTypeType')
            return path, {a.get('name') for a in vtype.iter(f'{XSD}attribute')}
    return None, None


def _vehicles(root):
    return {v.get('id'): v for v in root.findall('vehicle')}


def check_files(plain, spread, record, declared):
    """The file checks of one row. Returns the problems found (none expected)."""
    from traffic import hivemind_spread as SP
    from traffic.highway_v05_demand import PROFILES
    problems = []
    p_root, s_root = ET.parse(plain).getroot(), ET.parse(spread).getroot()
    p_cars, s_cars = _vehicles(p_root), _vehicles(s_root)
    if list(p_cars) != list(s_cars):
        problems.append('the vehicles or their order changed')
    if not record['cars']:
        if Path(plain).read_bytes() != Path(spread).read_bytes():
            problems.append('a row with no background car was rewritten')
        return problems
    order = list(s_root)
    types = {t.get('id'): t for t in s_root.findall('vType')}
    if set(types) & set(PROFILES):
        problems.append('a plain driver type is left in the file')
    for vid, car in s_cars.items():
        kind = car.get('type')
        if kind not in types or order.index(types[kind]) > order.index(car):
            problems.append(f'{vid}: type {kind} not defined before the car')
        before, after = dict(p_cars[vid].attrib), dict(car.attrib)
        params_before = [(p.get('key'), p.get('value')) for p in p_cars[vid].findall('param')]
        params_after = [(p.get('key'), p.get('value')) for p in car.findall('param')]
        if before.get('type') == SP.CONTROLLED:
            if after != before or params_after != params_before or vid in record['cars']:
                problems.append(f'{vid}: one of our cars changed')
            continue
        values = record['cars'].get(vid)
        if values is None or after.pop('type') != f'{before.pop("type")}.{vid}' or after != before:
            problems.append(f'{vid}: start or type not as the plain file has it')
            continue
        if params_after != params_before + [('research.background', record['name'])]:
            problems.append(f'{vid}: parameters changed')
        vtype = types[car.get('type')]
        if any(float(vtype.get(key)) != values[key] for key in SP.VALUES):
            problems.append(f'{vid}: the file and the record differ')
        if declared is not None and not set(vtype.attrib) <= declared:
            problems.append(f'{vid}: attributes SUMO does not declare {sorted(set(vtype.attrib) - declared)}')
        p = PROFILES[values['type']]
        bounds = dict(speedFactor=(p['speedFactor'] * SP.SPEED_CUT[0], p['speedFactor'] * SP.SPEED_CUT[1]),
                      accel=(p['accel'] * SP.ACCEL[0], p['accel'] * SP.ACCEL[1]),
                      decel=(SP.DECEL_MIN, p['decel'] * SP.DECEL[1]),
                      tau=(p['tau'] * SP.TAU[0], SP.TAU_MAX_S))
        for key, (low, high) in bounds.items():
            if not low - 5e-5 <= values[key] <= high + 5e-5:
                problems.append(f'{vid}: {key} {values[key]} outside {low:.4f} to {high:.4f}')
        if values['tau'] > SP.TAU_MAX_S or values['decel'] < SP.DECEL_MIN:
            problems.append(f'{vid}: outside the start check')
    return problems


def lane_limits(env):
    """Each lane's limit as the episode sets it: the map's, capped by the row's speed ceiling."""
    return env.hive_lane_limits()


def start_problems(env, path, record):
    """Background cars that SUMO would refuse at their start: start speed over start-lane limit x speed factor."""
    from traffic import hivemind_spread as SP
    root = ET.parse(path).getroot()
    routes = {route.get('id'): route.get('edges').split() for route in root.findall('route')}
    limits = lane_limits(env)
    out = []
    for vehicle in root.findall('vehicle'):
        car = record['cars'].get(vehicle.get('id'))
        if car is None:
            continue
        vid, start = vehicle.get('id'), float(vehicle.get('departSpeed'))
        limit = limits[SP._start_lane(vehicle, routes)]
        if car['speedFactor'] * limit < start - 1e-6:
            out.append(f'{vid}: starts at {start} over {limit} x {car["speedFactor"]}')
        if car['speedFactor'] != max(car['drawn_speedFactor'], SP.start_floor(start, limit)):
            out.append(f'{vid}: speed factor neither the drawn one nor the start floor')
    return out


def top_speeds(env, path, record):
    """Each background car's top speed on every lane limit along its route: (limit, with its type's speed factor,
    with its own, its maxSpeed). SUMO's rule: the lower of the car's maxSpeed and the lane's limit times its speed
    factor (MSLane::getVehicleMaxSpeed, SUMO 1.27.1)."""
    from traffic.highway_v05_demand import PROFILES
    root = ET.parse(path).getroot()
    routes = {route.get('id'): route.get('edges').split() for route in root.findall('route')}
    caps = {vtype.get('id'): float(vtype.get('maxSpeed')) for vtype in root.findall('vType')}
    limits = lane_limits(env)
    out = {}
    for vehicle in root.findall('vehicle'):
        car = record['cars'].get(vehicle.get('id'))
        if car is None:
            continue
        cap = caps[vehicle.get('type')]
        on_route = sorted({limits[lane] for edge in routes[vehicle.get('route')] for lane in env.graph.edges[edge]})
        factor = PROFILES[car['type']]['speedFactor']
        out[vehicle.get('id')] = [(limit, min(cap, limit * factor), min(cap, limit * car['speedFactor']), cap)
                                  for limit in on_route]
    return out


def main():
    from experiments import hivemind_pool as H
    from experiments import v15_pool as P
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import hivemind_scenarios as S
    from traffic import hivemind_spread as SP
    from traffic.highway_v05_demand import PROFILES
    H.install()
    started = time.time()
    cfg = contract.build_config(24)
    xsd_path, declared = schema_attributes()
    if OUT.exists():
        shutil.rmtree(OUT)
    OUT.mkdir(parents=True)
    rows_checked, problems, unchanged_all_ours, repeated_same, appearances = 0, [], 0, 0, 0
    shares = defaultdict(lambda: defaultdict(list))          # (road, seed) -> slot -> [values in each row]
    distinct = {}                                            # (road, seed, slot) -> the car's type and values
    speeds = {}                                              # (road, seed, slot) -> its top speeds (top_speeds)
    log = []
    for twin, base in S.SPREAD_SETS.items():
        rows, plain_rows = P._row_set(cfg, twin), P._row_set(cfg, base)
        for index, (row, plain_row) in enumerate(zip(rows, plain_rows)):
            if {k: v for k, v in row.items() if k != 'background'} != plain_row:
                problems.append(f'{twin} row {index}: not its development row')
            directory = OUT / base / f'{index:03d}'
            directory.mkdir(parents=True)
            env = H._env_for(cfg, row, directory)
            background = env.hive_background                 # as the pool sets it: the row's, with the road
            if background != dict(row['background'], road=row['case']['network_sha256']):
                problems.append(f'{twin} row {index}: the pool set {background}')
            env.hive_background = None
            env._write_demand(directory / 'plain.rou.xml', row['seed'])
            env.hive_background = background
            env._write_demand(directory / 'spread.rou.xml', row['seed'])
            record = env.hive_spread
            env._write_demand(directory / 'again.rou.xml', row['seed'])
            same = (directory / 'again.rou.xml').read_bytes() == (directory / 'spread.rou.xml').read_bytes()
            repeated_same += same
            if not same or env.hive_spread != record:
                problems.append(f'{twin} row {index}: the same row gave another file')
            found = check_files(directory / 'plain.rou.xml', directory / 'spread.rou.xml', record, declared)
            found += start_problems(env, directory / 'spread.rou.xml', record)
            problems += [f'{twin} row {index}: {p}' for p in found]
            if not record['cars']:
                unchanged_all_ours += not record['file_changed']
            road = row['case']['id'].split('-merge')[0]
            row_speeds = top_speeds(env, directory / 'spread.rou.xml', record)
            for vid, car in record['cars'].items():
                appearances += 1
                key = (road, row['seed'], car['slot'])
                distinct.setdefault(key, car)
                speeds.setdefault(key, (car['type'], row_speeds[vid]))
                shares[(road, row['seed'])][car['slot']].append(tuple(car[k] for k in SP.VALUES))
            log.append(dict(row_set=twin, row=index, case=row['case']['id'], seed=row['seed'],
                            ours=row['controlled_count'], cars=len(record['cars']), file_changed=record['file_changed'],
                            problems=found))
            rows_checked += 1
    compared = sum(len(v) > 1 for road in shares.values() for v in road.values())
    mismatched = [(road, slot) for road, slots in shares.items() for slot, v in slots.items() if len(set(v)) > 1]
    problems += [f'{road} {slot}: values differ between shares' for road, slot in mismatched]

    def spread_of(cars, key, base_value):
        values = [c[key] for c in cars]
        factors = [v / base_value for v in values]
        mean = sum(factors) / len(factors)
        return dict(min=min(values), mean=round(sum(values) / len(values), 4), max=max(values),
                    factor_mean=round(mean, 4),
                    factor_sd=round((sum((f - mean) ** 2 for f in factors) / len(factors)) ** .5, 4))
    by_type = defaultdict(list)                              # over distinct cars: one car at several shares once
    for car in distinct.values():
        by_type[car['type']].append(car)
    types = {}
    for kind, cars in sorted(by_type.items()):
        p = PROFILES[kind]
        types[kind] = dict(cars=len(cars), **{key: spread_of(cars, key, p[key]) for key in SP.VALUES},
                           tau_at_cap=sum(c['tau'] == SP.TAU_MAX_S for c in cars),
                           speed_raised_for_start=sum(c['speedFactor'] > c['drawn_speedFactor'] for c in cars),
                           speed_factor_over_1=sum(c['speedFactor'] > 1. for c in cars))
    # the speed draw itself, once per distinct car: it depends on the road, the seed and the slot, not on the type
    draws = {key: car['drawn_speedFactor'] / PROFILES[car['type']]['speedFactor'] for key, car in distinct.items()}
    by_seed_and_slot = defaultdict(dict)                     # (seed, slot) -> road -> its speed draw
    for (road, seed, slot), value in draws.items():
        by_seed_and_slot[(seed, slot)][road] = value
    on_several_roads = [v for v in by_seed_and_slot.values() if len(v) > 1]
    f = list(draws.values())
    f_mean = sum(f) / len(f)
    k = (SP.SPEED_CUT[1] - 1.) / SP.SPEED_DEV                  # the cut, in deviations (symmetric about 1)
    phi, inside = math.exp(-k * k / 2) / math.sqrt(2 * math.pi), math.erf(k / math.sqrt(2))
    speed_draws = dict(distinct=len(f), mean=round(f_mean, 4),
                       sd=round((sum((x - f_mean) ** 2 for x in f) / len(f)) ** .5, 4),
                       sd_expected=round(SP.SPEED_DEV * math.sqrt(1 - 2 * k * phi / inside), 4),
                       min=round(min(f), 4), max=round(max(f), 4))
    groups = defaultdict(list)                               # (road, lane limit, type) -> [(type's, own, maxSpeed)]
    for (road, seed, slot), (kind, entries) in speeds.items():
        for limit, plain, own, cap in entries:
            groups[(road, round(limit, 4), kind)].append((plain, own, cap))
    top = []
    for (road, limit, kind), entries in sorted(groups.items()):
        own = [e[1] for e in entries]
        top.append(dict(road=road, lane_limit_m_s=limit, type=kind, cars=len(entries),
                        with_type_factor_m_s=sorted({round(e[0], 4) for e in entries}),
                        with_own_factor_m_s=dict(min=round(min(own), 4), mean=round(sum(own) / len(own), 4),
                                                 max=round(max(own), 4)),
                        at_max_speed_with_type_factor=sum(e[0] >= e[2] - 1e-9 for e in entries),
                        at_max_speed_with_own_factor=sum(e[1] >= e[2] - 1e-9 for e in entries),
                        slower=sum(e[1] < e[0] - 1e-9 for e in entries),
                        faster=sum(e[1] > e[0] + 1e-9 for e in entries),
                        mean_change_m_s=round(sum(e[1] - e[0] for e in entries) / len(entries), 4)))
    commit = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(['git', 'status', '--porcelain', '--', 'traffic', 'environments', 'experiments'],
                                cwd=ROOT, capture_output=True, text=True).stdout.strip())
    result = dict(
        schema=SCHEMA, background=dict(S.SPREAD_BACKGROUND), sumo_runs=0,
        rule=dict(speed_deviation=SP.SPEED_DEV, speed_cut=list(SP.SPEED_CUT), accel=list(SP.ACCEL),
                  decel=list(SP.DECEL), tau=list(SP.TAU), tau_max_s=SP.TAU_MAX_S, decel_min=SP.DECEL_MIN,
                  salt=SP.SALT, digits=SP.DIGITS),
        rows=dict(checked=rows_checked, by_set={t: len(P._row_set(cfg, t)) for t in S.SPREAD_SETS},
                  all_ours_left_byte_for_byte=unchanged_all_ours, written_twice_same=repeated_same),
        cars=dict(appearances=appearances, distinct=len(distinct), by_type=types),
        speed_draws=speed_draws, top_speeds=top,
        roads=dict(seed_and_slot_on_more_than_one_road=len(on_several_roads),
                   of_them_with_one_speed_draw_on_two_roads=sum(len(set(v.values())) < len(v)
                                                               for v in on_several_roads)),
        shares=dict(roads_and_seeds=len(shares), cars_seen_in_more_than_one_share=compared,
                    cars_with_different_values=len(mismatched)),
        sumo_schema=dict(checked=declared is not None,
                         file=None if xsd_path is None else str(xsd_path.relative_to(xsd_path.parents[4]))),
        problems=problems, passed=not problems,
        code=dict(commit=commit, uncommitted_changes_in_code=dirty,
                  spread_module_sha256=_sha(ROOT / 'traffic' / 'hivemind_spread.py')),
        seconds=round(time.time() - started, 1),
        note='Offline only: the demand writer and the rewrite are plain Python and no SUMO ran. Whether SUMO reads '
             'every value as written is checked in each episode by the environment (hivemind_spread.verify), the '
             'first time episodes run under this background.')
    (OUT / 'rows.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in log), encoding='utf-8')
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    EVIDENCE.write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    print(json.dumps(dict(passed=result['passed'], rows=result['rows'], cars=result['cars']['appearances'],
                          distinct=result['cars']['distinct'], speed_draws=speed_draws, shares=result['shares'],
                          problems=problems[:10], seconds=result['seconds']), indent=1))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
