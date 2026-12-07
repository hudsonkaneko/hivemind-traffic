"""The per-car spread background (traffic/hivemind_spread.py): its draws, its rewrite of a routes file, its read-back
from SUMO, and how the environment, the pool and the row sets carry it. None of these tests runs SUMO."""
import importlib.util
import statistics
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from traffic import hivemind_spread as SP
from traffic.highway_v05_demand import CAP, LENGTH, MIN_GAP, PROFILES

BACKGROUND = dict(name=SP.NAME, draw=0)                 # as a row carries it
ROAD = 'road-a'                                         # the pool passes the case's network checksum
SPREAD = dict(BACKGROUND, road=ROAD)                    # as the environment gets it
LIMITS = {f'sb{e}_{k}': CAP for e in (1, 2) for k in range(3)}     # every lane's limit, as the episode sets it


def write_routes(path, cars):
    """A routes file laid out as the demand writer lays it out. `cars`: (vehicle id, type, slot) in file order."""
    root = ET.Element('routes')
    common = dict(length=str(LENGTH), minGap=str(MIN_GAP), emergencyDecel='9', maxSpeed=str(CAP), speedDev='0',
                  sigma='0')
    ET.SubElement(root, 'vType', id='controlled', carFollowModel='Krauss', tau='1.5', accel='2', decel='4.5',
                  speedFactor='1', **common)
    for name, profile in PROFILES.items():
        ET.SubElement(root, 'vType', id=name, carFollowModel='IDM', **{k: str(v) for k, v in profile.items()},
                      **common)
    ET.SubElement(root, 'route', id='main', edges='sb1 sb2')
    for k, (vid, kind, slot) in enumerate(cars):
        vehicle = ET.SubElement(root, 'vehicle', id=vid, type=kind, route='main', depart='0.0', departEdge='0',
                                departLane=str(k % 3), departPos=str(300. - 20. * k), departSpeed='20.0')
        for key, value in (('research.origin', 'main'), ('research.population_slot', slot),
                           ('research.initial_cohort', 'true')):
            ET.SubElement(vehicle, 'param', key=key, value=value)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    return path


ROW = [('agent_0', 'controlled', 'main_0'), ('main_1', 'native_cautious', 'main_1'),
       ('agent_1', 'controlled', 'main_2'), ('main_3', 'native_balanced', 'main_3'),
       ('main_4', 'native_attentive', 'main_4'), ('ramp_0', 'native_cautious', 'ramp_0')]


# --------------------------------------------------------------------------- the draws

def test_each_value_stays_inside_its_limits_and_around_its_type():
    for profile, p in PROFILES.items():
        cars = [SP.car_values(profile, ROAD, 7400001, f'slot_{k}') for k in range(2000)]
        speed = [c['speedFactor'] / p['speedFactor'] for c in cars]
        accel = [c['accel'] / p['accel'] for c in cars]
        assert all(.84 - 1e-4 <= f <= 1.16 + 1e-4 for f in speed)
        assert abs(statistics.mean(speed) - 1.) < .006 and .06 < statistics.pstdev(speed) < .08
        assert all(.85 - 1e-4 <= a <= 1.15 + 1e-4 for a in accel) and abs(statistics.mean(accel) - 1.) < .01
        assert all(4.5 <= c['decel'] <= 4.5 * 1.15 + 1e-4 for c in cars)          # firmer only, never softer
        assert abs(statistics.mean(c['decel'] for c in cars) - 4.5 * 1.075) < .01
        assert all(p['tau'] * .85 - 1e-4 <= c['tau'] <= SP.TAU_MAX_S for c in cars)
    cautious = [SP.car_values('native_cautious', ROAD, 7400001, f'slot_{k}')['tau'] for k in range(2000)]
    assert .45 < sum(t == 2. for t in cautious) / len(cautious) < .55          # half of them at the 2.0 s cap
    assert SP.TAU_MAX_S == 2. and SP.DECEL_MIN == 4.5                           # the start check's own limits


def test_a_cars_values_depend_on_its_road_its_row_its_slot_and_the_draw_number_only():
    one = SP.car_values('native_balanced', ROAD, 7400001, 'main_3')
    assert SP.car_values('native_balanced', ROAD, 7400001, 'main_3') == one
    assert SP.car_values('native_balanced', 'road-b', 7400001, 'main_3') != one     # the same seed on another road
    assert SP.car_values('native_balanced', ROAD, 7400002, 'main_3') != one
    assert SP.car_values('native_balanced', ROAD, 7400001, 'main_4') != one
    assert SP.car_values('native_balanced', ROAD, 7400001, 'main_3', draw=1) != one
    assert all(len(str(v).split('.')[-1]) <= SP.DIGITS for v in one.values())    # as written into the file


# --------------------------------------------------------------------------- the routes file

def test_every_background_car_gets_its_own_type_and_ours_are_untouched(tmp_path):
    path = write_routes(tmp_path / 'routes.xml', ROW)
    record = SP.apply(path, 7400001, SPREAD, LIMITS)
    root = ET.parse(path).getroot()
    children = list(root)
    types = {t.get('id'): t for t in root.findall('vType')}
    assert set(types) == {'controlled', 'native_cautious.main_1', 'native_balanced.main_3',
                          'native_attentive.main_4', 'native_cautious.ramp_0'}      # the three types are gone
    assert types['controlled'].attrib['carFollowModel'] == 'Krauss' and types['controlled'].get('tau') == '1.5'
    last_type = max(children.index(t) for t in types.values())
    assert all(children.index(e) > last_type for e in children if e.tag in ('route', 'vehicle'))
    vehicles = {v.get('id'): v for v in root.findall('vehicle')}
    assert [v.get('id') for v in root.findall('vehicle')] == [vid for vid, _, _ in ROW]      # order kept
    for vid, kind, slot in ROW:
        params = {p.get('key'): p.get('value') for p in vehicles[vid].findall('param')}
        if kind == 'controlled':
            assert vehicles[vid].get('type') == 'controlled' and 'research.background' not in params
            assert vid not in record['cars']
            continue
        vtype = types[f'{kind}.{vid}']
        assert vehicles[vid].get('type') == vtype.get('id') and params['research.background'] == SP.NAME
        drawn = SP.car_values(kind, ROAD, 7400001, slot)
        assert record['cars'][vid] == dict(type=kind, slot=slot, drawn_speedFactor=drawn['speedFactor'], **drawn)
        for key in SP.VALUES:
            assert float(vtype.get(key)) == record['cars'][vid][key]
        for key in ('carFollowModel', 'length', 'minGap', 'emergencyDecel', 'maxSpeed', 'speedDev', 'sigma'):
            assert vtype.get(key) == ET.parse(write_routes(tmp_path / 'plain.xml', ROW)).getroot().find(
                f"vType[@id='{kind}']").get(key)
    assert record['file_changed'] and record['summary']['all']['cars'] == 4 and record['road'] == ROAD
    assert record['summary']['by_type']['native_cautious']['cars'] == 2


def test_a_background_car_gets_the_same_values_whichever_cars_are_ours(tmp_path):
    # the same physical cars; in the second row main_1 and main_4 are ours and main_0 is not
    other = [('main_0', 'native_balanced', 'main_0'), ('agent_0', 'controlled', 'main_1'),
             ('agent_1', 'controlled', 'main_2'), ('main_3', 'native_balanced', 'main_3'),
             ('agent_2', 'controlled', 'main_4'), ('ramp_0', 'native_cautious', 'ramp_0')]
    a = SP.apply(write_routes(tmp_path / 'a.xml', ROW), 7400001, SPREAD, LIMITS)['cars']
    b = SP.apply(write_routes(tmp_path / 'b.xml', other), 7400001, SPREAD, LIMITS)['cars']
    assert set(a) & set(b) == {'main_3', 'ramp_0'} and all(a[v] == b[v] for v in ('main_3', 'ramp_0'))


def test_the_same_row_always_gives_the_same_file(tmp_path):
    one = write_routes(tmp_path / 'one.xml', ROW)
    two = write_routes(tmp_path / 'two.xml', ROW)
    SP.apply(one, 7400001, SPREAD, LIMITS)
    SP.apply(two, 7400001, SPREAD, LIMITS)
    assert one.read_bytes() == two.read_bytes()


def test_a_file_with_no_background_car_is_left_byte_for_byte(tmp_path):
    path = write_routes(tmp_path / 'ours.xml', [('agent_0', 'controlled', 'main_0'), ('agent_1', 'controlled', 'x')])
    before = path.read_bytes()
    record = SP.apply(path, 7400001, SPREAD, LIMITS)
    assert path.read_bytes() == before and record['cars'] == {} and not record['file_changed']


def test_anything_but_the_writers_own_types_is_refused(tmp_path):
    with pytest.raises(ValueError, match='Unknown background'):
        SP.apply(write_routes(tmp_path / 'a.xml', ROW), 1, dict(name='eidm', draw=0), LIMITS)
    with pytest.raises(ValueError, match='draw number'):
        SP.apply(write_routes(tmp_path / 'b.xml', ROW), 1, dict(name=SP.NAME, draw=-1), LIMITS)
    with pytest.raises(ValueError, match='Unknown background settings'):
        SP.apply(write_routes(tmp_path / 'c.xml', ROW), 1, dict(SPREAD, sigma=.5), LIMITS)
    with pytest.raises(ValueError, match='road must be named'):                  # the draws need the road
        SP.apply(write_routes(tmp_path / 'c.xml', ROW), 1, dict(BACKGROUND), LIMITS)
    with pytest.raises(ValueError, match='given as dict'):
        SP.apply(write_routes(tmp_path / 'c.xml', ROW), 1, SP.NAME, LIMITS)
    for change, message in ((dict(carFollowModel='Krauss'), 'not IDM'), (dict(sigma='0.5'), 'sigma'),
                            (dict(accel='2.5'), 'PROFILES')):
        path = write_routes(tmp_path / 'd.xml', ROW)
        tree = ET.parse(path)
        tree.getroot().find("vType[@id='native_balanced']").attrib.update(change)
        tree.write(path, encoding='utf-8', xml_declaration=True)
        with pytest.raises(ValueError, match=message):
            SP.apply(path, 1, SPREAD, LIMITS)
    with pytest.raises(ValueError, match='unknown types'):
        SP.apply(write_routes(tmp_path / 'e.xml', [('x', 'truck', 'main_0')]), 1, SPREAD, LIMITS)
    done = write_routes(tmp_path / 'f.xml', ROW)
    SP.apply(done, 1, SPREAD, LIMITS)
    with pytest.raises(ValueError, match='unknown types'):              # never applied twice
        SP.apply(done, 1, SPREAD, LIMITS)


def test_a_speed_factor_is_raised_just_enough_for_the_cars_own_start_speed(tmp_path):
    # SUMO refuses a car whose start speed is over its start lane's limit times its speed factor
    assert SP.start_floor(24.6815, CAP) == .9202 and SP.start_floor(CAP * .9, CAP) == .9
    path = write_routes(tmp_path / 'fast.xml', ROW)
    tree = ET.parse(path)
    for vehicle in tree.getroot().findall('vehicle'):
        vehicle.set('departSpeed', repr(CAP * .92))                              # the writer's fastest start
    tree.write(path, encoding='utf-8', xml_declaration=True)
    cars = SP.apply(path, 7400001, SPREAD, LIMITS)['cars']
    starts = {v.get('id'): v for v in ET.parse(path).getroot().findall('vehicle')}
    for vid, car in cars.items():
        assert car['speedFactor'] == max(car['drawn_speedFactor'], SP.start_floor(CAP * .92, CAP))
        assert car['speedFactor'] * CAP >= float(starts[vid].get('departSpeed')) - 1e-9    # starts are unchanged
    assert any(c['speedFactor'] > c['drawn_speedFactor'] for c in cars.values())
    assert all(c['speedFactor'] == c['drawn_speedFactor']
               for c in SP.apply(write_routes(tmp_path / 'slow.xml', ROW), 7400001, SPREAD, LIMITS)['cars'].values())


def test_the_pools_krauss_rewrite_refuses_a_file_under_the_spread(tmp_path):
    """The two do not combine: the krauss rewrite changes the three types, and under the spread no car uses them, so
    they are gone and it stops instead of changing nothing."""
    from experiments import v15_pool
    path = write_routes(tmp_path / 'routes.xml', ROW)
    SP.apply(path, 7400001, SPREAD, LIMITS)
    with pytest.raises(ValueError, match='Background vTypes missing'):
        v15_pool.set_background(str(path), 'krauss')


def test_the_attributes_written_are_ones_sumos_schema_declares(tmp_path):
    spec = importlib.util.find_spec('sumo_data')
    schema = None
    for location in (spec.submodule_search_locations or []) if spec else []:
        candidate = Path(location) / 'data' / 'xsd' / 'types' / 'route.xsd'
        if candidate.exists():
            schema = candidate
    if schema is None:
        pytest.skip("SUMO's schema files are not installed here")
    xsd = '{http://www.w3.org/2001/XMLSchema}'
    root = ET.parse(schema).getroot()
    types = {t.get('name'): t for t in root.iter(f'{xsd}complexType') if t.get('name')}
    groups = {g.get('name'): g for g in root.iter(f'{xsd}attributeGroup') if g.get('name')}

    def attributes(node, seen):
        # SUMO 1.27 declares vTypeType's attributes on it; 1.29 has vTypeType extend vTypeBaseType, which declares them
        names = {a.get('name') for a in node.iter(f'{xsd}attribute') if a.get('name')}
        for ext in node.iter(f'{xsd}extension'):
            base = ext.get('base')
            if base in types and base not in seen:
                names |= attributes(types[base], seen | {base})
        for ref in node.iter(f'{xsd}attributeGroup'):
            name = ref.get('ref')
            if name in groups and name not in seen:
                names |= attributes(groups[name], seen | {name})
        return names

    declared = attributes(types['vTypeType'], {'vTypeType'})
    assert {'speedFactor', 'accel', 'decel', 'tau'} <= declared, sorted(declared)   # the schema was read
    path = write_routes(tmp_path / 'routes.xml', ROW)
    SP.apply(path, 7400001, SPREAD, LIMITS)
    for vtype in ET.parse(path).getroot().findall('vType'):
        assert set(vtype.attrib) <= declared, sorted(set(vtype.attrib) - declared)


# --------------------------------------------------------------------------- SUMO's read-back

class FakeVehicles:
    def __init__(self, values):
        self.values = values

    def getIDList(self):
        return tuple(self.values)

    def __getattr__(self, name):
        key = dict(getSpeedFactor='speedFactor', getAccel='accel', getDecel='decel', getTau='tau')[name]
        return lambda vid: self.values[vid][key]


def test_every_car_is_read_back_from_sumo_and_a_difference_stops_the_episode():
    cars = {vid: dict(type=kind, slot=vid, **SP.car_values(kind, ROAD, 1, vid))
            for vid, kind in (('main_1', 'native_cautious'), ('main_3', 'native_balanced'))}
    conn = type('Conn', (), {})()
    conn.vehicle = FakeVehicles({'main_1': dict(cars['main_1'])})
    assert SP.verify(conn, cars) == dict(checked=1, absent=['main_3'], largest_difference=0.)
    conn.vehicle = FakeVehicles({'main_1': dict(cars['main_1'], decel=cars['main_1']['decel'] + 1e-6),
                                 'main_3': dict(cars['main_3'])})
    with pytest.raises(RuntimeError, match='decel'):
        SP.verify(conn, cars)


# --------------------------------------------------------------------------- the environment, the pool, the rows

def test_the_environment_applies_it_after_writing_reads_it_back_and_reports_it(tmp_path, monkeypatch):
    from environments import hivemind_env as HE

    def write(self, path, seed):
        write_routes(path, ROW)
        self.population_manifest = 'the writer\'s manifest'

    monkeypatch.setattr(HE.HighwayFlowRLV14Env, '_write_demand', write)
    monkeypatch.setattr(HE.HighwayFlowRLV14Env, 'report', lambda self: dict(v14='as before'))
    env = HE.HivemindEnv.__new__(HE.HivemindEnv)
    env.graph, env.speed_limit_m_s = type('Graph', (), dict(speed_limits=dict(LIMITS, sb1_0=40.)))(), CAP
    assert HE.HivemindEnv.hive_lane_limits(env) == LIMITS                       # the map's, capped by the ceiling
    plain = tmp_path / 'plain.xml'
    assert HE.HivemindEnv._write_demand(env, plain, 7400001) is None
    assert plain.read_bytes() == write_routes(tmp_path / 'expected.xml', ROW).read_bytes()      # off: untouched
    assert env.hive_spread is None and HE.HivemindEnv.report(env) == dict(v14='as before')
    env.hive_background = dict(SPREAD)
    spread = tmp_path / 'spread.xml'
    HE.HivemindEnv._write_demand(env, spread, 7400001)
    assert env.population_manifest == 'the writer\'s manifest'
    assert set(env.hive_spread['cars']) == {'main_1', 'main_3', 'main_4', 'ramp_0'}
    env.conn = type('Conn', (), {})()
    env.conn.vehicle = FakeVehicles({vid: dict(v) for vid, v in env.hive_spread['cars'].items()})
    HE.HivemindEnv._hive_check_spread(env)
    report = HE.HivemindEnv.report(env)
    assert report['v14'] == 'as before' and report['hive_background']['in_sumo']['checked'] == 4
    assert report['hive_background']['cars'] == env.hive_spread['cars']


def test_the_pool_takes_the_background_from_the_row(monkeypatch):
    from experiments import hivemind_pool as H

    class Env:
        pass
    monkeypatch.setitem(H._ORIGINAL, 'env_for', lambda cfg, row, directory, env_class=None, **extra: Env())
    env = H._env_for({}, dict(background=dict(BACKGROUND), case=dict(id='x', network_sha256=ROAD)), None)
    assert env.hive_background == SPREAD                                       # the road from the case's network
    assert not hasattr(H._env_for({}, dict(case=dict(id='x', network_sha256=ROAD)), None), 'hive_background')
    with pytest.raises(ValueError, match='no pinned network'):
        H._env_for({}, dict(background=dict(BACKGROUND), case=dict(id='x')), None)


def test_only_the_development_sets_have_twins_and_they_are_the_same_rows():
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import hivemind_scenarios as S
    assert S.SPREAD_SETS == {'hivemind-p1+idm-spread-v1': 'hivemind-p1',
                             'hivemind-train+idm-spread-v1': 'hivemind-train'}
    assert S.SPREAD_BACKGROUND == BACKGROUND and set(S.SPREAD_SETS) <= set(S.ROW_SETS)
    cfg = contract.build_config(24)
    for twin, base in S.SPREAD_SETS.items():
        rows, plain = S.build(cfg, twin), S.build(cfg, base)
        assert len(rows) == len(plain) and all(r['background'] == BACKGROUND for r in rows)
        assert all(len(r['case']['network_sha256']) == 64 for r in rows)          # the road the pool keys them to
        assert [{k: v for k, v in r.items() if k != 'background'} for r in rows] == plain
