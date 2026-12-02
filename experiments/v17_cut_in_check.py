"""Decision v17-3 ("Test traffic variant", December 2, 2026): checks of the 'eidm-cah' background driver
(experiments/v15_pool.EIDM_CAH) on a straight test road, before any study row runs with it.

Uncharged: no row set, no pool, no study or held-out row. One libsumo simulation at a time in this process, each a few
hundred 0.1 s steps, on a two-edge road built here with netconvert: a 300 m two-lane 'ramp' edge at 13.41 m/s (the study
networks' ramp limit) joining a 3 km two-lane 'main' edge at 26.82 m/s. The vTypes are written as the v14 demand writer
writes them (traffic/highway_v05_demand.py: our cars' Krauss 'controlled' type and the three IDM profiles), then
rewritten by experiments/v15_pool.set_background, the code the workers run. SUMO options are the environment's
(environments/i110_merge_env.py and highway_environment_v05.py): 0.1 s steps, --lanechange.duration 3, collisions warned.

What it measures, for the background car 'bg' (IDM as recorded, the variant, and controls), with bg's own lane changes
switched off (laneChangeMode 0) so that what is measured is its car-following:
- cut_in: our car 'agent_0' (speed held, safety checks off) changes into bg's lane at a set gap and speed difference;
  bg's hardest braking, its time below -3 m/s^2 (the gate's nearby-braking line), the smallest gap, SUMO's emergency
  braking warnings (parsed by traffic/sumo_warnings.py, as the environment does) and collisions;
- leader_braking: bg follows agent_0, which brakes at 3 or 7 m/s^2: the variant must still brake for a car that really
  brakes, without a collision;
- spacing: bg's settled gap behind a leader at constant speed (the variant's Improved IDM follows closer than IDM near
  its desired speed);
- ramp_to_main: bg's speeds after it leaves the 13.41 m/s ramp (the variant ramps its desired speed over tpreview, 4 s);
- attributes: each switched-off EIDM extension, switched back on, changes the trace (so SUMO reads that attribute;
  our routes files aren't validated against SUMO's schema, so a misspelled attribute would be ignored silently), and
  the variant gives the same trace under two SUMO seeds while EIDM's default driver errors don't.

usage: python experiments/v17_cut_in_check.py
writes outputs/highway-merge-v17/variant/cut-in-check/ (routes, logs) and
documentation/evidence/v17-merge/variant/cut-in-check.json
"""
from __future__ import annotations

import json
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_pool as P                  # noqa: E402
from traffic import highway_v05_demand as D             # noqa: E402
from traffic import sumo_warnings as W                  # noqa: E402
from traffic.sumo_backend import find_sumo_binary       # noqa: E402

SCHEMA = 'highway_merge_v17_cut_in_check_v01'
OUT = ROOT / 'outputs/highway-merge-v17/variant/cut-in-check'
EVIDENCE = ROOT / 'documentation/evidence/v17-merge/variant/cut-in-check.json'
DT = .1
RAMP_LIMIT, MAIN_LIMIT = 13.41, 26.82
RAMP_M, MAIN_M = 300., 3000.
LANE_CHANGE_S = 3.
PROFILE = 'native_balanced'                             # the middle profile (tau 1.75 s, accel 2.0)
GAPS_M = (5., 10., 15., 20., 30., 40.)
SPEED_DIFFS = (0., -5., -10.)                           # our car's speed minus bg's (bg at 25 m/s)
MODELS = {                                              # name: (set_background model, attribute overrides)
    'idm': ('idm', {}),
    'eidm-cah': ('eidm-cah', {}),
    'eidm-coolness-0': ('eidm-cah', dict(ccoolness='0')),
}
CONTROLS = {                                            # each extension the variant switches off, back at its default
    'ccoolness': dict(ccoolness='0'),
    'treaction': dict(treaction='0.5'),
    'jerkmax': dict(jerkmax='3'),
    'taccmax': dict(taccmax='1.2'),
    'driver_errors': dict(sigmaleader='0.02', sigmagap='0.1', sigmaerror='0.04'),
}


def network(directory):
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'road.nod.xml').write_text(
        '<nodes><node id="a" x="-300" y="0"/><node id="b" x="0" y="0"/><node id="c" x="3000" y="0"/></nodes>\n')
    (directory / 'road.edg.xml').write_text(
        f'<edges><edge id="ramp" from="a" to="b" numLanes="2" speed="{RAMP_LIMIT}"/>'
        f'<edge id="main" from="b" to="c" numLanes="2" speed="{MAIN_LIMIT}"/></edges>\n')
    net = directory / 'road.net.xml'
    netconvert = find_sumo_binary().parent / ('netconvert.exe' if find_sumo_binary().suffix == '.exe' else 'netconvert')
    subprocess.run([str(netconvert), '--node-files', str(directory / 'road.nod.xml'), '--edge-files',
                    str(directory / 'road.edg.xml'), '--output-file', str(net), '--no-turnarounds', 'true'],
                   check=True, capture_output=True)
    return net


def routes(path, model, overrides, vehicles):
    """The demand writer's vTypes (traffic/highway_v05_demand.py), the pool's rewrite, then any control overrides."""
    root = ET.Element('routes')
    common = dict(length=str(D.LENGTH), minGap=str(D.MIN_GAP), emergencyDecel='9', maxSpeed=str(D.CAP),
                  speedDev='0', sigma='0')
    ET.SubElement(root, 'vType', id='controlled', carFollowModel='Krauss', tau='1.5', accel='2', decel='4.5',
                  speedFactor='1', **common)
    for name, profile in D.PROFILES.items():
        ET.SubElement(root, 'vType', id=name, carFollowModel='IDM', **{k: str(v) for k, v in profile.items()},
                      **common)
    ET.SubElement(root, 'route', id='main', edges='main')
    ET.SubElement(root, 'route', id='ramp', edges='ramp main')
    for vehicle in sorted(vehicles, key=lambda v: float(v['depart'])):
        ET.SubElement(root, 'vehicle', **{k: str(v) for k, v in vehicle.items()})
    ET.ElementTree(root).write(path, encoding='UTF-8', xml_declaration=True)
    P.set_background(path, model)
    if overrides:
        tree = ET.parse(path)
        for vtype in tree.getroot().iter('vType'):
            if vtype.get('id') in P.BACKGROUND_PROFILES:
                for key, value in overrides.items():
                    vtype.set(key, value)
        tree.write(path, encoding='UTF-8', xml_declaration=True)
    return {t.get('id'): dict(t.attrib) for t in ET.parse(path).getroot().iter('vType')}


def simulate(net, name, model_name, vehicles, control, seconds, *, overrides=None, seed=1):
    """Run one scenario; returns (trace, collisions, emergencies, vTypes). `control(sumo, t)` commands agent_0."""
    import libsumo
    model, extra = MODELS[model_name] if model_name in MODELS else (model_name, {})
    directory = OUT / name
    directory.mkdir(parents=True, exist_ok=True)
    types = routes(directory / 'routes.rou.xml', model, {**extra, **(overrides or {})}, vehicles)
    log = directory / 'sumo-errors.log'
    libsumo.start([str(find_sumo_binary()), '-n', str(net), '-r', str(directory / 'routes.rou.xml'), '--seed', str(seed),
                   '--step-length', str(DT), '--no-step-log', 'true', '--duration-log.disable', 'true',
                   '--time-to-teleport', '-1', '--collision.action', 'warn', '--collision.check-junctions', 'true',
                   '--lanechange.duration', str(LANE_CHANGE_S), '--error-log', str(log)])
    trace, collisions, pinned = [], [], False
    try:
        for _ in range(int(round(seconds / DT))):
            now = libsumo.simulation.getTime()
            present = libsumo.vehicle.getIDList()
            if not pinned and 'bg' in present:
                # bg keeps its lane, so what is measured is its car-following, not an escape into the other lane
                libsumo.vehicle.setLaneChangeMode('bg', 0)
                pinned = True
            if control is not None and 'agent_0' in present:
                control(libsumo, now)
            libsumo.simulationStep()
            row = dict(t=round(libsumo.simulation.getTime(), 1))
            for vid in sorted(libsumo.vehicle.getIDList()):
                row[vid] = (libsumo.vehicle.getRoadID(vid), round(libsumo.vehicle.getLanePosition(vid), 4),
                            libsumo.vehicle.getLaneIndex(vid), round(libsumo.vehicle.getSpeed(vid), 4),
                            round(libsumo.vehicle.getAcceleration(vid), 4))
            collisions += [dict(t=row['t'], collider=c.collider, victim=c.victim)
                           for c in libsumo.simulation.getCollisions()]
            trace.append(row)
    finally:
        libsumo.close()
    emergencies = W.native_emergency_report(log)
    return trace, collisions, emergencies, types


def _bg(row):
    return row.get('bg')


def summary(trace, collisions, emergencies, start_t=0.):
    """bg after `start_t`: hardest braking, seconds below -3 m/s^2, smallest gap to agent_0 ahead on 'main'."""
    accels, gaps, below = [], [], 0
    for row in trace:
        bg, ours = row.get('bg'), row.get('agent_0')
        if bg is None or row['t'] <= start_t + 1e-9:
            continue
        accels.append((bg[4], row['t']))
        below += bg[4] < -3.
        if ours is not None and bg[0] == ours[0] == 'main' and ours[1] > bg[1]:
            gaps.append(round(ours[1] - D.LENGTH - bg[1], 3))
    low = min(accels) if accels else (None, None)
    bg_events = [dict(t=e['time_s'], decel=e['native_reported_decel']) for e in emergencies.get('events') or []
                 if e['vehicle_id'] == 'bg']
    return dict(min_accel_m_s2=low[0], at_s=low[1], seconds_below_3=round(below * DT, 1),
                min_gap_m=min(gaps) if gaps else None, emergencies=bg_events,
                other_emergencies=[e['line'] for e in emergencies.get('events') or [] if e['vehicle_id'] != 'bg'],
                collisions=collisions)


def hold(speed, lane=None):
    """agent_0 keeps `speed` with SUMO's safety checks off; with `lane`, it changes there at once, unchecked."""
    state = {}

    def control(sumo, now):
        if not state:
            sumo.vehicle.setSpeedMode('agent_0', 0)
            sumo.vehicle.setLaneChangeMode('agent_0', 0)
            if lane is not None:
                sumo.vehicle.changeLane('agent_0', lane, 100.)
            state['done'] = True
        sumo.vehicle.setSpeed('agent_0', speed)
    return control


def profile_of(speed_at):
    """agent_0 follows a speed profile speed_at(t), safety checks off."""
    def control(sumo, now):
        sumo.vehicle.setSpeedMode('agent_0', 0)
        sumo.vehicle.setSpeed('agent_0', max(0., speed_at(now)))
    return control


def cut_in(net, model, profile, gap, diff, *, overrides=None, seed=1, tag=''):
    bg_x = 200.
    vehicles = [dict(id='bg', type=profile, route='main', depart=0, departLane=0, departPos=bg_x, departSpeed=25.),
                dict(id='agent_0', type='controlled', route='main', depart=0, departLane=1,
                     departPos=bg_x + gap + D.LENGTH, departSpeed=25. + diff)]
    name = f'cut-in/{model}{tag}/{profile}/g{gap:g}-dv{diff:g}-s{seed}'
    return simulate(net, name, model, vehicles, hold(25. + diff, lane=0), 25., overrides=overrides, seed=seed)


def leader_braking(net, model, decel, *, overrides=None, tag=''):
    """bg settles 60 s behind agent_0 at 25 m/s, then agent_0 brakes at `decel` to 10 m/s (3) or to a stop (7)."""
    floor = 10. if decel < 5 else 0.
    vehicles = [dict(id='bg', type=PROFILE, route='main', depart=0, departLane=0, departPos=100., departSpeed=25.),
                dict(id='agent_0', type='controlled', route='main', depart=0, departLane=0, departPos=200.,
                     departSpeed=25.)]
    control = profile_of(lambda t: 25. if t < 60. else max(floor, 25. - decel * (t - 60.)))
    return simulate(net, f'leader-braking/{model}{tag}/d{decel:g}', model, vehicles, control, 80., overrides=overrides)


def spacing(net, model, speed):
    vehicles = [dict(id='bg', type=PROFILE, route='main', depart=0, departLane=0, departPos=50., departSpeed=speed),
                dict(id='agent_0', type='controlled', route='main', depart=0, departLane=0, departPos=250.,
                     departSpeed=speed)]
    trace, collisions, emergencies, _ = simulate(net, f'spacing/{model}/v{speed:g}', model, vehicles,
                                                 profile_of(lambda t: speed), 100.)
    gaps = {}
    for at in (80., 100.):
        row = next(r for r in trace if abs(r['t'] - at) < 1e-6)
        gaps[f'{at:g}'] = round(row['agent_0'][1] - D.LENGTH - row['bg'][1], 2)
    return dict(gap_m_at_s=gaps, bg_speed_m_s=trace[-1]['bg'][3], collisions=collisions,
                emergencies=emergencies['unique_events'])


def ramp_to_main(net, model):
    vehicles = [dict(id='bg', type=PROFILE, route='ramp', depart=0, departLane=0, departPos=100., departSpeed=13.)]
    trace, _, _, _ = simulate(net, f'ramp-to-main/{model}', model, vehicles, None, 40.)
    entered = next(r['t'] for r in trace if r.get('bg') and r['bg'][0] == 'main')
    speeds = {}
    for after in (2, 4, 6, 8, 10, 15):
        row = next((r for r in trace if r.get('bg') and abs(r['t'] - entered - after) < 1e-6), None)
        speeds[str(after)] = row['bg'][3] if row else None
    return dict(entered_main_s=entered, speed_after_s=speeds)


def stop_and_go(net, model, *, overrides=None, tag=''):
    """agent_0 stands at 600 m for 45 s, then drives off at 2 m/s^2 to 20 m/s; bg comes up behind it from 300 m at
    20 m/s and stops behind it first."""
    vehicles = [dict(id='bg', type=PROFILE, route='main', depart=0, departLane=0, departPos=300., departSpeed=20.),
                dict(id='agent_0', type='controlled', route='main', depart=0, departLane=0, departPos=600.,
                     departSpeed=0.)]
    control = profile_of(lambda t: 0. if t < 45. else min(20., 2. * (t - 45.)))
    return simulate(net, f'stop-and-go/{model}{tag}', model, vehicles, control, 75., overrides=overrides)


def leader_leaves(net, model, *, overrides=None, tag=''):
    """bg follows agent_0 at 10 m/s; at 40 s agent_0 moves to the other lane, and bg is free to speed up (where a jerk
    limit would bind: SUMO's EIDM clamps a braking step only down to the safe speed, so braking can't show it)."""
    vehicles = [dict(id='bg', type=PROFILE, route='main', depart=0, departLane=0, departPos=100., departSpeed=10.),
                dict(id='agent_0', type='controlled', route='main', depart=0, departLane=0, departPos=160.,
                     departSpeed=10.)]
    state = {}

    def control(sumo, now):
        if not state:
            sumo.vehicle.setSpeedMode('agent_0', 0)
            sumo.vehicle.setLaneChangeMode('agent_0', 0)
            state['set'] = True
        if now >= 40. and 'moved' not in state:
            sumo.vehicle.changeLane('agent_0', 1, 100.)
            state['moved'] = True
        sumo.vehicle.setSpeed('agent_0', 10.)
    return simulate(net, f'leader-leaves/{model}{tag}', model, vehicles, control, 60., overrides=overrides)


def main():
    import libsumo
    net = network(OUT / 'road')
    result = dict(schema=SCHEMA, simulator='SUMO (libsumo) ' + libsumo.getVersion()[1] + '; no physics',
                  charged=False, rows='none: a test road built here, no row set',
                  background_profile=PROFILE, gaps_m=GAPS_M, speed_differences_m_s=SPEED_DIFFS)
    _, _, _, types = cut_in(net, 'eidm-cah', PROFILE, 20., 0.)
    result['vtypes_written'] = types
    grid = []
    for model in MODELS:
        for gap in GAPS_M:
            for diff in SPEED_DIFFS:
                trace, collisions, emergencies, _ = cut_in(net, model, PROFILE, gap, diff)
                grid.append(dict(model=model, profile=PROFILE, gap_m=gap, speed_difference_m_s=diff,
                                 kinematic_need_m_s2=round(diff * diff / (2 * gap), 2),
                                 **summary(trace, collisions, emergencies)))
        for profile in P.BACKGROUND_PROFILES:
            if profile != PROFILE:
                for gap, diff in ((10., 0.), (20., -5.)):
                    trace, collisions, emergencies, _ = cut_in(net, model, profile, gap, diff)
                    grid.append(dict(model=model, profile=profile, gap_m=gap, speed_difference_m_s=diff,
                                     kinematic_need_m_s2=round(diff * diff / (2 * gap), 2),
                                     **summary(trace, collisions, emergencies)))
    result['cut_in'] = grid
    result['leader_braking'] = {f'{model} at {decel:g} m/s^2': summary(*leader_braking(net, model, decel)[:3], start_t=60.)
                                for model in ('idm', 'eidm-cah') for decel in (3., 7.)}
    result['spacing'] = {model: {f'{v:g}': spacing(net, model, v) for v in (15., 20., 25.)} for model in ('idm', 'eidm-cah')}
    result['ramp_to_main'] = {model: ramp_to_main(net, model) for model in ('idm', 'eidm-cah')}
    # each switched-off extension, back at its default: the trace must change (SUMO reads the attribute)
    base = dict(cut=cut_in(net, 'eidm-cah', PROFILE, 10., 0.)[0], brake=leader_braking(net, 'eidm-cah', 3.)[0],
                stop=stop_and_go(net, 'eidm-cah')[0], leave=leader_leaves(net, 'eidm-cah')[0])
    checks = {}
    for name, overrides in CONTROLS.items():
        if name == 'ccoolness':
            other = cut_in(net, 'eidm-cah', PROFILE, 10., 0., overrides=overrides, tag='-control')[0]
            checks[name] = dict(scenario='cut-in 10 m, same speed', changed=other != base['cut'])
        elif name == 'taccmax':
            other = stop_and_go(net, 'eidm-cah', overrides=overrides, tag='-control')[0]
            checks[name] = dict(scenario='stop and go', changed=other != base['stop'])
        elif name == 'driver_errors':
            a = cut_in(net, 'eidm-cah', PROFILE, 20., -5., seed=1, tag='-seed')[0]
            b = cut_in(net, 'eidm-cah', PROFILE, 20., -5., seed=2, tag='-seed')[0]
            c = cut_in(net, 'eidm-cah', PROFILE, 20., -5., overrides=overrides, seed=1, tag='-errors')[0]
            d = cut_in(net, 'eidm-cah', PROFILE, 20., -5., overrides=overrides, seed=2, tag='-errors')[0]
            checks[name] = dict(scenario='cut-in 20 m, 5 m/s slower, SUMO seeds 1 and 2',
                                variant_same_under_both_seeds=a == b, defaults_differ_between_seeds=c != d,
                                changed=a != c)
        elif name == 'jerkmax':
            braking = leader_braking(net, 'eidm-cah', 3., overrides=overrides, tag=f'-{name}')[0]
            leaving = leader_leaves(net, 'eidm-cah', overrides=overrides, tag=f'-{name}')[0]
            checks[name] = dict(scenario='leader braking at 3 m/s^2; leader leaves (speeding up)',
                                changed_braking=braking != base['brake'], changed=leaving != base['leave'])
        else:
            other = leader_braking(net, 'eidm-cah', 3., overrides=overrides, tag=f'-{name}')[0]
            checks[name] = dict(scenario='leader braking at 3 m/s^2', changed=other != base['brake'])
    result['attributes'] = checks
    again = cut_in(net, 'eidm-cah', PROFILE, 10., 0., tag='-again')[0]
    result['repeat_identical'] = again == base['cut']
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    EVIDENCE.write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8', newline='\n')
    print(json.dumps(dict(attributes=checks, repeat_identical=result['repeat_identical']), indent=1))
    return result


if __name__ == '__main__':
    main()
