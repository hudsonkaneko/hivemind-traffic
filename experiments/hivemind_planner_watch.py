"""Cooperative planner, phase 1: the watch driver (documentation/hivemind-planner-build-v01.md, "The watch driver").

`Watch` is rule:hivemind-v05 with the planner riding beside it, as `experiments/hivemind_room.Probe` is v05 with a
log. Every decision is the parent's: `_start`, `_begin_tick` and `decide` call the parent first and hand its result
back untouched. What the planner would do is worked out afterwards and written to `planner.jsonl` in the episode's
folder (schema `hivemind_planner_v01`, the build spec's table; `experiments/hivemind_planner_view.py` reads it).
A row's trace must equal the trace rule:hivemind-v05 gives for it.

**What it reads, and nothing else:** the simulator's state as the environment already holds it (`env.states`,
`env.agents`, `env.time`), the lane map (`env.graph.path`: the network file, read once with sumolib;
`env.graph.speed_limits`; `env.graph.identity`, a pure function of the map), the environment's own flow context of
each car (`env.flow_contexts`, made before the decision), the driver's lane distances (`self._distances`, a cache
of a pure function of the state, filled with the value the driver itself would put there), the car's own record of
the decision just made, and `routes.rou.xml` in the episode's folder (each car's SUMO type). It makes no TraCI
call, draws no random number, and writes nothing but its own attributes (`_watch_...`) and its one file.

**What it writes:**
- `head`, once;
- `frame`, every decision (0.1 s): every car on the road;
- `predict` and `plan`, at the first decision and every 0.5 s after it (`EVERY`, the probe's rule), and only on
  those decisions at which at least one car of ours has to merge: a yield line ahead with the environment's entry
  active (v05's record has a junction plan), or a lane change it must make that has not started. `predict` is
  written once for the decision, before the first plan. A plan's `v05` is what v05's own record says at that
  decision: at a yield line its junction plan (`go_s` and `arrive_s` are to its STOP LINE; the planner's
  `chosen.line_s` is the time to compare them with, `chosen.cross_s` is to the merge point). At a lane end v05 has
  no such plan: `committed` there says whether v05 asks for the change at this decision, beside `lane_request`,
  `mask_allows` (the environment's lane mask, from the record) and `safe` (v3's own test);
- `msg`, for every message a car hands to the driver's channel: the wrapper round `Channel.send` calls it with the
  same arguments first, then notes sender, receivers and kind;
- `error`, if the planner's own work fails. The planner never stops a drive: a failure is caught, written as a
  line (the first `MAX_ERRORS` of an episode) and counted in `planner_errors`, and the car drives on as v05. The
  view skips such lines; whoever reads a run should look for them.

**What the planner sees** (the plan's decision 2): every car of ours, and a human driver's car within 120 m of
any car of ours, measured in a straight line between front bumpers (`x`, `y`). Every other car is not predicted
and cannot bound a gap; `frame` still holds all of them.

**How the cars are predicted.** As the phase 0 check's watch model (`idm_left`): each car on its route in the lane
it is on, SUMO's cars with the lanes to their left. One thing is this module's choice: a car of ours waits at a
yield line ahead of it in all three runs. Watch mode has no plan for our cars, a car of ours crosses a yield line
only by its own gap choice, and SUMO's cars do not react to a car on the minor approach before it crosses its
stop line (traffic/v15_rule_expert.py:31-33). Without it the nominal and eager runs drive our ramp car straight
into the stream, and the stream is predicted braking for a merge that is not planned.

Usage: the id is registered in experiments/hivemind_pool.py by the main session (`rule:hivemind-v07-watch`,
settings `dict(_V05)`, `Watch` as the class, as the probe has it).
"""
from __future__ import annotations

import copy
import json
import math
import time
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import hivemind_driver as H          # noqa: E402
from traffic import hivemind_planner as PL        # noqa: E402
from traffic import hivemind_predict as P         # noqa: E402

SCHEMA = PL.SCHEMA
PARENT, DRIVER = 'rule:hivemind-v05', 'rule:hivemind-v07-watch'
LOG = 'planner.jsonl'
EVERY = 5                             # decisions between two plans (0.5 s): experiments/hivemind_room.py:89
SEEN_M = PL.SETTINGS['seen_m']
SUMO_CAR_WIDTH_M = 1.8                # SUMO's default width of a passenger car, taken when routes.rou.xml sets none
#                                       (the saved runs' types set none; experiments/hivemind_planner_view.py:55)
MAX_ERRORS = 20
WHEN = ('predict and plan at the first decision and every `every` decisions after it, only when at least one car of '
        'ours has to merge then: a yield entry that is active, or a lane change it must make that has not started')
SEEN = ('a human car is seen within seen_m of any car of ours, in a straight line between front bumpers; our cars '
        'are all predicted, each waiting at a yield line ahead of it in all three runs')
_NETS = {}                            # {network file: traffic.hivemind_predict.Lanes}: a lane table is read once


def lanes_of(net_file):
    """The forward model's lane table of a network file, read once in this process."""
    key = str(net_file)
    if key not in _NETS:
        _NETS[key] = P.paths_from_net(net_file)
    return _NETS[key]


def sumo_types(routes_file):
    """({car: (accel, decel, tau, min gap)}, car width or None) of an episode's routes.rou.xml: SUMO's own numbers
    for each car's type, in the order expert v3 takes them (traffic/v15_rule_expert.py:390-395). Both empty if the
    file is not there."""
    try:
        root = ET.parse(routes_file).getroot()
    except (OSError, ET.ParseError):
        return {}, None
    kinds, width = {}, None
    for kind in root.findall('vType'):
        try:
            kinds[kind.get('id')] = tuple(float(kind.get(key)) for key in ('accel', 'decel', 'tau', 'minGap'))
        except (TypeError, ValueError):
            pass
        if kind.get('width') is not None:
            width = float(kind.get('width'))
    return {car.get('id'): kinds[car.get('type')] for car in root.findall('vehicle') if car.get('type') in kinds}, width


def clean(value):
    """A record's value as JSON takes it: numbers that are not finite become None."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {key: clean(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(item) for item in value]
    return value


class Watch(H.RuleExpert):
    """rule:hivemind-v05 with the planner's record. See the module text."""

    planner_errors = 0

    def _start(self):
        super()._start()
        self._watch_now, self._watch_head, self._watch_scene, self._watch_net = False, False, None, None
        self._watch_types, self._watch_notes, self._watch_said, self.planner_errors = {}, [], set(), 0
        send = self.channel.send

        def watched(step, sender, message, to):
            result = send(step, sender, message, to)
            self._watch_note(sender, message, to)
            return result
        self.channel.send = watched

    def _begin_tick(self, env):
        fresh = self._tick_time is None or abs(self._tick_time - env.time) >= 1e-9
        super()._begin_tick(env)
        if fresh:
            self._watch_now, self._watch_scene = (self._tick - 1) % EVERY == 0, None
            first = None if self._watch_head else self._watch_first
            for what, make in (('head', first), ('frame', self._watch_frame)):
                try:
                    if make is not None:
                        line = make(env)
                        if what == 'frame' and self.planner_errors:     # the running total, past the error lines' cap
                            line['errors'] = self.planner_errors
                        self._watch_write(env, [line])
                except Exception as error:              # the planner never stops a drive
                    self._watch_fail(env, what, error)

    def decide(self, env, agent, ceiling):
        request, lane, record = super().decide(env, agent, ceiling)
        notes, self._watch_notes = self._watch_notes, []
        try:
            self._watch_write(env, notes)
            if self._watch_now and self._watch_net is not None:
                self._watch_write(env, self._watch_plan(env, agent, ceiling, record))
        except Exception as error:                      # the planner never stops a drive
            self._watch_fail(env, f'plan {agent}', error)
        return request, lane, record

    # ----------------------------------------------------------------------- the record

    @staticmethod
    def _watch_write(env, lines):
        if lines and getattr(env, 'directory', None) is not None:
            with open(Path(env.directory) / LOG, 'a', encoding='utf-8') as handle:
                for line in lines:
                    handle.write(json.dumps(clean(line), separators=(',', ':'), allow_nan=False) + '\n')

    def _watch_fail(self, env, where, error):
        self.planner_errors += 1
        if self.planner_errors <= MAX_ERRORS:
            try:
                self._watch_write(env, [dict(kind='error', t=round(env.time, 3), where=where, count=self.planner_errors,
                                             error=f'{type(error).__name__}: {error}')])
            except Exception:                           # not even the note could be written: the count stands
                pass

    def _watch_note(self, sender, message, to):
        """One message handed to the channel, for the record. `to` is read only if it can be read twice."""
        try:
            if not isinstance(to, (list, tuple, set, frozenset)):
                return
            receivers = sorted(car for car in set(to) if car != sender)      # the copies the channel makes
            if not receivers:
                return
            what, call = message.get('kind'), message.get('call')
            key = (sender, what, call, tuple(receivers))
            first = key not in self._watch_said
            self._watch_said.add(key)
            self._watch_notes.append(dict(kind='msg', t=None if self._tick_time is None else round(self._tick_time, 3),
                                          **{'from': sender}, to=receivers[0] if len(receivers) == 1 else receivers,
                                          what=what, call=call, first=first))
        except Exception:                               # a note that cannot be made is counted, never raised
            self.planner_errors += 1

    def _watch_first(self, env):
        """The `head` line, and what an episode is read with: its lane table and its cars' SUMO types."""
        self._watch_head = True
        table = lanes_of(env.graph.path)
        directory = getattr(env, 'directory', None)
        self._watch_types, width = ({}, None) if directory is None else sumo_types(Path(directory) / 'routes.rou.xml')
        limits = getattr(env.graph, 'speed_limits', None)
        differ = None if limits is None else sum(
            abs(limits[lane] - min(P.COMMON['max_speed'], limit)) > 1e-6
            for lane, limit in table.limit.items() if lane in limits)
        if differ:
            # An episode speed limit is in force (environments/highway_merge_v15_env.py:497-517 writes it to SUMO and
            # reads it back into the map): the cars are predicted and planned under the limits they drive under. Code
            # check 1 found 51 such lanes on the I-110 row. The table read from the file is shared; this is a copy.
            table = copy.copy(table)
            table.limit = {lane: limits.get(lane, limit) for lane, limit in table.limit.items()}
        self._watch_net = table
        return dict(kind='head', schema=SCHEMA, driver=self.name, parent=PARENT, every=EVERY,
                    horizon_s=PL.SETTINGS['horizon_s'], step_s=PL.SETTINGS['step_s'], seen_m=SEEN_M, settings=P.BAND,
                    car_width_m=SUMO_CAR_WIDTH_M if width is None else width,
                    car_width_from='routes.rou.xml' if width is not None else
                    'SUMO\'s default for a passenger car: routes.rou.xml sets none',
                    when=WHEN, seen=SEEN, mode='watch', planner=PL.SETTINGS, shapes=list(PL.SHAPES),
                    checks=PL.CHECKS, not_checked=PL.NOT_CHECKED,
                    cost='seconds: own time to merge + own lost progress (metres short of the road target speed over the horizon, / that speed) + what every other predicted car loses inside the horizon '
                         '(a second run, for five passing candidates: those above the speed floor first) + weight_comfort x seconds at the '
                         'comfort limit; a plan under floor_share x the road target (or the present speed if lower) is chosen only if no costed plan stays above it',
                    network=Path(env.graph.path).name, sumo_types=len(self._watch_types),
                    # lanes whose limit in the environment's map is not the network file's (an episode speed limit)
                    lane_limits_differ=differ,
                    lane_limits=None if differ is None else "the environment's" if differ else "the network file's")

    @staticmethod
    def _watch_frame(env):
        ours = set(env.agents)
        return dict(kind='frame', t=round(env.time, 3), cars={
            vid: [int(vid in ours), s['lane_id'], round(s['lane_position'], 2), round(s['speed'], 3),
                  round(s.get('length', P.LENGTH), 2), round(s['x'], 2), round(s['y'], 2),
                  None if s.get('angle') is None else round(s['angle'], 2)]
            for vid, s in env.states.items()})

    def _watch_predict(self, env):
        """The scene of this decision (`traffic.hivemind_planner.predict`) and its `predict` line."""
        net = self._watch_net
        ours = sorted(a for a in env.agents if a in env.states)
        places = [(env.states[a]['x'], env.states[a]['y']) for a in ours]
        seen = sorted(vid for vid, s in env.states.items() if vid not in ours and
                      any(math.hypot(s['x'] - x, s['y'] - y) <= SEEN_M for x, y in places))
        cars, left_out = [], []
        for vid in ours + seen:
            s = env.states[vid]
            try:
                if not s.get('route'):
                    raise ValueError('no route')        # nothing to predict it along (the probe skips these too)
                cars.append(PL.scene_car(net, vid, vid in ours, s['lane_id'], s['lane_position'], s['speed'],
                                         s['route'], s.get('length', P.LENGTH)))
            except ValueError:                          # a lane or a road the network file does not have
                left_out.append(vid)
        began = time.perf_counter()
        scene = PL.predict(cars)
        line = dict(kind='predict', t=round(env.time, 3), ms=round(1e3 * (time.perf_counter() - began), 2), seen=[c['id'] for c in cars if not c['ours']],
                    ours=[c['id'] for c in cars if c['ours']], left_out=left_out,
                    paths={c['id']: [[lane, round(start, 2), round(length, 2)] for lane, start, length, _ in c['path']]
                           for c in cars},
                    band={vid: {side: [round(m, 2) for m in values] for side, values in rows.items()}
                          for vid, rows in scene['band'].items()})
        return scene, line

    def _watch_plan(self, env, agent, ceiling, record):
        """The `plan` line of one car's decision, if it has to merge. The decision's `predict` line is written
        here, before the first plan of the decision."""
        junction, mandatory = record.get('junction'), record.get('mandatory')
        flow = (getattr(env, 'flow_contexts', None) or {}).get(agent) or {}
        if junction is not None:                        # v05 plans at an active yield entry (as the probe reads it)
            kind, lane = 'yield', (flow.get('entry') or {}).get('target_lane')
            if not lane or self._distances(env, agent).get(lane) is None:
                return []
        elif mandatory and not record.get('maneuver'):
            kind = 'lane_end'
            lane = ((flow.get('corridors') or {}).get('left' if mandatory > 0 else 'right') or {}).get('lane_id')
            if not lane or lane not in self._watch_net.length:
                return []
        else:
            return []
        if self._watch_scene is None:
            self._watch_scene, line = self._watch_predict(env)
            self._watch_write(env, [line])
        scene, state = self._watch_scene, env.states[agent]
        car = scene['cars'].get(agent)
        if car is None:
            return []
        length, allowed = state.get('length', P.LENGTH), state.get('allowed_speed')

        def listed(path):
            return [[name, round(start, 2), round(long, 2)] for name, start, long, _ in path]
        if kind == 'yield':
            if lane not in PL._starts(car['path']):
                raise ValueError(f'{agent}: its lanes ahead do not hold {lane}, the lane v05 says it enters')
            stop = (flow.get('entry') or {}).get('distance_to_start_m')
            task = PL.yield_task(agent, length, car['path'], lane, junction['stop_line'] if stop is None else stop,
                                 record.get('curve'), allowed, self._watch_graded(env, lane), self._watch_types)
            path, v05 = listed(car['path']), {key: junction.get(key) for key in (
                'committed', 'go_s', 'arrive_s', 'entry_m_s', 'waited_for', 'rear', 'hold_m_s')}
        else:
            net = self._watch_net
            beside = P.path_info(net, lane, state['lane_position'] / net.length[state['lane_id']] * net.length[lane],
                                 state['route'], P.reach_m(PL.SETTINGS['horizon_s']))     # the map's own scaling
            task = PL.lane_end_task(agent, length, car['path'], beside['path'], lane, beside['end'] == 'dead_end',
                                    record.get('curve'), allowed)
            path = listed(car['path']) + listed(beside['path'])
            mask = record.get('mask')
            # `committed` here: v05 asks for the change at this decision. The times and the cars are a yield line's
            v05 = dict(committed=record.get('lane') == mandatory, go_s=None, arrive_s=None, entry_m_s=None,
                       waited_for=None, lane_request=record.get('lane'),
                       mask_allows=None if not mask else bool(mask[mandatory + 1]),
                       safe=(record.get('safety') or {}).get('safe'))
        lim = PL.limits(state['speed'], state.get('acceleration', 0.), ceiling, task['cap'])
        began = time.perf_counter()
        found = PL.plan(task, scene, lim)
        spent = round(1e3 * (time.perf_counter() - began), 2)
        return [dict(kind='plan', t=round(env.time, 3), ms=spent, agent=agent, task=kind, target_lane=lane,
                     to_point_m=round(task['to_point_m'], 2),
                     stop_line_m=round(task['stop_line_m'], 2) if kind == 'yield' else None, path=path,
                     candidates=found['candidates'], feasible=found['feasible'], costed=found['costed'],
                     chosen=found['chosen'], refused=found['refused'], by_gap=found['by_gap'], v05=v05,
                     limits=dict(accel_m_s2=round(lim['accel'], 3), cap_m_s=round(lim['cap'], 3),
                                 ceiling_m_s2=round(lim['ceiling'], 3), graded=task.get('graded')))]

    @staticmethod
    def _watch_graded(env, lane):
        """Whether entering `lane` is the merge the gate grades: the environment marks a merge when the car is on a
        through lane (environments/highway_environment_v05.py:626). None if the map cannot say."""
        try:
            return env.graph.identity(lane).get('kind') == 'through'
        except Exception:
            return None
