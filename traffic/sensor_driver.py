"""The hive-mind driver on what each car senses: rule:hivemind-v05 with its view of the cars around it replaced by
its own tracks.

The user, December 3, 2026: "Yes, build driver" (after the sensor model and the tracker with memory).

Today's driver reads the simulator: every car's true lane, position and speed, through the environment object it
is handed (about 30 places, mapped December 3, 2026). Here each of our cars is handed a copy of that environment
whose list of cars is what the car knows:

- **Itself:** its true state (its own odometry and place on the map).
- **Our other cars:** their true state, as they would report it by message. The cooperative layer already works
  this way; it addresses cars by name.
- **Every other car:** only what the car's own tracker holds (traffic/sensor_tracker.py over traffic/sensor_model.py
  with the fitted detection curve). A track is a point with a speed. It is placed on the nearest lane of the map to
  get a lane and a position along it; its length is assumed (`car_length_m`), its acceleration is taken as 0, and
  its route is the commonest known route through that lane.

Everything the driver works out from the cars around it then comes from that list: the car ahead and behind in its
own and the neighbouring lanes, the merge context, the cars it projects onto its path, the lane-change check it
asks the environment for, and the acceleration limit it is given.

What still comes from the simulator's truth, and why:

- **The environment's guard.** The pinned environment enforces its following limit and refuses unsafe lane changes
  from the true state whatever the driver asks. So this measures the driver's decisions on sensed data, not safety
  on sensors alone. `sensing.json` in the episode's directory counts how often the two disagree.
- **The environment's merge speed target** (`_v14_cache`), which it works out from the true merge gaps and the
  driver reads as its target speed. Recomputing it needs the environment's own per-car memory; not done here.
- **Other background cars' driving parameters** (how hard they brake, their time gap): a sensor cannot read them,
  so the usual SUMO values are assumed (`idm`).
- **Plans our cars share** through the one driver object, as today.

`sensing = 'truth'` hands the same machinery every car's true state. It must then drive exactly as
rule:hivemind-v05 does; that is the check that the machinery itself changes nothing.

Everything here is SUMO; no physics. Merge rows only: a task that names a scripted car by its id (passing,
following) is not covered.
"""
from __future__ import annotations

import copy
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np

from traffic import hivemind_driver as H
from traffic import sensor_model as S
from traffic import sensor_tracker as T
from traffic.highway_flow_context import flow_context
from traffic.v15_rule_expert import AGENTS

ROOT = Path(__file__).resolve().parents[1]

SETTINGS = dict(
    fit='documentation/evidence/sensor-model-v01/detection-fit-v02.json',
    car_length_m=5.,         # a tracked car's length (SUMO's passenger car); a sensor point does not give it
    car_width_m=1.8,         # every car's width in the sensor model
    own_car_m=1.5,           # a track this close to one of our cars' outlines is that car, known by message
    off_road_m=3.,           # a track further than this from every lane is dropped
    alongside_m=1.,          # a tracked point within this of the sensing car's middle, along the lane, is beside it
    idm=(2.6, 4.5, 1., 2.5), # a tracked car's accel, decel, time gap and standstill gap: SUMO's defaults
    warm_s=1.,               # sensing before an episode's first decision: the cars are moved back along their
                             #   headings at their speeds and scanned from there, so a car does not start with an
                             #   empty memory. Without it the first check's ramp car committed to a merge at 0.1 s,
                             #   before its tracker could confirm the car it should have waited for.
)
# what the environment's lane-change check writes while it works; each view gets its own copy
ISOLATED = ('_merge_gate', '_merge_gate_counted', 'v11_metrics', 'v04_mask_audit')


class LaneMap:
    """The map's lane centre lines, to place a point on a lane."""

    def __init__(self, env):
        graph = env.graph
        self.ids = sorted(graph.lanes)
        lane, ax, ay, ux, uy, seg, start, scale = ([] for _ in range(8))
        self.width, self.speed, self.length, self.internal = [], [], [], []
        for k, lid in enumerate(self.ids):
            shape = np.array(env.conn.lane.getShape(lid), float)[:, :2]
            step = np.diff(shape, axis=0)
            size = np.hypot(step[:, 0], step[:, 1])
            keep = size > 1e-6
            total = float(size[keep].sum())
            factor = graph.lanes[lid]['length'] / total if total > 0 else 1.   # SUMO's lane length, not the drawing's
            along = np.r_[0., np.cumsum(size[keep])][:-1]
            lane += [k] * int(keep.sum())
            ax += list(shape[:-1][keep, 0])
            ay += list(shape[:-1][keep, 1])
            ux += list(step[keep, 0] / size[keep])
            uy += list(step[keep, 1] / size[keep])
            seg += list(size[keep])
            start += list(along * factor)
            scale += [factor] * int(keep.sum())
            self.width.append(float(env.conn.lane.getWidth(lid)))
            self.speed.append(float(env.conn.lane.getMaxSpeed(lid)))
            self.length.append(float(graph.lanes[lid]['length']))
            self.internal.append(bool(graph.lanes[lid]['internal']))
        self.lane, self.ax, self.ay, self.ux, self.uy, self.seg, self.start, self.scale = (
            np.array(a) for a in (lane, ax, ay, ux, uy, seg, start, scale))

    def match(self, px, py):
        """For each point: the nearest lane (index into `ids`), the position along it, the offset to its left, the
        distance to its centre line, and the lane's direction there."""
        px, py = np.asarray(px, float), np.asarray(py, float)
        if not len(px):
            return (np.zeros(0, int),) + (np.zeros(0),) * 5
        dx, dy = px[:, None] - self.ax[None], py[:, None] - self.ay[None]
        along = np.clip(dx * self.ux + dy * self.uy, 0., self.seg)
        distance = np.hypot(dx - along * self.ux, dy - along * self.uy)
        j = distance.argmin(1)
        i = np.arange(len(px))
        return (self.lane[j], self.start[j] + along[i, j] * self.scale[j],
                self.ux[j] * dy[i, j] - self.uy[j] * dx[i, j], distance[i, j], self.ux[j], self.uy[j])


def outline_distance(px, py, cx, cy, yaw, length, width):
    """Distance from points to cars' outlines (0 inside): points down the rows, cars across the columns."""
    dx, dy = px[:, None] - cx[None], py[:, None] - cy[None]
    c, s = np.cos(yaw)[None], np.sin(yaw)[None]
    along, across = dx * c + dy * s, -dx * s + dy * c
    return np.hypot(np.maximum(np.abs(along) - length[None] / 2., 0.), np.maximum(np.abs(across) - width[None] / 2., 0.))


def track_states(lanes, graph, route_of, ego, name, tracks, settings=SETTINGS):
    """One sensing car's tracks as the car states the driver reads. `ego`: (x, y) of the sensing car's middle.
    `tracks`: dict of arrays (id, x, y, vx, vy, coasted_s, hits). Returns {id: state} and how many were off the
    road."""
    s = settings
    lane, along, left, off, ux, uy = lanes.match(tracks['x'], tracks['y'])
    out, dropped = {}, 0
    for k in range(len(lane)):
        if off[k] > s['off_road_m']:
            dropped += 1
            continue
        lid = lanes.ids[lane[k]]
        # the tracked point is the near face of the car: its rear when it is ahead, its front when it is behind
        ahead = (tracks['x'][k] - ego[0]) * ux[k] + (tracks['y'][k] - ego[1]) * uy[k]
        add = s['car_length_m'] if ahead > s['alongside_m'] else 0. if ahead < -s['alongside_m'] \
            else s['car_length_m'] / 2.
        position = float(min(max(along[k] + add, 0.), lanes.length[lane[k]] - 1e-3))
        key = f'trk:{name}:{int(tracks["id"][k])}'
        out[key] = dict(
            id=key, x=float(tracks['x'][k] + add * ux[k]), y=float(tracks['y'][k] + add * uy[k]), lane_id=lid,
            lane_position=position, route=route_of(lid),
            speed=float(max(0., tracks['vx'][k] * ux[k] + tracks['vy'][k] * uy[k])), acceleration=0., distance=0.,
            allowed_speed=lanes.speed[lane[k]], length=s['car_length_m'], lateral_position=0., lateral_speed=0.,
            angle=float((90. - math.degrees(math.atan2(uy[k], ux[k]))) % 360.), lane_width=lanes.width[lane[k]],
            lane_identity=graph.identity(lid),
            sensed=dict(coasted_s=round(float(tracks['coasted_s'][k]), 2), hits=int(tracks['hits'][k]),
                        offset_m=round(float(left[k]), 2)))
    return out, dropped


class Sensed(H.RuleExpert):
    """rule:hivemind-v05 deciding from each car's own tracks. See the module text."""

    sensing = 'sensors'

    def __init__(self, env_source, **kwargs):
        super().__init__(env_source, **kwargs)
        self._sense_key = self._sense_time = None
        self._known, self._views = {}, {}
        self._fit = S.Detection.load(ROOT / SETTINGS['fit']) if self.sensing == 'sensors' else None

    # --- what each car knows -------------------------------------------------------------------------------------
    def _route_of(self, env, lane_id, fallback):
        key = (lane_id, len(self._routes))
        if key not in self._route_cache:
            graph = env.graph
            lane = graph.lanes[lane_id]
            if lane['internal'] and lane_id in graph.bindings:
                a, b = (graph.lanes[x]['edge'] for x in graph.bindings[lane_id])
                fits = [r for r in self._routes if (a, b) in set(zip(r, r[1:]))]
            else:
                fits = [r for r in self._routes if lane['edge'] in r]
            self._route_cache[key] = max(fits, key=lambda r: (self._routes[r], r)) if fits else None
        return self._route_cache[key] or fallback

    def _sense(self, env):
        key = str(getattr(env, 'directory', id(env)))
        if key != self._sense_key:
            self._sense_key, self._sense_time = key, None
            self._tracker, self._lanes = T.FleetTracker(), None
            self._routes, self._route_cache, self._number = Counter(), {}, {}
            self._stats = Counter()
            self._warm = True
        if self._sense_time is not None and abs(self._sense_time - env.time) < 1e-9:
            return
        self._sense_time, self._views = env.time, {}
        ours = [a for a in AGENTS if a in env.agents and env.states.get(a)]
        if self.sensing == 'truth':
            self._known = {a: env.states for a in ours}
            return
        if self._lanes is None:
            self._lanes = LaneMap(env)
        s = SETTINGS
        names = list(env.states)
        state = [env.states[n] for n in names]
        for st in state:                                   # the routes cars take here: map knowledge
            self._routes[tuple(st['route'])] += 1
        length = np.array([st['length'] for st in state], float)
        x, y, yaw = S.from_sumo([st['x'] for st in state], [st['y'] for st in state],
                                [st['angle'] for st in state], length)
        speed = np.array([st['speed'] for st in state], float)
        width = np.full(len(names), s['car_width_m'])
        index = {n: i for i, n in enumerate(names)}
        egos = np.array([index[a] for a in ours], int)
        step = int(round(env.time * 10))
        stable = np.array([self._number.setdefault(n, len(self._number)) for n in names], np.int64)
        seed = int(self.hive.get('seed', 0) or 0)
        slot = np.full(len(names), -1)
        slot[egos] = np.arange(len(egos))
        vx, vy = speed * np.cos(yaw), speed * np.sin(yaw)

        def look(back_steps):
            back = back_steps * .1
            bx, by = x - vx * back, y - vy * back
            sweep = S.scan(bx, by, np.zeros(len(names)), yaw, length, width, egos=egos)
            seen = S.detect(sweep, self._fit, seed=seed, step=step - back_steps, ids=stable)
            px, py = T.points(seen, bx, by)
            return self._tracker.update(env.time - back, [int(a.split('_')[1]) for a in ours], vx[egos], vy[egos],
                                        slot[seen['ego']], px, py)
        if self._warm:
            self._warm = False
            for k in range(int(round(s['warm_s'] * 10)), 0, -1):
                look(k)
        tracks = look(0)
        ours_set = set(ours)
        mine = np.array([n in env.agents for n in names], bool)
        known = {}
        for k, agent in enumerate(ours):
            m = tracks['confirmed'] & (tracks['ego_index'] == k)
            tr = {key: tracks[key][m] for key in ('id', 'x', 'y', 'vx', 'vy', 'coasted_s', 'hits')}
            # a track on one of our other cars is that car, which reports itself
            others = mine.copy()
            others[index[agent]] = False
            if len(tr['x']) and others.any():
                near = outline_distance(tr['x'], tr['y'], x[others], y[others], yaw[others], length[others],
                                        width[others]).min(1) <= s['own_car_m']
                self._stats['tracks_on_our_cars'] += int(near.sum())
                tr = {key: v[~near] for key, v in tr.items()}
            me = env.states[agent]
            sensed, off = track_states(self._lanes, env.graph, lambda lid: self._route_of(env, lid, me['route']),
                                       (x[index[agent]], y[index[agent]]), agent, tr)
            states = {n: env.states[n] for n in names if n in env.agents}
            states.update(sensed)
            known[agent] = states
            # how much of the true traffic near this car it knows (scoring only)
            near_bg = ~mine & (np.hypot(x - x[index[agent]], y - y[index[agent]]) <= S.SETTINGS['range_m'])
            self._stats['background_near'] += int(near_bg.sum())
            if near_bg.any() and sensed:
                tx = np.array([v['x'] for v in sensed.values()])
                ty = np.array([v['y'] for v in sensed.values()])
                d = outline_distance(tx, ty, x[near_bg], y[near_bg], yaw[near_bg], length[near_bg], width[near_bg])
                self._stats['background_known'] += int((d.min(0) <= 2.5).sum())
                self._stats['tracks_on_no_car'] += int((d.min(1) > 2.5).sum())
            elif sensed:
                self._stats['tracks_on_no_car'] += len(sensed)
            self._stats['tracks'] += len(sensed)
            self._stats['tracks_on_memory'] += sum(v['sensed']['coasted_s'] > 0 for v in sensed.values())
            self._stats['tracks_off_road'] += off
            self._stats['car_steps'] += 1
        self._known = known

    @staticmethod
    def _copy(env):
        """A copy of the environment object that shares everything but what its lane-change check writes."""
        view = copy.copy(env)
        for name in ISOLATED:
            if hasattr(env, name):
                setattr(view, name, copy.deepcopy(getattr(env, name)))
        return view

    def _view(self, env, agent):
        """The environment as this car knows it. 'truth' goes through the same copy, so the copy is checked too."""
        if agent not in self._views:
            view = self._copy(env)
            view.states = self._known[agent]
            flows = dict(getattr(env, 'flow_contexts', None) or {})
            flows[agent] = flow_context(env.graph, view.states[agent], view.states)
            view.flow_contexts = flows
            self._views[agent] = view
        return self._views[agent]

    def _limit(self, env, view, agent, ceiling):
        """The acceleration limit the driver is given, with the environment's following bound taken from the sensed
        car ahead in place of the true one. The environment's limit has other parts too (the first check found the
        plain formula above it in 42% of steps), so only the following bound is exchanged: when the true car ahead
        is what limits the car, the sensed car ahead limits it instead; otherwise the limit stands unless the
        sensed car ahead is tighter."""
        from environments.highway_stage1_env import acceleration_constraints
        clip = lambda v: max(-4.5, min(4.5, v))
        state = env.states[agent]
        true = self._copy(env)
        distance = env.merge_distance(state)
        bounds, _ = acceleration_constraints(state, true._context(agent)['neighbors']['own']['front'], distance)
        sensed_bounds, _ = acceleration_constraints(state, view._context(agent)['neighbors']['own']['front'], distance)
        follow, sensed = bounds['following'], sensed_bounds['following']
        self._stats['limit_checked'] += 1
        if follow is not None and clip(follow) < ceiling - 1e-6:
            self._stats['limit_follow_formula_below_env'] += 1      # the formula is not the environment's rule here
        binding = follow is not None and abs(clip(follow) - ceiling) <= 1e-6
        if binding:
            rest = min(2., *(v for k, v in bounds.items() if k != 'following' and v is not None))
            value = clip(rest if sensed is None else min(rest, sensed))
        else:
            value = ceiling if sensed is None else min(ceiling, clip(sensed))
        self._stats['limit_above_true'] += int(value > ceiling + 1e-6)
        self._stats['limit_below_true'] += int(value < ceiling - 1e-6)
        return value

    # --- the driver's hooks ---------------------------------------------------------------------------------------
    def _idm(self, env, vehicle):
        if isinstance(vehicle, str) and vehicle.startswith('trk:'):
            return SETTINGS['idm']
        return super()._idm(env, vehicle)

    def decide(self, env, agent, ceiling):
        view = self._view(env, agent)
        request, lane, record = super().decide(view, agent, self._limit(env, view, agent, ceiling))
        if self.sensing == 'sensors' and lane:
            # would the environment's own check, on the true cars, allow this lane change?
            true = self._copy(env)
            allowed = true._mask(agent, true._context(agent))[int(lane) + 1] > .5
            self._stats['lane_changes_asked'] += 1
            self._stats['lane_changes_true_check_refuses'] += int(not allowed)
        return request, lane, record

    def act(self, local, deterministic=True):
        env = self.env_source()
        if env is not None:
            self._sense(env)
        out = super().act(local, deterministic)
        if env is not None and getattr(env, 'directory', None) is not None:
            stats = dict(self._stats, sensing=self.sensing, time=round(float(env.time), 1))
            (Path(env.directory) / 'sensing.json').write_text(json.dumps(stats), encoding='utf-8')
        return out


class SensedTruth(Sensed):
    """The same machinery handed every car's true state: it must drive exactly as rule:hivemind-v05."""
    sensing = 'truth'
