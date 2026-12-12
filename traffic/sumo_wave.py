"""Wave smoothing on SUMO's own driver (December 11, 2026): the port of traffic/wave_smooth.py to the SUMO base.

The old layer (branch claude/project-thread-c5270p, traffic/wave_layer.py) was one more term in the rule driver's
minimum. Here every hivemind car is one of SUMO's IDM drivers (traffic/sumo_hive.py) and this layer only sends a
speed wish, `setSpeed`. SUMO takes the lower of its own driver's speed and the wish, so the wish can slow a car
gently and can never make it drive faster or closer than SUMO's driver would. The lane is never touched (early
lane planning owns lane choice). The arithmetic (`Smoother`, `meet_speed`, `pi_target`) is wave_smooth.py's,
unchanged.

What a car knows (mode 'horizon'): the hivemind cars share one table of road bins, `SharedBins`: (way, lane,
100 m bin) -> mean speed. A hivemind car reports its own speed and the speed of the car its sensor sees ahead, twice
a second. A car reads only the bins on its own route, in its own lane number, up to `reach_ahead_m` ahead, and no
row older than `max_age_s`. Regular cars report nothing: a bin with no hivemind car in or just behind it is unknown.
Simpler than the rule-driver version: there every car kept its own table and reports were relayed car to car on the
channel; here a report reaches every hivemind car in the same step (`loss` drops a share of reports, drawn as
traffic/hivemind_channel.draw does). Mode 'local' uses no table: the car's own speed history and its gap.

How the cap reaches SUMO (`via`).
- 'max' (default): the cap is the car's top speed (`setMaxSpeed`), so it is the desired speed of SUMO's own IDM
  driver. The top speed slides between the car's own and the cap (`top_step`): a jump in it is a jump in IDM's
  acceleration, and the first version, which set and restored it at once, had 6 to 8 times the jerk of no layer,
  nearly all of it in the steps where a cap started or ended. The driver eases to it by its own rule, its safe speed and its lane-change model stay whole, and the
  cooperation layer's `setSpeed` wishes are a separate command (SUMO takes the lower). SUMO then reports the cap as
  the car's allowed speed, so the layer hands the goal log the car's own allowed speed (`WavePlanner.target`).
- 'speed': a speed wish, `setSpeed(max(cap, speed - ease x 0.1 s))`. The first smoke (1,000 cars, 80%, seed 1,
  2 minutes) missed 52 splits with it against 2 with the layer off: under `setSpeed` SUMO takes the lower of the
  wish and its safe speed and leaves out the speed advice of its lane-change model (slowing to reach a gap before
  the lane ends). So with 'speed' a car that still has a lane change to make for its route gets no wish.

With cooperation (`HiveWave`): a car in an intent-cooperation job (asker or helper) is not capped unless its zone is
within `near_m`; then it gets the lower of the two wishes. One place sends every wish, so the two layers cannot
overwrite each other's `setSpeed`.

Not ported: "a follower in a hivemind line does not smooth" (there are no lines on the SUMO base until chain
formation is ported; a capped follower is harmless, its cap is at or above the speed SUMO's driver holds it to).

`Meter` counts what the acceptance bar asks for, for hivemind and regular cars separately, after the warm-up: hard
braking (car-steps under -3 m/s^2), jerk (car-steps over 10 m/s^3 either way), mean speed, and fuel from SUMO's
emission model for every car (one model for all cars), per km. It writes wave_metrics.json beside run.json.

Layers for experiments/goal_legs_run.py --driver sumo --behaviour traffic.sumo_wave:<Class>:
  Off        nothing but the meter (drives as `none`)
  Null       the noise check (intent_coop.NullNudge) with the meter
  Wave       smoothing only, shared bins
  WaveLocal  smoothing only, no messages
  Hive       sumo_hive.SumoHive with the meter (cooperation on, smoothing off)
  HiveWave   cooperation and smoothing
The environment variable SUMO_WAVE_SETTINGS (JSON) overrides smoothing settings, for sweeps.
"""
from __future__ import annotations

import json
import math
import os

from traffic import wave_smooth as WS
from traffic.hivemind_channel import draw
from traffic.intent_coop import DT, NullNudge
from traffic.sumo_hive import SumoHive

SCHEMA = 'sumo_wave_v01'
HARD_BRAKE_M_S2 = -3.
JERK_M_S3 = 10.
PETROL_G_PER_L = 745.          # litres are g / 745; SUMO's default emission class is a petrol car

SETTINGS = dict(
    report_s=.5,             # a car reports, and looks up its zone again, this often (cars take turns over the steps)
    leader_m=150.,           # the sensed car ahead is reported when it is within this
    gap_m=300.,              # the gap to the car ahead is read up to this far
    ease_m_s2=1.,            # a wish is never more than this x DT under the car's speed
    loss=0.,                 # share of reports that never arrive
    min_speed=1.,            # no cap below this (m/s)
    zone_blend=.3,           # a car's zone speed is blended over its lookups: new = old + this x (seen - old)
    top_margin=1.,           # via 'max': the top speed sent is the cap + this (IDM settles under its desired speed)
    top_far_per_s=2.,        # via 'max': the top speed moves at rate + this x (how far it is above speed + 1 m/s)
    fixed_reach_m=None,      # a slow stretch that is not a moving wave counts only within this (None: any distance)
    fixed_inside=True,       # ...and whether a car already inside one is capped to its mean speed
    skip_changing=False,     # no cap for a car whose lane does not lead on along its route (always so via 'speed')
    via='max',               # how a cap reaches SUMO: 'max' (setMaxSpeed) or 'speed' (setSpeed); see the module text
)


def edge_of(lane_id):
    return lane_id.rsplit('_', 1)[0] if lane_id and not lane_id.startswith(':') else None


def wish_for(speed, cap, ease_m_s2=SETTINGS['ease_m_s2'], floor=0.):
    """The speed wish for a capped car: the cap, but never more than one step of gentle braking under its speed."""
    return max(cap, speed - ease_m_s2 * DT, floor)


def top_step(now, goal, speed, s=SETTINGS, rate=WS.SETTINGS['rate_m_s2']):
    """The car's next top speed on its way from `now` to `goal`. A top speed is the desired speed of SUMO's IDM
    driver, and IDM's acceleration depends on it most when it is close to the car's speed. So it moves slowly there
    (`rate`) and quickly when it is far above the speed, where IDM hardly feels it: a cap that starts or ends moves
    the top speed between the car's own and the cap without a jump in acceleration."""
    step = DT * (s.get('rate_m_s2', rate) + s['top_far_per_s'] * max(now - speed - 1., 0.))
    return min(max(goal, now - step), now + step)


class SharedBins(WS.Horizon):
    """The hivemind cars' shared road table. `zone_for` is Horizon.zone with a speed limit for each way (a ramp is
    not slow at a speed that is slow on the freeway) and the moving-wave history kept by the caller (one per car:
    the nearest slow run ahead of a car depends on where that car is)."""

    def zone_for(self, t, route, limit_of, history):
        b = self.s['bin_m']
        run, ended = [], False
        for edge, lane, start, end, ahead in route:
            limit = limit_of(edge)
            for i in range(int(start // b), int(math.ceil(end / b))):
                row = self.rows.get((edge, lane, i))
                if row is not None and t - row['t'] <= self.s['max_age_s'] \
                        and row['mean'] < self.s['slow_share'] * limit:
                    run.append((max(ahead + i * b - start, 0.), row['mean'], edge, lane, i * b))
                elif run:
                    ended = True
                    break
            if ended:
                break
        if not run:
            del history[:]
            return None
        head = (run[0][2], run[0][3])
        if history and history[-1][2] != head:
            del history[:]                      # another stretch of road: its edge is not comparable
        history.append((t, run[0][4], head))
        del history[:-3]
        moving = len(history) == 3 and history[-1][0] > history[0][0] and \
            (history[0][1] - history[-1][1]) / (history[-1][0] - history[0][0]) > self.s['moving_m_s']
        return dict(dist_m=run[0][0], speed=sum(r[1] for r in run) / len(run), moving=moving)


class Meter:
    """Hard braking, jerk, speed and fuel of every car, by group, after the warm-up. `tick(t, states)` every step."""

    def __init__(self, vehicle, hive, warmup_s, fuel=True):
        self.v, self.hive, self.warmup_s, self.fuel = vehicle, frozenset(hive), float(warmup_s), fuel
        self.prev = {}                                    # car -> (speed, accel or None, odometer)
        zero = lambda: dict(car_steps=0, hard_brake_steps=0, jerk_steps=0, speed_sum=0., metres=0., fuel_mg=0.,
                            hardest_brake_m_s2=0.)
        self.groups = dict(hive=zero(), regular=zero())

    def tick(self, t, states):
        counting = t >= self.warmup_s
        prev, new = self.prev, {}
        for car, st in states.items():
            v, odo = st['speed'], st.get('distance', 0.)
            old = prev.get(car)
            a = None
            if old is not None:
                a = (v - old[0]) / DT
                if counting:
                    g = self.groups['hive' if car in self.hive else 'regular']
                    g['car_steps'] += 1
                    g['speed_sum'] += v
                    g['metres'] += max(odo - old[2], 0.)
                    if a < HARD_BRAKE_M_S2:
                        g['hard_brake_steps'] += 1
                    if a < g['hardest_brake_m_s2']:
                        g['hardest_brake_m_s2'] = a
                    if old[1] is not None and abs(a - old[1]) / DT > JERK_M_S3:
                        g['jerk_steps'] += 1
                    if self.fuel:
                        try:
                            g['fuel_mg'] += self.v.getFuelConsumption(car) * DT
                        except Exception:
                            pass
            new[car] = (v, a, odo)
        self.prev = new

    def report(self):
        out = {}
        for name, g in self.groups.items():
            n, km = max(g['car_steps'], 1), g['metres'] / 1000.
            hours = g['car_steps'] * DT / 3600.
            litres = g['fuel_mg'] / 1000. / PETROL_G_PER_L
            out[name] = dict(
                car_steps=g['car_steps'], km=round(km, 2), mean_speed_m_s=round(g['speed_sum'] / n, 3),
                hard_brake_steps=g['hard_brake_steps'], jerk_steps=g['jerk_steps'],
                hard_brake_per_car_hour=round(g['hard_brake_steps'] / hours, 2) if hours else None,
                jerk_per_car_hour=round(g['jerk_steps'] / hours, 2) if hours else None,
                hardest_brake_m_s2=round(g['hardest_brake_m_s2'], 2),
                fuel_l=round(litres, 3), fuel_l_per_100km=round(100. * litres / km, 3) if km else None)
        return out


class WavePlanner:
    """The caps of the hivemind cars. `plan(t, step, states, busy)` returns {car: cap m/s} for the cars that are
    capped now. `busy` cars (in a cooperation job) are capped only for a zone within near_m."""

    def __init__(self, env, hive, seed, settings=None):
        settings = dict(settings or {})
        unknown = set(settings) - set(WS.SETTINGS) - set(SETTINGS)
        if unknown:
            raise ValueError(f'Unknown smoothing settings {sorted(unknown)}')
        self.s = {**WS.SETTINGS, **SETTINGS, **settings}
        if self.s['mode'] not in ('local', 'horizon'):
            raise ValueError("smoothing mode: 'local' or 'horizon'")
        self.ws = {k: v for k, v in self.s.items() if k in WS.SETTINGS}
        self.env, self.v, self.seed = env, env.conn.vehicle, seed
        self.cars = sorted(hive)
        self.turn = {car: i for i, car in enumerate(self.cars)}
        self.every = max(1, int(round(self.s['report_s'] / DT)))
        self.bins = SharedBins(self.ws)
        self.smoothers = {car: WS.Smoother(self.ws) for car in self.cars}
        self.seen = {}                     # car -> (gap m or None, zone or None, time of the lookup)
        self.history = {car: [] for car in self.cars}
        self.ways = {}                     # way -> (length m, lanes, speed limit m/s)
        self.lane_max = {}                 # lane -> speed limit m/s
        self.own = {}                      # car -> (its own top speed, its speed factor), read before any cap
        self.changing = set()              # cars whose lane does not lead on along their route ('speed' only)
        self.counts = dict(car_steps=0, capped=0, capped_zone=0, capped_pi=0, capped_release=0, busy_skip=0, changing_skip=0,
                           lifted=0, reports=0, reports_lost=0, zone_moving=0, zone_fixed=0, zone_fixed_ignored=0)

    # -- the road -------------------------------------------------------------------------------------------------
    def _way(self, edge):
        got = self.ways.get(edge)
        if got is None:
            lane = self.env.conn.lane
            got = self.ways[edge] = (float(lane.getLength(f'{edge}_0')), int(self.env.conn.edge.getLaneNumber(edge)),
                                     float(lane.getMaxSpeed(f'{edge}_0')))
        return got

    def _limit(self, edge):
        return self._way(edge)[2]

    def target(self, car, st):
        """The speed the car's own driver wants on its lane with no cap: SUMO's allowed speed, worked out here
        because a cap sent as a top speed changes what SUMO reports."""
        own = self.own.get(car)
        if own is None:
            own = self.own[car] = (float(self.v.getMaxSpeed(car)), float(self.v.getSpeedFactor(car)))
        lane = st['lane_id']
        limit = self.lane_max.get(lane)
        if limit is None:
            limit = self.lane_max[lane] = float(self.env.conn.lane.getMaxSpeed(lane))
        return min(own[0], limit * own[1])

    def _route(self, car, edge, lane, pos):
        """[(way, lane, start_m, end_m, metres from the car to start_m)] up to reach_ahead_m, in the car's lane
        number on each way (held within that way's lanes)."""
        try:
            route, i = self.v.getRoute(car), self.v.getRouteIndex(car)
        except Exception:
            return []
        if i < 0 or i >= len(route) or route[i] != edge:
            return [(edge, lane, pos, self._way(edge)[0], 0.)]
        out = [(edge, lane, pos, self._way(edge)[0], 0.)]
        ahead = self._way(edge)[0] - pos
        for e in route[i + 1:]:
            if ahead > self.s['reach_ahead_m']:
                break
            length, lanes, _ = self._way(e)
            out.append((e, min(lane, lanes - 1), 0., length, ahead))
            ahead += length
        return out

    # -- one car's turn: report, and look ahead -------------------------------------------------------------------
    def _look(self, car, st, t, step):
        edge = edge_of(st['lane_id'])
        gap = None
        try:
            leader = self.v.getLeader(car, self.s['gap_m'])
        except Exception:
            leader = None
        if leader and leader[0]:
            gap = max(float(leader[1]), 0.)
        if self.s['skip_changing'] or self.s['via'] == 'speed':
            # (via 'speed' always:) SUMO drops its lane-change model's speed advice for a car under setSpeed, so a car that still has
            # a lane change to make for its route gets no wish
            self.changing.discard(car)
            try:
                index = int(st['lane_id'].rsplit('_', 1)[1])
                for lane_id, _len, _occ, offset, _cont, _next in self.v.getBestLanes(car):
                    if int(lane_id.rsplit('_', 1)[1]) == index and offset:
                        self.changing.add(car)
            except Exception:
                pass
        if self.s['mode'] != 'horizon' or edge is None:
            old = self.seen.get(car)
            self.seen[car] = (gap, None if old is None else old[1], t if old is None else old[2])
            return
        lane, pos = int(st['lane_id'].rsplit('_', 1)[1]), float(st['lane_position'])
        if self.s['loss'] and draw(self.seed, step, car, 'bins', 0) < self.s['loss']:
            self.counts['reports_lost'] += 1
        else:
            self.counts['reports'] += 1
            self.bins.observe(t, edge, lane, pos, float(st['speed']))
            if gap is not None and gap <= self.s['leader_m'] and pos + gap < self._way(edge)[0]:
                other = self.env.states.get(leader[0])
                if other is not None:
                    self.bins.observe(t, edge, lane, pos + gap, float(other['speed']))
        zone = self.bins.zone_for(t, self._route(car, edge, lane, pos), self._limit, self.history[car])
        if zone is not None and not zone['moving']:
            reach = self.s['fixed_reach_m']
            if (reach is not None and zone['dist_m'] > reach) or (not self.s['fixed_inside'] and zone['dist_m'] <= 0.):
                self.counts['zone_fixed_ignored'] += 1
                zone = None
        if zone is not None:
            self.counts['zone_moving' if zone['moving'] else 'zone_fixed'] += 1
            old = self.seen.get(car)
            if old is not None and old[1] is not None:
                zone['speed'] = old[1]['speed'] + self.s['zone_blend'] * (zone['speed'] - old[1]['speed'])
        self.seen[car] = (gap, zone, t)

    def plan(self, t, step, states, busy=()):
        caps = {}
        every, horizon = self.every, self.s['mode'] == 'horizon'
        if horizon and step % (10 * every) == 0:
            self.bins.expire(t)
        for car in self.cars:
            st = states.get(car)
            if st is None:
                continue
            if (step + self.turn[car]) % every == 0 or car not in self.seen:
                self._look(car, st, t, step)
            gap, zone, looked = self.seen[car]
            self.counts['car_steps'] += 1
            sm = self.smoothers[car]
            if car in busy and (zone is None or zone['dist_m'] > self.s['near_m']):
                self.counts['busy_skip'] += 1
                zone, looked = None, None           # the cap is let go at the rate limit, not dropped
            elif car in self.changing:
                self.counts['changing_skip'] += 1
                zone, looked = None, None
            v = float(st['speed'])
            target = self.target(car, st)
            cap, why = sm.cap(t, target, v, gap, zone=zone, horizon_t=looked, lane_limit=target)
            if sm.lifted:
                self.counts['lifted'] += 1
            if why is None:
                continue
            self.counts['capped'] += 1
            self.counts[f'capped_{why}'] += 1
            caps[car] = cap
        return caps

    def report(self):
        return dict(mode=self.s['mode'], settings=dict(self.s), counts=dict(self.counts), bins=len(self.bins.rows))


class _Layer:
    """What every layer here shares: the meter, the run clock, and wave_metrics.json."""
    name = 'sumo-wave-off'
    smooth = None                  # smoothing settings, or None for none

    def _setup(self, env, legs, seed):
        self.env, self.legs, self.seed = env, legs, seed
        self.hive = frozenset(legs.hive)
        self.meter = Meter(env.conn.vehicle, self.hive, getattr(legs, 'warmup_s', 0.))
        self.planner = None if self.smooth is None else WavePlanner(env, self.hive, seed, self.smooth)
        self.wave_steps = 0
        self.wished = {}               # car -> the wish we last sent (cars not in it drive on SUMO's own speed)
        self.capped = set()            # cars whose top speed is lowered now (via 'max')
        self.top = {}                  # car -> the top speed it has now
        self.coop = {}                 # car -> the cooperation layer's wish for this step

    def _clock(self):
        return round(self.env.time - self.env.start_time, 1)

    def _send(self, states, busy=()):
        """One place sends every speed wish: the lower of the cooperation wish and the smoothing wish."""
        t = self._clock()
        caps = {} if self.planner is None else self.planner.plan(t, self.wave_steps, states, busy)
        v, s = self.env.conn.vehicle, (self.planner.s if self.planner else SETTINGS)
        wishes = dict(self.coop)
        if s['via'] == 'max':
            for car in caps.keys() | self.top.keys():
                st = states.get(car)
                if st is None:
                    self.top.pop(car, None)
                    continue
                target = self.planner.target(car, st)
                cap = caps.get(car)
                goal = target if cap is None else min(target, max(cap, s['min_speed']) + s['top_margin'])
                new = top_step(self.top.get(car, target), goal, st['speed'], s)
                try:
                    if cap is None and new >= target - 1e-6:
                        del self.top[car]
                        v.setMaxSpeed(car, self.planner.own[car][0])       # its own top speed again
                        continue
                    v.setMaxSpeed(car, new)
                except Exception:
                    continue
                self.top[car] = new
                # SUMO now reports the lowered top speed as this car's allowed speed; the goal log (which runs
                # after this layer) measures delay against the allowed speed, so it gets the car's own
                st['allowed_speed'] = target
            self.capped = set(self.top)
            caps = {}
        for car, cap in caps.items():
            wish = wish_for(states[car]['speed'], cap, s['ease_m_s2'], s['min_speed'])
            other = wishes.get(car)
            wishes[car] = wish if other is None else min(wish, other)
        for car, wish in wishes.items():
            try:
                v.setSpeed(car, max(0., wish))
            except Exception:
                pass
        for car in self.wished.keys() - wishes.keys():
            try:
                v.setSpeed(car, -1)
            except Exception:
                pass
        self.wished = wishes

    def _after(self, states):
        self.meter.tick(self._clock(), states)
        self.wave_steps += 1
        if self.wave_steps % 300 == 0:
            self.write_wave()

    def write_wave(self):
        out = getattr(self.legs, 'out', None)
        if out is None:
            return
        body = dict(schema=SCHEMA, name=self.name, t=self._clock(), groups=self.meter.report(),
                    smoothing=None if self.planner is None else self.planner.report())
        (out / 'wave_metrics.json').write_text(json.dumps(body, indent=1), encoding='utf-8')


class Off(_Layer):
    """No layer: SUMO drives the hivemind cars to their goals; the meter counts."""

    def __init__(self, env, legs, seed):
        self._setup(env, legs, seed)

    def tick(self):
        self._after(self.env.states)


class Null(_Layer):
    """The noise check: one car asked to drive 0.3 m/s slower for one step (intent_coop.NullNudge), metered."""
    name = 'sumo-wave-null'

    def __init__(self, env, legs, seed):
        self._setup(env, legs, seed)
        self.nudge = NullNudge(env, legs, seed)

    def tick(self):
        self.nudge.tick()
        self._after(self.env.states)


class Wave(_Layer):
    """Smoothing only, shared bins."""
    name = 'sumo-wave-v01'
    smooth = dict(mode='horizon', gain_per_s=.5)

    def __init__(self, env, legs, seed, settings=None):
        settings = dict(json.loads(os.environ.get('SUMO_WAVE_SETTINGS') or '{}'), **(settings or {}))
        if settings:
            self.smooth = dict(self.smooth, **settings)
        self._setup(env, legs, seed)

    def tick(self):
        states = self.env.states
        self._send(states)
        self._after(states)


class WaveLocal(Wave):
    """Smoothing only, no messages: each car's own speed history and gap."""
    name = 'sumo-wave-v01-local'
    smooth = dict(mode='local', gain_per_s=.5)


class WaveViaSpeed(Wave):
    """Smoothing only, the cap sent as a speed wish (setSpeed) instead of a top speed. Kept for the comparison."""
    name = 'sumo-wave-v01-setspeed'
    smooth = dict(mode='horizon', gain_per_s=.5, via='speed')


class Hive(_Layer, SumoHive):
    """Cooperation on (sumo_hive.SumoHive), smoothing off, metered."""
    name = 'sumo-hive-v01-metered'

    def __init__(self, env, legs, seed, settings=None, comfort_settings=None):
        SumoHive.__init__(self, env, legs, seed, settings, comfort_settings)
        self._setup(env, legs, seed)

    def tick(self):
        SumoHive.tick(self)
        self._after(self.env.states)


class HiveWave(_Layer, SumoHive):
    """Cooperation and smoothing. SumoHive's wishes are collected, not sent; `_send` sends the lower wish."""
    name = 'sumo-hive-wave-v01'
    smooth = dict(mode='horizon', gain_per_s=.5)

    def __init__(self, env, legs, seed, settings=None, comfort_settings=None, smooth=None):
        smooth = dict(json.loads(os.environ.get('SUMO_WAVE_SETTINGS') or '{}'), **(smooth or {}))
        if smooth:
            self.smooth = dict(self.smooth, **smooth)
        SumoHive.__init__(self, env, legs, seed, settings, comfort_settings)
        self._setup(env, legs, seed)

    def _command(self, car, wish, role):
        st = self.env.states.get(car)
        if wish is None or st is None:
            self.coop.pop(car, None)
            return
        from traffic.sumo_hive import comfort
        limited = comfort(st['speed'], wish, self.c)
        self.counts['wishes_limited'] += abs(limited - wish) > 1e-9
        self.coop[car] = limited

    def tick(self):
        SumoHive.tick(self)
        states = self.env.states
        for car in [c for c in self.coop if c not in states]:
            del self.coop[car]
        busy = set(self.jobs) | set(self.helping)
        self._send(states, busy)
        self._after(states)
