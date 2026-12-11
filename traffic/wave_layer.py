"""Wave smoothing in the hivemind driver: road reports on the radio, and the speed-target cap as one more term in
the driver's Level 1 minimum (design: the Claude Doc "Hivemind wave smoothing: design plan v01").

The driver (traffic/hivemind_driver.RuleExpert) builds one `WaveLayer` when its `smooth` setting is given and asks
it, for each car it decides, for a term (m/s^2) that is added to `compose`'s extra terms. The term is
`free_term(speed, cap)` with the driver's own free-road settings, never below -`b_near` (1 m/s^2): the cap can
slow a car gently and nothing more. Every safety term (IDM, following bound, the environment's guard) is still in
the minimum, so the cap can never override one. The lane command is not touched, and the driver's own target
(which MOBIL's passing test reads) is not changed.

Modes (traffic/wave_smooth.py has the arithmetic):
- 'horizon': each car sends a road report every `report_s` on the driver's call channel (kind 'road_report', so the
  radio-off settings, loss and silence act on it as on calls), and caps toward the nearest slow zone ahead on its
  route: a moving wave or a fixed bottleneck (a ramp merge that slows for a while, then clears).
- 'local': PI with saturation on the car's own speed history and gap. No messages.

Who does not smooth: a car following a talking hivemind car by the gap table (its line leader smooths for the
line), and a car in an intent-cooperation job (asker or helper), unless the zone is within `near_m`.
"""
from __future__ import annotations

import math

from traffic import wave_smooth as WS

SETTINGS = dict(
    report_s=.5,             # a road report this often
    zone_s=.5,               # the nearest zone is looked up again this often
    leader_m=150.,           # the sensed car ahead, reported with its speed
    grid_m=250.,             # report receivers are looked up in cells this size (the channel still checks reach)
)


def edge_of(lane_id):
    return lane_id.rsplit('_', 1)[0] if lane_id and not lane_id.startswith(':') else None


class WaveLayer:
    def __init__(self, settings):
        settings = dict(settings or {})
        unknown = set(settings) - set(WS.SETTINGS) - set(SETTINGS)
        if unknown:
            raise ValueError(f'Unknown smooth settings {sorted(unknown)}')
        self.s = dict(WS.SETTINGS, **SETTINGS, **settings)
        if self.s['mode'] not in ('local', 'horizon'):
            raise ValueError("smooth mode: 'local' or 'horizon'")
        ws = {k: v for k, v in self.s.items() if k in WS.SETTINGS}
        self.ws = ws
        self.smoothers, self.horizons, self.zones = {}, {}, {}
        self.lengths = {}
        self.last_tick = None
        self.counts = dict(decisions=0, capped=0, follower_skip=0, job_skip=0, lifted=0, reports_sent=0,
                           rows_received=0, zone_moving=0, zone_fixed=0)

    # ------------------------------------------------------------------------------------- once a decision time

    def begin(self, env, driver):
        """Before the first car of a decision time: take in the reports delivered, observe, and send."""
        if driver._tick == self.last_tick:
            return
        self.last_tick = driver._tick
        if self.s['mode'] != 'horizon':
            return
        t = float(env.time)
        ours = [a for a in env.agents if a in env.states]
        for agent in ours:
            h = self.horizons.setdefault(agent, WS.Horizon(self.ws))
            for m in driver._inbox.get(agent, ()):
                if m.get('kind') == 'road_report':
                    h.merge(m['rows'])
                    self.counts['rows_received'] += len(m['rows'])
            self._observe(env, agent, h, t)
        every = max(1, int(round(self.s['report_s'] / .1)))
        if driver._tick % every:
            return
        cells = {}
        g = self.s['grid_m']
        for agent in ours:
            st = env.states[agent]
            cells.setdefault((int(st['x'] // g), int(st['y'] // g)), []).append(agent)
        for agent in ours:
            st = env.states[agent]
            route = self._edges_ahead(env, agent, self.s['reach_ahead_m'])
            rows = self.horizons[agent].report(t, {e for e, _ in route})
            if not rows:
                continue
            cx, cy = int(st['x'] // g), int(st['y'] // g)
            to = [b for dx in (-1, 0, 1) for dy in (-1, 0, 1) for b in cells.get((cx + dx, cy + dy), ()) if b != agent]
            if to:
                driver.channel.send(driver._tick, agent, dict(kind='road_report', rows=rows), to)
                self.counts['reports_sent'] += 1

    def _observe(self, env, agent, h, t):
        st = env.states[agent]
        edge = edge_of(st.get('lane_id'))
        if edge is None:
            return
        lane = int(st['lane_id'].rsplit('_', 1)[1])
        h.observe(t, edge, lane, float(st['lane_position']), float(st['speed']))
        try:
            leader = env.conn.vehicle.getLeader(agent, self.s['leader_m'])
        except Exception:
            leader = None
        if leader and leader[0]:
            ahead = float(st['lane_position']) + max(float(leader[1]), 0.)
            if ahead < self._length(env, edge):
                h.observe(t, edge, lane, ahead, float(env.conn.vehicle.getSpeed(leader[0])))

    # ------------------------------------------------------------------------------------- one car

    def term(self, env, driver, agent, state, *, follower=False):
        """The cap's term for this car's decision (m/s^2), or None."""
        self.begin(env, driver)
        self.counts['decisions'] += 1
        if follower:
            self.counts['follower_skip'] += 1
            return None
        t, v = float(env.time), float(state['speed'])
        sm = self.smoothers.setdefault(agent, WS.Smoother(self.ws))
        gap = self._gap(env, agent)
        limit = self._limit(env, agent)
        zone, horizon_t = None, None
        if self.s['mode'] == 'horizon':
            zone, horizon_t = self._zone(env, agent, t, limit)
        coop = getattr(env, 'intent_coop', None)
        if coop is not None and (agent in getattr(coop, 'jobs', {}) or agent in getattr(coop, 'helping', {})):
            if zone is None or zone['dist_m'] > self.s['near_m']:
                self.counts['job_skip'] += 1
                return None
        target = limit if limit is not None else v + 10.
        cap, why = sm.cap(t, target, v, gap, zone=zone, horizon_t=horizon_t, lane_limit=limit)
        if sm.lifted:
            self.counts['lifted'] += 1
        if why is None:
            return None
        self.counts['capped'] += 1
        from traffic import v16_rule_expert_v11 as v11
        from traffic.v15_rule_expert import free_term
        return max(-self.s['b_near'], free_term(v, cap, v11.SETTINGS))

    def _zone(self, env, agent, t, limit):
        last = self.zones.get(agent)
        if last is not None and t - last[0] < self.s['zone_s'] - 1e-9:
            return last[1], last[2]
        h = self.horizons.get(agent)
        zone = None
        if h is not None and h.updated is not None and limit:
            route = self._route(env, agent)
            zone = h.zone(t, route, limit) if route else None
            if zone is not None:
                self.counts['zone_moving' if zone['moving'] else 'zone_fixed'] += 1
        out = (t, zone, None if h is None else h.updated)
        self.zones[agent] = out
        return zone, out[2]

    def _route(self, env, agent):
        """[(edge, lane, start_m, end_m, metres from the car to start_m)] up to reach_ahead_m, in the car's lane
        number on each edge (held within that edge's lanes)."""
        st = env.states[agent]
        edge = edge_of(st.get('lane_id'))
        if edge is None:
            return []
        lane = int(st['lane_id'].rsplit('_', 1)[1])
        pos = float(st['lane_position'])
        out = [(edge, lane, pos, self._length(env, edge), 0.)]
        ahead = self._length(env, edge) - pos
        for e in self._edges_ahead(env, agent, self.s['reach_ahead_m'])[1:]:
            name = e[0]
            n = self._lanes(env, name)
            out.append((name, min(lane, n - 1), 0., self._length(env, name), ahead))
            ahead += self._length(env, name)
        return out

    def _edges_ahead(self, env, agent, reach):
        v = env.conn.vehicle
        try:
            route, i = v.getRoute(agent), v.getRouteIndex(agent)
        except Exception:
            return []
        out, total = [], 0.
        for e in route[max(i, 0):]:
            out.append((e, total))
            total += self._length(env, e)
            if total > reach:
                break
        return out

    def _length(self, env, edge):
        if edge not in self.lengths:
            self.lengths[edge] = (float(env.conn.lane.getLength(f'{edge}_0')), int(env.conn.edge.getLaneNumber(edge)))
        return self.lengths[edge][0]

    def _lanes(self, env, edge):
        self._length(env, edge)
        return self.lengths[edge][1]

    def _gap(self, env, agent):
        try:
            leader = env.conn.vehicle.getLeader(agent, 300.)
        except Exception:
            return None
        return float(leader[1]) if leader and leader[0] else None

    def _limit(self, env, agent):
        try:
            return float(env.conn.vehicle.getAllowedSpeed(agent))
        except Exception:
            return None

    def report(self):
        return dict(schema='wave_layer_v01', mode=self.s['mode'], counts=dict(self.counts))
