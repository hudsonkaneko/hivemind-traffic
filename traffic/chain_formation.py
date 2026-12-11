"""Chain formation, rule baseline v01: hivemind cars find nearby hivemind peers and follow them in close chains.

The user, December 10, 2026: "essentially i want the sumo cars to be moving like regular traffic then the hivemind
vehicles should tend to try and get near similar hivemind vehicles so they can follow each other in a sort of
chain". Agreed design (project chat, same day): opportunistic joining only, four radio roles, rules first, measure,
then decide whether the join decision is worth an RL policy. Write-up: documentation/chain-formation-v01.md.

Everything here runs on top of the LA sandbox (traffic/la_sandbox.py) with every car one of SUMO's own: a hivemind
car is a SUMO car with its own drawn driver, exactly as a regular car is, and this layer steers it through TraCI
only while it is approaching a peer, in a chain, or leaving one. The same cars with the layer switched off
(`ChainLayer(enabled=False)`) are the no-chaining baseline, so any difference between the two runs is the layer's.

Roles (`LOOKING`, `APPROACHING`, `IN_CHAIN`, `LEAVING`):

- **Looking.** SUMO drives the car. Every `search_every_steps` the car's broadcast (position, lane, route ahead)
  is compared with every other hivemind car's. A peer is worth catching only if all of these hold
  (`join_check`): it is ahead along the car's own route by at most `join_range_m`; in the same or the next lane
  (at most `max_lane_changes` lane change); the car can close the distance without driving more than
  `over_flow_m_s` (5 mph) above the flow speed on its road, within `catch_max_s`; and the two routes stay the same
  for the catch distance plus `useful_m` after it. A peer that already has a follower, is leaving, or would make a
  line longer than `line_max` is not taken. Of the peers that pass, the one caught soonest.
- **Approaching.** The car drives at most `over_flow_m_s` above the flow speed, with SUMO's own safe speed and
  lane-change safety still in force, and makes its one lane change toward the peer. It gives up (and waits
  `cooldown_s` before looking again) after `approach_max_s`, after `stall_s` without closing `stall_m`, or when the
  peer is no longer reachable.
- **In chain.** Once the peer is directly ahead within `handoff_s`, the follow controller drives the car
  (`FollowController`; today `GapTableFollower`, the hive-mind gap table traffic/hivemind_gaps.py at 0.6 s, as the
  sandbox's `gap06`), through SUMO's speed command. SUMO's own safe speed stays on underneath (junction foes,
  cut-ins) with the car's time gap lowered to `chain_tau_s`, below the table's 0.6 s, so it only acts when the
  gap really closes. Speed is capped at the peer's speed plus `over_flow_m_s` while closing. With a regular car
  close behind, the gap table keeps its normal 1.5 s ahead.
- **Leaving.** When the two routes part within `leave_m`, the follower reopens to the normal gap braking at most
  1 m/s^2 (hivemind_gaps.reopen) and is handed back to SUMO.

A car can be a follower and the peer of another car at once, which is how lines grow. The RL close-following
controller from the other thread plugs in as another `FollowController`.

Pure helpers (`join_check`, `along_route_m`, `shared_route_m`, `catch_time_s`) need no SUMO; tests cover them.
"""
from __future__ import annotations

import math
import random
from collections import defaultdict

from traffic import hivemind_gaps as hg

SCHEMA = 'chain_formation_v01'
LOOKING, APPROACHING, IN_CHAIN, LEAVING = 'looking', 'approaching', 'in_chain', 'leaving'
DT = .1
MPH = .44704
LC_MODE_CHAIN = 1793            # strategic changes only; a TraCI change only into a safe gap, never slowing down to make one
                                # (sweep v02: with SUMO's speed adaptation, 1541, chains jammed the road at 30-50%)

SETTINGS = dict(
    join_range_m=300.,          # a peer this far ahead along the route at most
    max_lane_changes=1,         # ...reachable with this many lane changes
    over_flow_m_s=5. * MPH,     # ...without driving more than 5 mph over the flow speed
    closing_min_m_s=.5,         # ...closing at least this fast
    catch_max_s=120.,           # ...within this long
    useful_m=1500.,             # ...and the routes stay together this far after the catch
    line_max=8,                 # cars in one line (hivemind_gaps' own limit)
    search_every_steps=10,      # a looking car compares broadcasts this often (1 s)
    approach_max_s=150.,
    stall_s=30., stall_m=10.,   # an approach that has not closed stall_m in stall_s is given up
    handoff_s=2.,               # the follow controller takes over within this time gap behind the peer
    leave_m=600.,               # leaving starts when the routes part within this
    leave_done_s=1.3,           # ...and ends at this time gap, or after leave_max_s
    leave_max_s=15.,
    cooldown_s=30.,             # after giving up or leaving, a car looks again after this long
    route_ahead_m=6000.,        # a hivemind car's route is planned this far ahead: its "destination" in broadcasts
    gaps=dict(enabled=True, join_slow_m_s=2., short_gap_s=.6),  # the in-chain gap table (la_sandbox's gap06)
    close_m_s2=.5,              # a car closes on a peer (approach and in chain) so it could match its speed braking this
    tau_back_s_per_s=.05,       # after a chain, the driver's own time gap comes back at this rate (no snap braking)
    merge_open_m=400.,          # ...and the normal gap within this of a lane an on-ramp joins
    chain_tau_s=.4,             # in a chain SUMO's own car-following (IDM) keeps this time gap as its safety floor
    min_gap_m=2.5,
    regroup_s=8.,               # a follower whose peer changed lane has this long to follow it into that lane
    lc_mode_chain=LC_MODE_CHAIN,  # lane changes allowed to a car approaching, following or leading a chain
)


# ----------------------------------------------------------------------------------------------- pure helpers
def along_route_m(ahead, edge_m, my_edge, my_pos, their_edge, their_pos, horizon_m=1000.):
    """Distance from my front to their position along my route ahead (`ahead`, my current way first), or None if
    their way is not on it within `horizon_m`."""
    if their_edge == my_edge:
        return their_pos - my_pos
    run = edge_m[my_edge] - my_pos
    for way in ahead[1:]:
        if way == their_edge:
            return run + their_pos
        run += edge_m[way]
        if run > horizon_m:
            return None
    return None


def shared_route_m(mine, theirs, edge_m, their_pos):
    """How far, from their position on, the two routes stay the same. `mine` is my route ahead, `theirs` theirs
    (their current way first). 0 if their way is not on my route."""
    try:
        start = list(mine).index(theirs[0])
    except ValueError:
        return 0.
    run = -their_pos
    for a, b in zip(mine[start:], theirs):
        if a != b:
            break
        run += edge_m[a]
    return max(0., run)


def catch_time_s(distance_m, peer_speed, cap_speed, s=SETTINGS):
    """Seconds to close from `distance_m` (my front to the peer's front) to the handoff gap at `cap_speed`; 0 if
    already within it; None if `cap_speed` does not close fast enough."""
    handoff = s['min_gap_m'] + 5. + s['handoff_s'] * peer_speed        # 5 m: the peer's length
    if distance_m <= handoff:
        return 0.
    closing = cap_speed - peer_speed
    if closing < s['closing_min_m_s']:
        return None
    return (distance_m - handoff) / closing


def join_check(distance_m, lane_diff, peer_speed, flow_speed, shared_m, s=SETTINGS):
    """Whether a peer is worth catching now, and how long the catch takes: (ok, catch_s, reason)."""
    if distance_m is None or distance_m <= 0. or distance_m > s['join_range_m']:
        return False, None, 'range'
    if abs(lane_diff) > s['max_lane_changes']:
        return False, None, 'lanes'
    cap = flow_speed + s['over_flow_m_s']
    t = catch_time_s(distance_m, peer_speed, cap, s)
    if t is None:
        return False, None, 'too_fast'
    if t > s['catch_max_s']:
        return False, None, 'too_slow'
    if shared_m < distance_m + cap * t + s['useful_m']:
        return False, None, 'route'
    return True, t, 'ok'


# ----------------------------------------------------------------------------------------- follow controllers
class FollowController:
    """What drives a car in a chain: one acceleration per 0.1 s step. The RL controller plugs in here."""
    name = 'none'

    def accel(self, car, speed, acceleration, command, leader_speed, leader_planned, gap_m, place, human_close):
        raise NotImplementedError

    def reopen(self, car, speed, acceleration, command, leader_speed, gap_m):
        raise NotImplementedError


class GapTableFollower(FollowController):
    """traffic/hivemind_gaps.py: cacc toward the table's gap, under the table's braking bound for a talking
    leader."""
    name = 'hivemind_gaps:gap06'

    def __init__(self, gaps=None):
        self.s = dict(hg.SETTINGS, **(gaps or SETTINGS['gaps']))

    def accel(self, car, speed, acceleration, command, leader_speed, leader_planned, gap_m, place, human_close):
        s = self.s
        gap_s = hg.time_gap(hg.TALKING, place, human_close, s)
        want = hg.cacc(command, speed, acceleration, leader_speed, leader_planned, gap_m, gap_s, s)
        bound = hg.following_bound(speed, leader_speed, gap_m, hg.TALKING, s)
        return max(-s['brake_m_s2'], min(want, bound))

    def reopen(self, car, speed, acceleration, command, leader_speed, gap_m):
        return hg.reopen(command, speed, acceleration, leader_speed, gap_m, self.s)


# ------------------------------------------------------------------------------------------------ the layer
class ChainLayer:
    """The roles for every hivemind car of a sandbox scene (`env`: a la_sandbox.SandboxEnv after reset)."""

    def __init__(self, env, hive, manifest, shares=None, enabled=True, settings=None, controller=None, seed=1):
        self.env, self.hive, self.enabled = env, list(hive), bool(enabled)
        self.hive_set = set(self.hive)
        self.s = dict(SETTINGS, **(settings or {}))
        self.controller = controller or GapTableFollower(self.s['gaps'])
        self.controller_settings = dict(hg.SETTINGS, **self.s['gaps'])
        self.manifest, self.shares = manifest, shares
        self.rng = random.Random(f'chain:{seed}')
        g = env.graph
        self.edge_m = {e: g.lanes[ids[0]]['length'] for e, ids in g.edges.items() if ids}
        self.lanes = g.lanes
        self.v = env.conn.vehicle
        self.cars = {h: dict(role=LOOKING, peer=None, since=0., cool=0., changes=0, cmd=0., lane=None,
                             best=math.inf, best_t=0.) for h in self.hive}
        self.claimed = {}                    # peer -> its follower (approaching or in chain)
        self.heads = set()                   # cars whose lane-change mode is the chain's because they are a peer
        self.counts = defaultdict(int)
        self.steps = 0
        env.committed = self.hive_set        # la_sandbox.loop_tick leaves these cars' routes to this layer
        self.flow = {}
        self._last_lane, self._moved_at, self._moved = {}, {}, {}
        self.tau = {h: self.v.getTau(h) for h in self.hive}
        self.tau_now = dict(self.tau)
        self.factor = {h: self.v.getSpeedFactor(h) for h in self.hive}
        self.top = {h: self.v.getMaxSpeed(h) for h in self.hive}
        self.wish = {}
        self.limits = getattr(g, 'speed_limits', {})
        self.tau_ramp = set()
        self.merge_zone = self._merge_zone(g, self.s['merge_open_m'])
        for h in self.hive:
            self.v.setLaneChangeMode(h, 1621)

    def _desire(self, h, speed, st=None):
        """The driver's wished speed (SUMO's speed factor and the car's top speed) set to `speed` m/s on its
        current lane, or, with None, back to the driver's own."""
        if speed is None:
            if self.wish.pop(h, None) is not None:
                self.v.setSpeedFactor(h, self.factor[h])
                self.v.setMaxSpeed(h, self.top[h])
            return
        limit = self.limits.get(st['lane_id']) or st['allowed_speed'] or 1.
        factor = max(self.factor[h], speed / limit)
        if abs(self.wish.get(h, -1.) - factor) > .01:
            self.v.setSpeedFactor(h, factor)
            self.v.setMaxSpeed(h, max(self.top[h], speed + 1.))
            self.wish[h] = factor

    def _tau_low(self, h):
        self.tau_ramp.discard(h)
        self.tau_now[h] = self.s['chain_tau_s']
        self.v.setTau(h, self.s['chain_tau_s'])

    def _tau_back(self, h):
        if self.tau_now[h] < self.tau[h]:
            self.tau_ramp.add(h)

    def _ramp_taus(self):
        step = self.s['tau_back_s_per_s'] * DT
        for h in list(self.tau_ramp):
            if h not in self.env.states:
                self.tau_ramp.discard(h)
                continue
            self.tau_now[h] = min(self.tau[h], self.tau_now[h] + step)
            if self.steps % 5 == 0 or self.tau_now[h] >= self.tau[h]:
                self.v.setTau(h, self.tau_now[h])
            if self.tau_now[h] >= self.tau[h]:
                self.tau_ramp.discard(h)

    def closing_speed(self, leader_speed, gap_m, gap_s):
        """The most a car may run above its leader's speed at `gap_m` so that it can match that speed at the gap
        `gap_s` braking `close_m_s2`."""
        room = gap_m - self.s['min_gap_m'] - gap_s * leader_speed
        return math.sqrt(2. * self.s['close_m_s2'] * room) if room > 0. else 0.

    @staticmethod
    def _merge_zone(g, reach_m):
        """The lanes where a chain keeps the normal gap so that cars from an on-ramp can merge: every lane a
        give-way lane joins (SandboxGraph.yield_entries' targets), and the lanes leading into it up to `reach_m`
        back."""
        before = defaultdict(list)
        for lane, after in g.links.items():
            for b in after:
                before[b].append(lane)
        zone = set()
        for entry in g.yield_entries.values():
            todo = [(entry['target'], 0.)]
            while todo:
                lane, run = todo.pop()
                if lane in zone or lane not in g.lanes:
                    continue
                zone.add(lane)
                for b in before.get(lane, ()):
                    if run + g.lanes[b]['length'] <= reach_m + g.lanes[b]['length'] and run < reach_m:
                        todo.append((b, run + g.lanes[b]['length']))
        return zone

    def _clear(self, h, p, lane_diff):
        """Whether nothing but the peer is ahead of the car in the peer's lane: the car directly ahead in its own
        lane (lane_diff 0) or in the lane beside (SUMO's left or right leaders) is the peer."""
        if lane_diff == 0:
            leader = self.v.getLeader(h, self.s['join_range_m'] + 50.)
            return bool(leader) and leader[0] == p
        side = self.v.getLeftLeaders(h, False) if lane_diff > 0 else self.v.getRightLeaders(h, False)
        return bool(side) and side[0][0] == p

    # ------------------------------------------------------------------ helpers
    def _ahead(self, vid):
        route = self.v.getRoute(vid)
        return list(route[self.v.getRouteIndex(vid):])

    def _where(self, state):
        lane = self.lanes.get(state['lane_id'])
        if lane is None or lane['internal']:
            return None
        return lane['edge'], lane['index']

    def _extend_routes(self):
        from traffic.la_sandbox import next_ways
        for h in self.hive:
            st = self.env.states.get(h)
            if st is None or self._where(st) is None:
                continue
            ahead = self._ahead(h)
            if not ahead or ahead[0] != self._where(st)[0]:
                continue
            run = sum(self.edge_m.get(e, 0.) for e in ahead) - st['lane_position']
            if run >= self.s['route_ahead_m']:
                continue
            route = list(ahead)
            for _ in range(20):
                route = next_ways(self.manifest, route, self.rng, self.shares, min_edges=len(route), add=4)
                if sum(self.edge_m.get(e, 0.) for e in route) - st['lane_position'] >= self.s['route_ahead_m']:
                    break
            if route != ahead:
                self.v.setRoute(h, route)
                self.counts['routes_extended'] += 1

    def _flow_speeds(self):
        total, count = defaultdict(float), defaultdict(int)
        for st in self.env.states.values():
            lane = self.lanes.get(st['lane_id'])
            if lane is None or lane['internal']:
                continue
            total[lane['edge']] += st['speed']
            count[lane['edge']] += 1
        self.flow = {e: total[e] / count[e] for e in total}

    def _release(self, h, cool=True):
        c = self.cars[h]
        if c['peer'] is not None and self.claimed.get(c['peer']) == h:
            del self.claimed[c['peer']]
        c.update(role=LOOKING, peer=None, changes=0, best=math.inf)
        if cool:
            c['cool'] = self.env.time + self.s['cooldown_s']
        self.v.setSpeed(h, -1)
        self._tau_back(h)
        self._desire(h, None)
        if h not in self.claimed:
            self.v.setLaneChangeMode(h, 1621)

    def place(self, h):
        """This car's place in its line: 1 directly behind a line's first car."""
        n, cur, seen = 0, h, set()
        while cur is not None and cur not in seen and self.cars[cur]['role'] == IN_CHAIN:
            seen.add(cur)
            n += 1
            cur = self.cars[cur]['peer']
        return n

    # ------------------------------------------------------------------ one step
    def tick(self):
        env, s = self.env, self.s
        self.steps += 1
        self._ramp_taus()
        if self.steps % 50 == 1:
            self._extend_routes()
        if not self.enabled:
            return
        present = env.states
        for h in self.hive:
            if h not in present and self.cars[h]['role'] != LOOKING:
                self._release(h)
        search = self.steps % s['search_every_steps'] == 1
        # which cars changed lane on the same way within the last second (for the reason a chain breaks)
        for h in self.hive:
            st = present.get(h)
            if st is None:
                continue
            lane = st['lane_id']
            before = self._last_lane.get(h)
            if before is not None and before != lane and before.rsplit('_', 1)[0] == lane.rsplit('_', 1)[0]:
                self._moved_at[h] = env.time
            self._last_lane[h] = lane
            self._moved[h] = env.time - self._moved_at.get(h, -99.) <= 1.
        if search:
            self._flow_speeds()
        for h in self.hive:
            c = self.cars[h]
            if h not in present:
                continue
            if c['role'] == APPROACHING:
                self._approach(h, c)
            if c['role'] == IN_CHAIN:
                self._follow(h, c, search)
            elif c['role'] == LEAVING:
                self._leave(h, c)
        if search:
            self._search()
        # peers keep their lane unless their route needs a change
        want = {p for p, f in self.claimed.items() if self.cars[f]['role'] == IN_CHAIN}
        for h in want - self.heads:
            if h in present:
                self.v.setLaneChangeMode(h, self.s['lc_mode_chain'])
        for h in self.heads - want:
            if h in present and self.cars[h]['role'] in (LOOKING, LEAVING):
                self.v.setLaneChangeMode(h, 1621)
        self.heads = want

    def _grid(self):
        cell = self.s['join_range_m']
        grid = defaultdict(list)
        for h in self.hive:
            st = self.env.states.get(h)
            if st is not None:
                grid[(int(st['x'] // cell), int(st['y'] // cell))].append(h)
        return grid

    def options(self, h, grid, reach_m=None, count=True):
        """Every peer the car could go after now, with the rule's verdict: dicts of peer, distance, lane_diff,
        shared route, flow speed, catch time and `why` (join_check's reason; 'ok' passes). `reach_m` widens the
        search beyond `join_range_m` (the headroom check's alternatives)."""
        env, s, states = self.env, self.s, self.env.states
        st = states.get(h)
        where = None if st is None else self._where(st)
        if where is None:
            return []
        cell = s['join_range_m']
        reach = max(cell, reach_m or cell)
        ahead = self._ahead(h)
        if not ahead or ahead[0] != where[0]:
            return []
        out = []
        cx, cy, k = int(st['x'] // cell), int(st['y'] // cell), int(math.ceil(reach / cell))
        for ix in range(cx - k, cx + k + 1):
            for iy in range(cy - k, cy + k + 1):
                for p in grid.get((ix, iy), ()):
                    if p == h or p in self.claimed or self.cars[p]['role'] == LEAVING:
                        continue
                    ps = states[p]
                    if (ps['x'] - st['x']) ** 2 + (ps['y'] - st['y']) ** 2 > reach * reach:
                        continue
                    pw = self._where(ps)
                    if pw is None or self.place(p) + 1 >= s['line_max']:
                        continue
                    d = along_route_m(ahead, self.edge_m, where[0], st['lane_position'], pw[0],
                                      ps['lane_position'], reach + 50.)
                    if d is None:
                        continue
                    shared = shared_route_m(ahead, self._ahead(p), self.edge_m, ps['lane_position'])
                    flow = self.flow.get(where[0], st['speed'])
                    ok, t, why = join_check(d, pw[1] - where[1], ps['speed'], flow, shared, s)
                    if count:
                        self.counts[f'check_{why}'] += 1
                    out.append(dict(peer=p, distance=d, lane_diff=pw[1] - where[1], shared=shared, flow=flow,
                                    catch_s=t, why=why, peer_speed=ps['speed']))
        return out

    def choice(self, h, options):
        """The rule's pick among `options`: the soonest caught that passes and has a clear path, or None."""
        for o in sorted((o for o in options if o['why'] == 'ok'), key=lambda o: (o['catch_s'], o['peer'])):
            if self._clear(h, o['peer'], o['lane_diff']):
                return o
            self.counts['check_blocked'] += 1
        return None

    def claim(self, h, p, flow, over=None):
        """The car starts approaching peer `p`, at most `over` (default `over_flow_m_s`) above the flow speed."""
        env, s, st, c = self.env, self.s, self.env.states[h], self.cars[h]
        over = s['over_flow_m_s'] if over is None else over
        self.claimed[p] = h
        c.update(role=APPROACHING, peer=p, since=env.time, changes=0, best=math.inf, best_t=env.time,
                 lane=self._where(st), cap=flow + over, over=over)
        self.v.setLaneChangeMode(h, self.s['lc_mode_chain'])
        self._desire(h, c['cap'], st)
        self.counts['approaches'] += 1

    def _search(self):
        env = self.env
        grid = self._grid()
        for h in self.hive:
            c, st = self.cars[h], env.states.get(h)
            if st is None or c['role'] != LOOKING or env.time < c['cool']:
                continue
            best = self.choice(h, self.options(h, grid))
            if best is not None:
                self.claim(h, best['peer'], best['flow'])

    def _approach(self, h, c):
        env, s, st = self.env, self.s, self.env.states[h]
        p = c['peer']
        ps = env.states.get(p)
        if ps is None or self.cars[p]['role'] == LEAVING:
            self.counts['approach_lost_peer'] += 1
            return self._release(h)
        leader = self.v.getLeader(h, 300.)
        if leader and leader[0] == p:
            gap = leader[1] + s['min_gap_m']
            if gap / max(st['speed'], 1.) <= s['handoff_s']:
                c.update(role=IN_CHAIN, cmd=st['acceleration'], joined=env.time)
                self._tau_low(h)
                self._desire(h, max(c['cap'], ps['speed']) + s['over_flow_m_s'], st)
                self.counts['joins'] += 1
                return
        where, pw = self._where(st), self._where(ps)
        if where is None or pw is None:
            return
        ahead = self._ahead(h)
        d = along_route_m(ahead, self.edge_m, where[0], st['lane_position'], pw[0], ps['lane_position'],
                          s['join_range_m'] + 150.) if ahead and ahead[0] == where[0] else None
        if d is None or d <= 0. or d > s['join_range_m'] + 100.:
            self.counts['approach_out_of_reach'] += 1
            return self._release(h)
        if c['lane'] is not None and c['lane'][0] == where[0] and c['lane'][1] != where[1]:
            c['changes'] += 1
        c['lane'] = where
        if c['changes'] > s['max_lane_changes']:
            self.counts['approach_lane_budget'] += 1
            return self._release(h)
        if pw[0] == where[0] and pw[1] != where[1]:
            if abs(pw[1] - where[1]) > s['max_lane_changes'] - c['changes']:
                self.counts['approach_lane_budget'] += 1
                return self._release(h)
            self.v.changeLane(h, pw[1], 2.)
        if d < c['best'] - s['stall_m']:
            c['best'], c['best_t'] = d, env.time
        if env.time - c['best_t'] > s['stall_s']:
            self.counts['approach_stalled'] += 1
            return self._release(h)
        if env.time - c['since'] > s['approach_max_s']:
            self.counts['approach_timeout'] += 1
            return self._release(h)
        if self.steps % s['search_every_steps'] == 1:
            # the driver's own wish is raised to flow + 5 mph; SUMO's car-following (IDM) does the rest, so the car
            # closes on whatever is ahead, the peer included, as smoothly as any of SUMO's drivers
            c['cap'] = self.flow.get(where[0], st['speed']) + c.get('over', s['over_flow_m_s'])
            self._desire(h, c['cap'], st)

    def _follow(self, h, c, check):
        env, s, st = self.env, self.s, self.env.states[h]
        p = c['peer']
        ps = env.states.get(p)
        if ps is None:
            return self._release(h)
        leader = self.v.getLeader(h, 250.)
        if not leader or leader[0] != p:
            other = leader[0] if leader else None
            if (other in self.hive_set and other not in self.claimed and self.cars[other]['role'] != LEAVING
                    and self._where(env.states.get(other, {'lane_id': ''})) is not None
                    and self.place(other) + 1 < s['line_max']):
                del self.claimed[p]
                self.claimed[other] = h
                c['peer'] = p = other
                ps = env.states[p]
                self.counts['peer_switched'] += 1
            else:
                # a cut-in, or the peer changed lane: back to approaching it, at the driver's own time gap. After
                # a cut-in the car does not change lane to get round the car that cut in: it waits behind it, and
                # gives up after `stall_s` if that car stays
                same_lane = ps['lane_id'] == st['lane_id']
                why = 'cut_in' if same_lane and other else 'lane' if not same_lane else 'lost'
                where, pw = self._where(st), self._where(ps)
                if (why == 'lane' and s['regroup_s'] > 0. and where and pw and where[0] == pw[0] and abs(where[1] - pw[1]) == 1
                        and ps['lane_position'] > st['lane_position']
                        and (c.get('regroup') is None or env.time - c['regroup'] < s['regroup_s'])):
                    # regroup: the follower follows its peer into the peer's lane (the radio says it is
                    # changing lane), driven by SUMO at the driver's own time gap meanwhile
                    if c.get('regroup') is None:
                        c['regroup'] = env.time
                        self._tau_back(h)
                        self.v.setSpeed(h, -1)
                        self.counts['regroups'] += 1
                    self.v.changeLane(h, pw[1], 1.)
                    c['cmd'] = st['acceleration']
                    return
                c['regroup'] = None
                if why == 'lane':
                    me_moved = self._moved.get(h, False)
                    peer_moved = self._moved.get(p, False)
                    why = ('both' if me_moved and peer_moved else 'self_moved' if me_moved
                           else 'peer_moved' if peer_moved else 'lane_other')
                self._tau_back(h)
                c.update(role=APPROACHING, since=env.time, best=math.inf, best_t=env.time,
                         changes=s['max_lane_changes'] if why == 'cut_in' else 0,
                         cap=self.flow.get(self._where(st)[0] if self._where(st) else '', st['speed'])
                         + s['over_flow_m_s'])
                self._desire(h, c['cap'], st)
                self.counts['chain_broken'] += 1
                self.counts[f'chain_broken_{why}'] += 1
                return
        if c.get('regroup') is not None:
            c['regroup'] = None
            self._tau_low(h)
            self.counts['regrouped'] += 1
        gap = leader[1] + s['min_gap_m']
        follower = self.v.getFollower(h, 100.)
        human_close = False
        if follower and follower[0] and follower[0] not in self.hive_set:
            fs = env.states.get(follower[0])
            if fs is not None:
                human_close = (follower[1] + s['min_gap_m']) / max(fs['speed'], 1.) < 1.5
        planned = self.cars[p]['cmd'] if self.cars[p]['role'] in (IN_CHAIN, LEAVING) else ps['acceleration']
        courtesy = st['lane_id'] in self.merge_zone
        if courtesy:
            self.counts['merge_open_steps'] += 1
        if human_close or courtesy:
            # the normal gap ahead, opened braking at most 1 m/s^2 (hivemind_gaps.reopen) unless unsafe
            a = self.controller.reopen(h, st['speed'], st['acceleration'], c['cmd'], ps['speed'], gap)
        else:
            a = self.controller.accel(h, st['speed'], st['acceleration'], c['cmd'], ps['speed'], planned, gap,
                                      self.place(h), False)
        nxt = max(0., st['speed'] + a * DT)
        target_s = hg.time_gap(hg.TALKING, self.place(h), False, self.controller_settings)
        cap = ps['speed'] + min(s['over_flow_m_s'], self.closing_speed(ps['speed'], gap, target_s))
        nxt = min(nxt, max(cap, st['speed'] - 2. * s['close_m_s2'] * DT))     # the cap itself brakes gently
        c['cmd'] = (nxt - st['speed']) / DT
        self.v.setSpeed(h, nxt)
        if check:
            ahead, where = self._ahead(h), self._where(st)
            pw = self._where(ps)
            if where and pw and ahead and ahead[0] == where[0]:
                shared = shared_route_m(ahead, self._ahead(p), self.edge_m, ps['lane_position'])
                if shared < s['leave_m']:
                    c.update(role=LEAVING, since=env.time)
                    self.counts['leaves'] += 1

    def _leave(self, h, c):
        env, s, st = self.env, self.s, self.env.states[h]
        leader = self.v.getLeader(h, 250.)
        if not leader or not leader[0] or leader[0] not in env.states or env.time - c['since'] > s['leave_max_s']:
            return self._release(h)
        gap = leader[1] + s['min_gap_m']
        if gap / max(st['speed'], 1.) >= s['leave_done_s']:
            return self._release(h)
        ls = env.states[leader[0]]
        a = self.controller.reopen(h, st['speed'], st['acceleration'], c['cmd'], ls['speed'], gap)
        nxt = max(0., st['speed'] + a * DT)
        c['cmd'] = (nxt - st['speed']) / DT
        self.v.setSpeed(h, nxt)

    def roles(self):
        out = defaultdict(int)
        for h in self.hive:
            if h in self.env.states:
                out[self.cars[h]['role']] += 1
        return dict(out)


# ---------------------------------------------------------------------------------------------- the metrics
class ChainMetrics:
    """What the sweep reports, the same for a run with the layer on and off.

    - Chains are measured, not taken from the roles: a hivemind car is linked to the hivemind car directly ahead
      when the time gap is at most `link_s` (bumper to bumper, `min_gap_m` included) at 5 m/s or more. A chain is a
      run of links; its length counts cars. A link's lifetime ends after `grace_s` without it.
    - Regular cars: mean speed, hard braking (-3 m/s^2 or harder; emergency -4.5) as events per car-hour, counted at
      every step, and the same for the regular cars within `near_m` of a hivemind car, sampled every second.
    - Collisions: SUMO's colliding cars, every step; hivemind/regular involvement."""

    def __init__(self, env, hive, layer=None, link_s=1., grace_s=3., near_m=100., warmup_s=120., every=10):
        self.env, self.hive, self.hive_set, self.layer = env, list(hive), set(hive), layer
        self.link_s, self.grace_s, self.near_m, self.warmup_s, self.every = link_s, grace_s, near_m, warmup_s, every
        self.v = env.conn.vehicle
        self.steps = 0
        self.open = {}                       # (follower, leader) -> [start, last seen]
        self.lifetimes, self.censored = [], []
        self.chain_sizes = []                # one entry per chain per sample
        self.linked_share = []               # per sample: linked hivemind cars / hivemind cars present
        self.samples = 0
        self.reg = dict(car_steps=0, speed_sum=0., hard=0, emergency=0, stopped=0)
        self.hive_m = dict(car_steps=0, speed_sum=0., hard=0, emergency=0, lane_changes=0)
        self.near = dict(samples=0, speed_sum=0., hard=0)
        self.collisions = dict(events=0, hive=0, regular_only=0, chain_roles=0)
        self.reg_lane_changes = 0
        self._braking = set()
        self._lane = {}
        self.roles_time = defaultdict(int)
        self.timeline = []
        self._changed = {}
        self.stopped_lanes, self.stopped_roles = defaultdict(int), defaultdict(int)
        self.why = defaultdict(int)          # hard-braking onsets by who brakes and what is ahead

    def _why(self, vid, mine, st):
        """A hard-braking onset, by who brakes (regular, or a hivemind car by its role), what is directly ahead
        (nothing, a regular car, a hivemind car looking, or one approaching/in a chain/leaving) and whether the
        braking car or the car ahead changed lane in the last 3 s."""
        layer, now = self.layer, self.env.time
        who = 'regular' if not mine else ('hive_' + (layer.cars[vid]['role'] if layer and layer.enabled else 'off'))
        leader = self.v.getLeader(vid, 100.)
        lid = leader[0] if leader else ''
        if not lid:
            ahead = 'none'
        elif lid in self.hive_set:
            ahead = 'hive_' + (layer.cars[lid]['role'] if layer and layer.enabled else 'off')
            if ahead == 'hive_looking':
                ahead += ('(head)' if lid in layer.claimed else '(tau_back)' if lid in layer.tau_ramp
                          else '(cooling)' if now < layer.cars[lid]['cool'] else '')
        else:
            ahead = 'regular'
        if now - self._changed.get(vid, -99.) <= 3.:
            change = 'self_changed'
        elif lid and now - self._changed.get(lid, -99.) <= 3.:
            change = 'ahead_changed'
        else:
            change = 'no_change'
        self.why[f'{who}|{ahead}|{change}'] += 1

    def tick(self):
        env = self.env
        self.steps += 1
        if env.time - getattr(env, 'start_time', 0.) < self.warmup_s:
            self._lane = {vid: (st['lane_id'].rsplit('_', 1)[0], st['lane_id']) for vid, st in env.states.items()}
            return
        hive, reg, braking = self.hive_m, self.reg, set()
        for vid, st in env.states.items():
            mine = vid in self.hive_set
            bucket = hive if mine else reg
            bucket['car_steps'] += 1
            bucket['speed_sum'] += st['speed']
            a = st['acceleration']
            if a <= -3.:
                braking.add(vid)
                if vid not in self._braking:
                    bucket['hard'] += 1
                    if a <= -4.5:
                        bucket['emergency'] += 1
                    self._why(vid, mine, st)
            if not mine and st['speed'] < .5:
                reg['stopped'] += 1
            if st['speed'] < .5:
                self.stopped_lanes[st['lane_id']] += 1
                if mine and self.layer is not None and self.layer.enabled:
                    self.stopped_roles[self.layer.cars[vid]['role']] += 1
            edge, lane = st['lane_id'].rsplit('_', 1)[0], st['lane_id']
            before = self._lane.get(vid)
            if before is not None and before[0] == edge and before[1] != lane and not edge.startswith(':'):
                if mine:
                    hive['lane_changes'] += 1
                else:
                    self.reg_lane_changes += 1
            if before is not None and before[1] != lane and not edge.startswith(':') and before[0] == edge:
                self._changed[vid] = env.time
            self._lane[vid] = (edge, lane)
        self._braking = braking
        colliding = getattr(env, 'collisions', set()) or set()
        if colliding:
            self.collisions['events'] += 1
            if colliding & self.hive_set:
                self.collisions['hive'] += 1
                if self.layer is not None and any(self.layer.cars[h]['role'] != LOOKING
                                                  for h in colliding & self.hive_set):
                    self.collisions['chain_roles'] += 1
            else:
                self.collisions['regular_only'] += 1
        if self.layer is not None and self.layer.enabled:
            for role, n in self.layer.roles().items():
                self.roles_time[role] += n
        if self.steps % self.every == 0:
            self._sample()

    def _sample(self):
        env, now = self.env, self.env.time
        self.samples += 1
        links = {}
        present = [h for h in self.hive if h in env.states]
        for h in present:
            st = env.states[h]
            if st['speed'] < 5.:
                continue
            leader = self.v.getLeader(h, 60.)
            if leader and leader[0] in self.hive_set and (leader[1] + 2.5) / st['speed'] <= self.link_s:
                links[h] = leader[0]
        for key in list(self.open):
            if links.get(key[0]) == key[1]:
                continue
            if now - self.open[key][1] > self.grace_s:
                start, last = self.open.pop(key)
                self.lifetimes.append(last - start)
        for f, l in links.items():
            if (f, l) in self.open:
                self.open[(f, l)][1] = now
            else:
                self.open[(f, l)] = [now, now]
        members = set(links) | set(links.values())
        self.linked_share.append(len(members) / max(1, len(present)))
        behind = {l: f for f, l in links.items()}
        heads = [m for m in members if m not in links]
        for head in heads:
            n, cur, seen = 1, head, {head}
            while cur in behind and behind[cur] not in seen:
                cur = behind[cur]
                seen.add(cur)
                n += 1
            self.chain_sizes.append(n)
        # regular cars near a hivemind car
        cell = self.near_m
        grid = defaultdict(list)
        for h in present:
            st = env.states[h]
            grid[(int(st['x'] // cell), int(st['y'] // cell))].append((st['x'], st['y']))
        lim = cell * cell
        for vid, st in env.states.items():
            if vid in self.hive_set:
                continue
            cx, cy = int(st['x'] // cell), int(st['y'] // cell)
            if any((x - st['x']) ** 2 + (y - st['y']) ** 2 <= lim
                   for ix in (cx - 1, cx, cx + 1) for iy in (cy - 1, cy, cy + 1) for x, y in grid.get((ix, iy), ())):
                self.near['samples'] += 1
                self.near['speed_sum'] += st['speed']
                self.near['hard'] += int(st['acceleration'] <= -3.)
        if self.samples % 30 == 0:
            self.timeline.append(dict(t=round(now, 1), linked_share=round(self.linked_share[-1], 4),
                                      chains=len(heads), roles=self.layer.roles() if self.layer else {}))

    def summary(self):
        now = self.env.time
        for (f, l), (start, last) in self.open.items():
            self.censored.append(last - start)
        life = sorted(self.lifetimes + self.censored)
        hours_reg = self.reg['car_steps'] * DT / 3600.
        hours_hive = self.hive_m['car_steps'] * DT / 3600.
        sizes = self.chain_sizes

        def pct(xs, q):
            return round(xs[min(len(xs) - 1, int(q * len(xs)))], 1) if xs else None
        out = dict(
            measured_s=round(self.reg['car_steps'] and (self.steps * DT - self.warmup_s), 1),
            samples=self.samples,
            linked_share_mean=round(sum(self.linked_share) / max(1, len(self.linked_share)), 4),
            chains_per_sample=round(len(sizes) / max(1, self.samples), 2),
            chain_len_mean=round(sum(sizes) / len(sizes), 3) if sizes else 0.,
            chain_len_p90=pct(sorted(sizes), .9), chain_len_max=max(sizes) if sizes else 0,
            chain_len_hist={str(k): sizes.count(k) for k in sorted(set(sizes))},
            link_lifetime_mean_s=round(sum(life) / len(life), 1) if life else 0.,
            link_lifetime_median_s=pct(life, .5), link_lifetime_p90_s=pct(life, .9), links_formed=len(life),
            links_still_open=len(self.censored),
            regular_mean_mph=round(self.reg['speed_sum'] / max(1, self.reg['car_steps']) / MPH, 3),
            regular_hard_brakes_per_car_h=round(self.reg['hard'] / max(hours_reg, 1e-9), 3),
            regular_emergency_per_car_h=round(self.reg['emergency'] / max(hours_reg, 1e-9), 3),
            regular_stopped_share=round(self.reg['stopped'] / max(1, self.reg['car_steps']), 5),
            regular_lane_changes_per_car_h=round(self.reg_lane_changes / max(hours_reg, 1e-9), 2),
            near_regular_mean_mph=round(self.near['speed_sum'] / max(1, self.near['samples']) / MPH, 3),
            near_regular_hard_brake_share=round(self.near['hard'] / max(1, self.near['samples']), 5),
            hive_mean_mph=round(self.hive_m['speed_sum'] / max(1, self.hive_m['car_steps']) / MPH, 3),
            hive_hard_brakes_per_car_h=round(self.hive_m['hard'] / max(hours_hive, 1e-9), 3),
            hive_emergency_per_car_h=round(self.hive_m['emergency'] / max(hours_hive, 1e-9), 3),
            hive_lane_changes_per_car_h=round(self.hive_m['lane_changes'] / max(hours_hive, 1e-9), 2),
            collisions=dict(self.collisions),
            stopped_lanes_top=dict(sorted(self.stopped_lanes.items(), key=lambda kv: -kv[1])[:8]),
            stopped_hive_roles=dict(self.stopped_roles),
            hard_brake_onsets=dict(sorted(self.why.items(), key=lambda kv: -kv[1])),
            roles_share={k: round(v / max(1, self.hive_m['car_steps']), 4) for k, v in self.roles_time.items()},
        )
        return out
