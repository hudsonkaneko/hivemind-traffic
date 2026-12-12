"""Which hivemind cars are linked right now, for the live view to draw (December 12, 2026). View only.

Nothing here sends a SUMO command or writes to a layer: it reads SUMO (`getLeader`, `getAcceleration`), the step's
snapshot (`env.states`), the goal legs, and the state the layers already keep. A scene with this on and a scene with
it off move every car the same (tests/test_hive_links.py runs both and compares). The sweep (experiments/sumo_sweep.py)
never imports it.

What a link is, honestly. The layers on SUMO's driver hold no messages: `CloseFollow` asks SUMO who the leader is and
shortens the time gap if that leader is a hivemind car. So a link drawn here is the relation the layer acts on ("this
car holds the short gap behind that one because that one is a hivemind car"), with the direction the data would flow
on a real link (leader -> follower), not a logged message. The braking kind is the same pair while the leader brakes
harder than `brake_mps2`: the moment a shared-braking link would carry; the loop sim itself has no shared-braking
mechanism (experiments/shared_brake_test.py models it apart).

A link is [from, to, kind]: car ids, data flowing from -> to. Kinds:
    1 follow    `to` drives the short time gap behind hivemind car `from`: its time gap is at the short value and its
                real gap is within `tight_x` of it (a layer with `own`/`now` time gaps: traffic.sumo_follow.CloseFollow)
    2 closing   `to` is allowed the short gap behind `from` but is not that close (yet), or is catching up with
                `from` to join its line (a layer with `catch`: traffic.sumo_chain.ChainForm, on its own branch)
    3 braking   a follow or closing link whose leader brakes harder than `brake_mps2`, held `brake_hold_s`
    4 report    `to` changed its route on the shared road speeds (a layer with `live` speeds per way:
                traffic.sumo_reroute, on the build branch); `from` is the slowest hivemind car on the way of the old
                route that the shared speeds showed slowest. Held `report_hold_s`.
Layers are found by what they hold (duck typing), so a layer that is not on this branch is drawn once it is there.
"""
from __future__ import annotations

FOLLOW, CLOSING, BRAKING, REPORT = 1, 2, 3, 4
KIND_NAMES = {FOLLOW: 'follow', CLOSING: 'closing', BRAKING: 'braking', REPORT: 'report'}
SETTINGS = dict(
    every_s=0.5,          # links are read this often (the layers decide this often); frames between repeat them
    look_m=80.,           # a leader further than this is no leader, when the layer does not say
    tight_x=1.5,          # a pair is tight when its real gap is within this x the short time gap (1.2 s at 0.8)
    brake_mps2=2.5,       # a leader braking harder than this lights its link (the uniform AV's comfortable is 2.0)
    brake_hold_s=1.0,
    settle_s=40.,         # no braking links this long after a scene starts (cars settling from their start places:
                          # 147 at once were read at 37 s on Hudson's PC)
    report_hold_s=6.0,
    most=4000,            # links in a frame at most
)


def flat(layer):
    """The layers inside `layer` (a stack lists them as `.layers`), or [layer]; [] for None."""
    if layer is None:
        return []
    inner = getattr(layer, 'layers', None)
    return [x for one in inner for x in flat(one)] if inner else [layer]


class LinkView:
    def __init__(self, env, hive, layer, legs=None, settings=None):
        self.env, self.legs = env, legs
        self.hive = frozenset(hive)
        self.layers = flat(layer)
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.links, self.counts = [], {}
        self._next = None
        self._braking = {}          # (from, to) -> shown as braking until
        self._reports = {}          # to -> (from, until)
        self._routes = {}           # car -> (leg, route, route changes) as last seen

    # -- the pieces --------------------------------------------------------------------------------------------
    def _leader(self, car, look):
        try:
            lead = self.v.getLeader(car, look)
        except Exception:
            return None
        return lead if lead and lead[0] in self.hive else None

    def _pairs(self, states):
        """{follower: (leader, kind)} from the following and chain layers."""
        out = {}
        for layer in self.layers:
            own, now = getattr(layer, 'own', None), getattr(layer, 'now', None)
            if isinstance(own, dict) and isinstance(now, dict):
                s = getattr(layer, 's', None) or {}
                short, look = s.get('tau_s'), s.get('look_m', self.s['look_m'])
                for car, tau in list(now.items()):
                    if car not in states or car not in self.hive or tau >= own.get(car, tau) - 1e-6:
                        continue                                    # its own time gap: not acting on a link
                    lead = self._leader(car, look)
                    if lead is None:
                        continue
                    # tight: the time gap is at the short value AND the car is that close (SUMO's driver drifts
                    # apart at speed whatever the time gap, so most cars allowed the short gap are not using it)
                    gap_s = lead[1] / max(states[car]['speed'], 1.)
                    tight = (short is None or tau <= short + 1e-6) and gap_s <= self.s['tight_x'] * (short or 1.)
                    out[car] = (lead[0], FOLLOW if tight else CLOSING)
        for layer in self.layers:
            catch = getattr(layer, 'catch', None)
            if isinstance(catch, dict):
                for car, entry in list(catch.items()):
                    lead = entry[0] if isinstance(entry, (list, tuple)) and entry else None
                    if car in states and lead in states and car not in out:
                        out[car] = (lead, CLOSING)
        return out

    def _brakes(self, pairs, t):
        if t - float(getattr(self.env, 'start_time', 0.) or 0.) < self.s['settle_s']:
            return
        hard = {}
        for lead in {lead for lead, _ in pairs.values()}:
            try:
                hard[lead] = self.v.getAcceleration(lead) <= -self.s['brake_mps2']
            except Exception:
                hard[lead] = False
        for car, (lead, _) in pairs.items():
            if hard[lead]:
                self._braking[(lead, car)] = t + self.s['brake_hold_s']
        self._braking = {k: until for k, until in self._braking.items() if until > t}

    def _reroutes(self, states, t):
        """A route changed inside a leg, with a layer that shares road speeds: who reported the slow way."""
        legs = getattr(self.legs, 'legs', None)
        sharing = [x for x in self.layers if isinstance(getattr(x, 'live', None), dict) and getattr(x, 'act', True)]
        if not isinstance(legs, dict) or not sharing:
            return
        live = sharing[0].live
        limit = getattr(getattr(sharing[0], 'roads', None), 'speed', None) or {}
        seen, on_way = {}, None
        for car, leg in list(legs.items()):
            route = getattr(leg, 'route', None)
            changes = (getattr(leg, 'counters', None) or {}).get('route_changes', 0)
            seen[car] = (leg, route, changes)
            was = self._routes.get(car)
            # the layer counts its change on the leg (`route_changes`); a route changed after a missed split is not one
            if was is None or was[0] is not leg or changes <= was[2] or car not in states:
                continue
            new = set(route)
            left = [e for e in was[1] if e not in new]
            if not left:
                continue
            if on_way is None:                      # built on the first change only: hivemind cars by way
                on_way = {}
                for other in self.hive:
                    st = states.get(other)
                    if st is not None and not st['lane_id'].startswith(':'):
                        on_way.setdefault(st['lane_id'].rsplit('_', 1)[0], []).append((st['speed'], other))
            slow = [e for e in left if on_way.get(e)]
            if not slow:
                self.counts['reports_without_a_car'] = self.counts.get('reports_without_a_car', 0) + 1
                continue
            way = max(slow, key=lambda e: limit.get(e, 0.) - live.get(e, limit.get(e, 0.)))
            reporter = min(c for c in on_way[way] if c[1] != car or len(on_way[way]) == 1)[1]
            if reporter != car:
                self._reports[car] = (reporter, t + self.s['report_hold_s'])
        self._routes = seen
        self._reports = {car: (src, until) for car, (src, until) in self._reports.items()
                         if until > t and car in states and src in states}

    # -- every step --------------------------------------------------------------------------------------------
    def refresh(self):
        """Read the links if `every_s` has passed; returns the list a frame carries."""
        t = float(self.env.time)
        if self._next is not None and t < self._next - 1e-9:
            return self.links
        self._next = t + self.s['every_s']
        states = self.env.states
        pairs = self._pairs(states)
        self._brakes(pairs, t)
        self._reroutes(states, t)
        links = [[lead, car, BRAKING if (lead, car) in self._braking else kind]
                 for car, (lead, kind) in sorted(pairs.items())]
        links += [[src, car, REPORT] for car, (src, _) in sorted(self._reports.items())]
        del links[self.s['most']:]
        self.links = links
        counts = {name: 0 for name in KIND_NAMES.values()}
        for _, _, kind in links:
            counts[KIND_NAMES[kind]] += 1
        linked = {c for a, b, _ in links for c in (a, b)}
        self.counts = dict(counts, linked_cars=len(linked),
                           **{k: n for k, n in self.counts.items() if k.startswith('reports_without')})
        return links
