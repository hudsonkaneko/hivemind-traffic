"""Which hivemind cars are linked right now, for the live view to draw (December 12, 2026). View only.

Nothing here sends a SUMO command or writes to a layer: it reads SUMO (`getLeader`), the step's
snapshot (`env.states`), the goal legs, and the state the layers already keep. A scene with this on and a scene with
it off move every car the same (tests/test_hive_links.py runs both and compares). The sweep (experiments/sumo_sweep.py)
never imports it.

What a link is, honestly. The layers on SUMO's driver hold no messages: `CloseFollow` asks SUMO who the leader is and
shortens the time gap if that leader is a hivemind car. So a link drawn here is the relation the layer acts on ("this
car holds the short gap behind that one because that one is a hivemind car"), with the direction the data would flow
on a real link (leader -> follower), not a logged message. The braking and accelerating kinds are the same pair
coloured by what its leader's speed is doing: what a shared-braking link would carry. Whether a follower reacts to
it earlier than its own sensing would is the layer's business (none in release v4; a link controller is planned).

A link is [from, to, kind]: car ids, data flowing from -> to. Kinds:
    1 follow    `to` drives the short time gap behind hivemind car `from`: its time gap is at the short value and its
                real gap is within `tight_x` of it (a layer with `own`/`now` time gaps: traffic.sumo_follow.CloseFollow)
    2 closing   `to` is allowed the short gap behind `from` but is not that close (yet), or is catching up with
                `from` to join its line (a layer with `catch`: traffic.sumo_chain.ChainForm, on its own branch)
    3 braking   a follow link whose leader is braking (smoothed, from `brake_on`), or a closing link whose leader
                brakes harder than `brake_mps2`
    5 accelerating  a follow link whose leader is accelerating (from `accel_on`)
                Kinds 3 and 5 are read every step and each link shows its own leader, so along a line of cars the
                colour moves from the head to the tail as each car in turn reacts: the sim's timing, not an animation.
    4 report    `to` changed its route on the shared road speeds (a layer with `live` speeds per way:
                traffic.sumo_reroute, on the build branch); `from` is the slowest hivemind car on the way of the old
                route that the shared speeds showed slowest. Held `report_hold_s`.
Layers are found by what they hold (duck typing), so a layer that is not on this branch is drawn once it is there.
"""
from __future__ import annotations

FOLLOW, CLOSING, BRAKING, REPORT, SPEEDING_UP = 1, 2, 3, 4, 5
KIND_NAMES = {FOLLOW: 'follow', CLOSING: 'closing', BRAKING: 'braking', REPORT: 'report',
              SPEEDING_UP: 'accelerating'}
SETTINGS = dict(
    every_s=0.5,          # links are read this often (the layers decide this often); frames between repeat them
    look_m=80.,           # a leader further than this is no leader, when the layer does not say
    tight_x=1.5,          # a pair is tight when its real gap is within this x the short time gap (1.2 s at 0.8)
    tight_min_s=1.2,      # ...and at least this (tight following at 0.4 s: a line at 0.9 s is still a line)
    # What the leader of a pair is doing colours the link (Hudson, December 13: "green for accelerating, and red for
    # braking and it goes down the chain"). A car's acceleration is its speed change per step, smoothed over
    # `smooth_s`; it is braking from `brake_on` and until `brake_off`, accelerating from `accel_on` until `accel_off`,
    # and a state lasts `state_hold_s` at least, so ordinary small speed changes do not flicker. Each link shows its
    # OWN leader, read every step, so a wave moves down a line at the pace the cars really react, never faster.
    smooth_s=0.4, brake_on=1.5, brake_off=0.7, accel_on=1.0, accel_off=0.4, state_hold_s=1.0,
    brake_mps2=2.5,       # a link that is not tight shows red only for braking this hard
    settle_s=40.,         # no braking or accelerating links this long after a scene starts (cars settling from their
                          # start places: 147 braking at once were read at 37 s on Hudson's PC)
    report_hold_s=6.0,
    braked_hold_s=0.5,    # a link-braked pair stays red this long after the last braked step (v6's link braking
                          # switches on and off every 0.1-0.2 s: red/violet flicker in Isaac, 12-14)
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
        self._pairs_now = []
        self._seen, self._speed, self._accel, self._state = None, {}, {}, {}    # per car: see `_doing`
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
                    tight = (short is None or tau <= short + 1e-6) and \
                        gap_s <= max(self.s['tight_x'] * (short or 1.), self.s['tight_min_s'])
                    out[car] = (lead[0], FOLLOW if tight else CLOSING)
        for layer in self.layers:
            catch = getattr(layer, 'catch', None)
            if isinstance(catch, dict):
                for car, entry in list(catch.items()):
                    lead = entry[0] if isinstance(entry, (list, tuple)) and entry else None
                    if car in states and lead in states and car not in out:
                        out[car] = (lead, CLOSING)
        return out

    def _doing(self, states, t):
        """Every step: each hivemind car's smoothed acceleration and what it is doing (-1 braking, 1 accelerating)."""
        s = self.s
        dt = t - self._seen if self._seen is not None else 0.
        self._seen = t
        if dt <= 0. or dt > 1.:                  # the first step, or a new scene
            self._speed = {car: states[car]['speed'] for car in self.hive if car in states}
            self._accel, self._state = {}, {}
            return
        k = min(1., dt / s['smooth_s'])
        settled = t - float(getattr(self.env, 'start_time', 0.) or 0.) >= s['settle_s']
        speed, accel, state = {}, {}, {}
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            v = speed[car] = st['speed']
            was = self._speed.get(car)
            if was is None or not settled:
                continue
            a = accel[car] = self._accel.get(car, 0.) + k * ((v - was) / dt - self._accel.get(car, 0.))
            now, since = self._state.get(car, (0, -1e9))
            want = now
            if now == 0 or t - since >= s['state_hold_s']:
                want = -1 if a <= -s['brake_on'] else 1 if a >= s['accel_on'] else \
                    now if (now == -1 and a <= -s['brake_off']) or (now == 1 and a >= s['accel_off']) else 0
            if want or now:
                state[car] = (want, since if want == now else t)
        self._speed, self._accel, self._state = speed, accel, {c: x for c, x in state.items() if x[0]}

    def _link_braked(self):
        """The cars the link itself is braking this step: a layer with `held` and an `act_brake` setting (traffic.sumo_link.LinkBrake,
        which commands a car's speed only while its leader's braking, sent over the link, asks for it)."""
        out = set()
        for layer in self.layers:
            held = getattr(layer, 'held', None)
            if isinstance(held, dict) and 'act_brake' in (getattr(layer, 's', None) or {}) and getattr(layer, 'act', True):
                out.update(held)
        return out

    def _kind(self, lead, kind, car=None, braked=()):
        """A pair's kind with what its leader is doing: a tight pair red or green, any other red for hard braking.
        A pair whose follower the link is braking this step is red at once (no smoothing: that is the message)."""
        if car in braked:
            return BRAKING
        doing = self._state.get(lead, (0, 0.))[0]
        if kind == FOLLOW:
            return BRAKING if doing < 0 else SPEEDING_UP if doing > 0 else FOLLOW
        return BRAKING if doing < 0 and self._accel.get(lead, 0.) <= -self.s['brake_mps2'] else kind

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
        """Every step. The pairs are read when `every_s` has passed; what each leader is doing is read every step, so
        a frame's links carry the colour of this step. Returns the list a frame carries."""
        t = float(self.env.time)
        states = self.env.states
        self._doing(states, t)
        if self._next is None or t >= self._next - 1e-9:
            self._next = t + self.s['every_s']
            self._pairs_now = sorted(self._pairs(states).items())
            self._reroutes(states, t)
        braked = self._link_braked() if t - float(getattr(self.env, 'start_time', 0.) or 0.) >= self.s['settle_s'] else ()
        until = getattr(self, '_braked_until', None)
        if until is None:
            until = self._braked_until = {}
        for car in braked:
            until[car] = t + self.s['braked_hold_s']
        for car in [c for c, end in until.items() if end < t - 1e-9]:
            del until[car]
        shown = set(until)
        links = [[lead, car, self._kind(lead, kind, car, shown)] for car, (lead, kind) in self._pairs_now]
        links += [[src, car, REPORT] for car, (src, _) in sorted(self._reports.items())]
        del links[self.s['most']:]
        self.links = links
        counts = {name: 0 for name in KIND_NAMES.values()}
        for _, _, kind in links:
            counts[KIND_NAMES[kind]] += 1
        linked = {c for a, b, _ in links for c in (a, b)}
        self.counts = dict(counts, linked_cars=len(linked), link_braked=len(braked),
                           **{k: n for k, n in self.counts.items() if k.startswith('reports_without')})
        return links
