"""The hivemind stack on SUMO's own driver, live: behind the interface of experiments/live_traffic_server.py, so the
Isaac Sim viewer (scripts/live_isaac_viewer.py) draws it.

    --scene la-sumo-hive [--behaviour traffic.sumo_hive:IntentAhead]

The scene is what experiments/goal_legs_run.py --driver sumo runs (documentation/sumo-base-plan-v01.md, milestone M6):
the LA sandbox with every car one of SUMO's own drivers (`ours=0`), a share of them hivemind cars with goal legs
(traffic/goal_legs.GoalLegs: `setRoute` plus SUMO's own lane changing), and a behaviour layer built as
Class(env, legs, seed) and ticked after every SUMO step (traffic.sumo_hive.IntentAhead by default). Goal legs go on for
ever.

Which cars are hivemind. One seeded order of the cars (`hive_order`); the hivemind cars at share p are its first
round(p x cars). So the choice is nested: raising the share adds cars and keeps every car that was hivemind, which is
what a slider should do and what the research atlas asks of a sweep. It is NOT the draw of goal_legs_run.hive_cars
(random.sample per share, not nested), so a live scene at 50% has other hivemind cars than a goal_legs_run at 50%
with the same seed. `draw` takes another rule.

The share slider does not start a new scene. Every car is SUMO's, so a change of share only changes which cars the
layers command (`reassign`): a car that stays hivemind keeps its goal and route, a car let go drives on as a SUMO
car, a car taken on gets goals from where it is, and the layer is built again for the new set. A new scene takes
about 37 s to build at 600 cars (cloud, 4 cores); a change of share about 15 ms a car taken on (its goal's routing). `total` and `restart` do start a new scene. If the change in place fails
for any reason, a new scene is started instead and the event says so.

A frame is the sandbox's (traffic/la_sandbox.Sandbox.frame) built from the step's snapshot, with each car's role in
place of its 0/1 policy flag: 0 a SUMO car, 1 a hivemind car, 2 a hivemind car asking for a gap, 3 a hivemind car
opening a gap for one (`layer.jobs`, `layer.helping`; a layer without them shows 0/1 only).

Contract with a behaviour layer (all optional but `tick`):
    tick()              every step, after SUMO's
    jobs, helping       dicts keyed by car: asking, and opening a gap, for the role colours
    counts              a dict of integers, shown in the window's panel
    release()           let go of every car before the layer is dropped (per-car SUMO settings back to the type's);
                        without it this module clears the speed wish of every hivemind car (`setSpeed(car, -1)`)
"""
from __future__ import annotations

import importlib
import random
import time
from pathlib import Path

DEFAULT_SHARE = 50.
# release v3's hivemind arm, as experiments/sumo_sweep.py's av-hive: close following + rerouting on shared road speeds
DEFAULT_BEHAVIOUR = 'traffic.sumo_follow:CloseFollow+traffic.sumo_reroute:RerouteSolo'
NO_SAMPLES_S = 1e12            # GoalLegs writes a position sample of every car this often: never, in a live scene


def hive_order(cars, seed):
    """Every car once, in the seeded order the hivemind cars are taken from (the first k at a share of k cars)."""
    cars = sorted(cars)
    random.Random(f'hive-order:{seed}').shuffle(cars)
    return cars


def nested(cars, share, seed):
    """The hivemind cars at `share` percent: a prefix of `hive_order`, so a higher share keeps the lower one's."""
    order = hive_order(cars, seed)
    return order[:round(max(0., min(float(share), 100.)) / 100. * len(order))]


def roles_of(hive, layer):
    """{car: role}: 1 hivemind, 2 asking for a gap, 3 opening one. SUMO's cars are not listed (0)."""
    out = dict.fromkeys(hive, 1)
    if layer is not None:
        for asker in getattr(layer, 'jobs', None) or ():
            if asker in out:
                out[asker] = 2
        for helper in getattr(layer, 'helping', None) or ():
            if helper in out:
                out[helper] = 3
    return out


class Stack:
    """Several layers as one, ticked in the order given (experiments/sumo_sweep.py's `A+B` arm specs, live)."""

    def __init__(self, layers):
        self.layers = list(layers)
        self.name = '+'.join(str(getattr(x, 'name', type(x).__name__)) for x in self.layers)

    def tick(self):
        for layer in self.layers:
            layer.tick()

    def release(self):
        for layer in self.layers:
            if hasattr(layer, 'release'):
                layer.release()

    def _merged(self, key):
        out = {}
        for layer in self.layers:
            out.update(getattr(layer, key, None) or {})
        return out

    jobs = property(lambda self: self._merged('jobs'))
    helping = property(lambda self: self._merged('helping'))
    counts = property(lambda self: self._merged('counts'))


def layer_for(name, env, legs, seed):
    """`name` as experiments/goal_legs_run.py's --behaviour: 'none', or module:Class built as Class(env, legs, seed);
    `A+B` builds both, ticked in that order (one name builds that layer itself, as before)."""
    if not name or name == 'none':
        return None
    built = []
    for one in name.split('+'):
        module, _, cls = one.strip().partition(':')
        built.append(getattr(importlib.import_module(module), cls)(env, legs, seed))
    return built[0] if len(built) == 1 else Stack(built)


class LiveSumoHive:
    def __init__(self, out, total=600, ours=None, seed=1, share=None, behaviour=DEFAULT_BEHAVIOUR, draw=nested,
                 drivers=None, uniform_av=True, links=True):
        from traffic import driver_traits
        self.out, self.seed, self.behaviour, self.draw = Path(out), int(seed), behaviour, draw
        # SUMO's drivers: the approved baseline (traffic/driver_traits.DEFAULT, 'baseline-v3': fitted human traits,
        # random start places, 65 mph mainline limits), as experiments/goal_legs_run.py --driver sumo uses
        self.drivers = driver_traits.resolve(drivers or driver_traits.DEFAULT)
        # hivemind cars as the one AV type (driver_traits.AV; Hudson, December 11: "woudln't it make sense for the
        # hivemind cars to be uniform base drivers"); a car let go gets its own human traits back
        self.uniform_av, self.human = bool(uniform_av), {}
        # the links between hivemind cars for the view to draw (traffic/hive_links.py: reads only)
        self.show_links, self.linkview = bool(links), None
        self.box = self.legs = self.layer = None
        self.hive, self.assignment, self.pending = frozenset(), 0, set()
        self.ms = dict(sumo=0., layer=0., legs=0., links=0., frame=0.)
        if share is None:
            share = DEFAULT_SHARE if ours is None else 100. * ours / max(int(total), 1)
        self.start(int(total), float(share))

    # -- the scene -------------------------------------------------------------------------------------------------
    def start(self, total, share):
        from traffic import la_sandbox as S
        from traffic.goal_legs import RoadMap
        started = time.perf_counter()
        if self.box is None:
            # Sandbox() builds its first scene itself (scene 1, with the seed)
            self.box = S.Sandbox(self.out, total=int(total), ours=0, seed=self.seed, workers=0, drivers=self.drivers)
        else:
            self._drop()
            self.box.restart(int(total), 0, seed=self.seed)
        self.human = {}
        env = self.box.env
        self.roads = RoadMap(env.network, keep=self.box.manifest['circulating_edges'])
        self.starts = {r['vehicle_id']: (r['edge'], float(r['position'])) for r in env.sandbox_rows}
        self._assign(share, self.starts)
        self.box.health['setup_s'] = round(time.perf_counter() - started, 1)
        return self

    def _assign(self, share, starts):
        """Goal legs and the layer for the hivemind cars at `share`, on the scene as it stands."""
        from traffic.goal_legs import GoalLegs
        env = self.box.env
        share = max(0., min(float(share), 100.))
        hive = self.draw(env.states, share, self.seed)
        self.assignment += 1
        out = self.out / f'scene-{self.box.scene:03d}' / f'hive-{self.assignment:03d}'
        env.committed = set(hive)            # the sandbox's own route choices leave goal cars alone
        self.legs = GoalLegs(env.conn, self.roads, hive, self.seed, out, starts=starts, warmup_s=0.,
                             sample_s=NO_SAMPLES_S)
        self._av(hive, ())
        self._everyone()
        self.layer = layer_for(self.behaviour, env, self.legs, self.seed)
        self.hive, self.share, self.pending = frozenset(hive), share, set()
        self._links()
        self.box.health.update(
            ours=len(hive), share=round(share, 1), behaviour=self.behaviour, assignment=self.assignment,
            layer=getattr(self.layer, 'name', None) or self.behaviour,
            stack="SUMO's own driver + goal legs + " + (self.behaviour if self.layer is not None else 'no layer'))

    def _everyone(self):
        """The layers' `legs.all_cars`: every car of the scene, as experiments/sumo_sweep.py gives it (LegsView). A layer
        that acts for regular cars reads it (traffic.sumo_room:MergeRoom: a hivemind car opens for a regular car that
        wants its lane). Until release v8 the live scene left it out, so that layer found no car to open for here."""
        self.legs.all_cars = frozenset(self.box.env.states)

    def _links(self):
        from traffic.hive_links import LinkView
        self.linkview = LinkView(self.box.env, self.hive, self.layer, self.legs) if self.show_links else None

    _TRAITS = (('tau', 'getTau', 'setTau'), ('accel', 'getAccel', 'setAccel'), ('decel', 'getDecel', 'setDecel'),
               ('minGap', 'getMinGap', 'setMinGap'), ('maxSpeed', 'getMaxSpeed', 'setMaxSpeed'),
               ('speedFactor', 'getSpeedFactor', 'setSpeedFactor'), ('imperfection', 'getImperfection', 'setImperfection'),
               ('actionStepLength', 'getActionStepLength', 'setActionStepLength'))
    _LC = ('lcSpeedGain', 'lcAssertive')

    def _av(self, added, dropped):
        """Cars taken on become the uniform AV type (their own traits kept); cars let go get their traits back."""
        if not self.uniform_av:
            return
        from traffic.driver_traits import AV, apply_av
        v = self.box.env.conn.vehicle
        for car in dropped:
            saved = self.human.pop(car, None)
            if saved is None:
                continue
            try:
                for key, _get, put in self._TRAITS:
                    getattr(v, put)(car, saved[key])
                for key in self._LC:
                    v.setParameter(car, f'laneChangeModel.{key}', saved[key])
            except Exception:                   # a car that has left the road has nothing to give back
                pass
        for car in added:
            if car in self.human:
                continue
            try:
                saved = {key: getattr(v, get)(car) for key, get, _put in self._TRAITS}
                saved.update({key: v.getParameter(car, f'laneChangeModel.{key}') for key in self._LC})
                apply_av(v, car, AV)
                self.human[car] = saved
            except Exception:
                pass

    def _release_layer(self):
        """The layer lets go of its cars; they drive on as SUMO's own."""
        layer, env = self.layer, self.box.env
        if layer is not None and hasattr(layer, 'release'):
            layer.release()
        else:
            for car in self.hive:
                try:
                    env.conn.vehicle.setSpeed(car, -1)
                except Exception:           # a car that has left the road has nothing to clear
                    pass
        self.layer = None

    def _release(self):
        self._release_layer()
        if self.legs is not None:
            try:
                self.legs._samples.close()
            except Exception:
                pass
        self.legs = None

    def _drop(self):
        if self.box is not None and self.box.env is not None and self.legs is not None:
            try:
                self._release()
            except Exception:
                self.layer = self.legs = None

    def _room(self, car):
        """(way, metres along it) if a car can be given a goal route where it is, else None: it is on a way of the
        goal network and has the goal rule's notice (traffic/goal_legs.NOTICE_*: base + a lane x lanes to cross)
        before the next place where routes part, whichever way its goal turns out to lie.

        Why: a goal drawn for a car 30 m before a split, in a lane for the other branch, has no draw that gives
        notice, so GoalSequence falls back to the draw that falls least short, and the car stopped dead at the end
        of its lane (600 cars, seed 1, a change from 50% to 80% at 30 s: SUMO's 'emergency stop at the end of lane
        ... no connection to the next edge', 9 m/s2). Such a car is taken on once it is past the split.

        Lanes to cross: on the way where routes part, from the car's own lane to the nearest lane for each branch,
        the worst branch; on a way before it, the worst lane's (RoadMap.room_ahead)."""
        from traffic.goal_legs import NOTICE_BASE_M, NOTICE_LANE_M
        st, roads = self.box.env.states.get(car), self.roads
        if st is None or st['lane_id'].startswith(':'):
            return None
        lane = st['lane_id']
        edge, pos = lane.rsplit('_', 1)[0], float(st['lane_position'])
        if edge not in roads.length:
            return None
        metres, across = roads.room_ahead(edge, pos)
        branches = roads.after.get(edge, {})
        lanes = roads.lanes_of[edge]
        if len(branches) > 1 and lane in lanes:
            mine, across = lanes.index(lane), 0
            for way in branches:
                good = [i for i, l in enumerate(lanes) if way in roads.leads_to(l)]
                across = max(across, min(abs(mine - i) for i in good) if good else len(lanes))
        if across and metres < NOTICE_BASE_M + NOTICE_LANE_M * across:
            return None
        return edge, pos

    def _take_on(self):
        """Goal sequences for the waiting cars that have room now (a goal's draw is about 15 ms of routing)."""
        from traffic.goal_legs import GoalSequence
        legs, env, taken = self.legs, self.box.env, []
        for car in sorted(self.pending):
            if car not in env.states:
                continue
            place = self._room(car)
            if place is None:
                continue
            legs.sequences[car] = GoalSequence(self.roads, self.seed, car, *place)
            legs.sequences[car][0]               # drawn now, so the cost is here and not in the next step's tick
            if car in legs.books:
                legs.books[car].kind = 'hivemind'
            taken.append(car)
        if taken:
            self.pending.difference_update(taken)
            legs.hive = legs.hive | frozenset(taken)
            env.committed.update(taken)
        self.box.health['goals_waiting'] = len(self.pending)

    def reassign(self, share):
        """Another share on the running scene: no new SUMO run. Returns (cars added, cars let go, milliseconds).

        A car that stays hivemind keeps its goal, its leg and its route untouched. A car let go ends its leg
        ('unfinished'), keeps the SUMO route it has, and from then on the sandbox chooses its ways as for any SUMO
        car. A car taken on is a hivemind car for the layer at once; its goals start when it has room to reach a
        lane that goes on (`_take_on`), drawn from where it is then. The layer is let go (`_release_layer`) and built
        again for the new set, so jobs in progress end.

        This reaches into GoalLegs (hive, sequences, legs, books); tests/test_live_sumo_hive.py holds it to that.
        """
        started = time.perf_counter()
        env, legs = self.box.env, self.legs
        share = max(0., min(float(share), 100.))
        new, old = frozenset(self.draw(env.states, share, self.seed)), self.hive
        added, dropped = sorted(new - old), sorted(old - new)
        self._release_layer()
        self._av(added, dropped)
        for car in dropped:
            leg = legs.legs.pop(car, None)
            if leg is not None and leg.end_t is None:
                legs._end(leg, legs.t, 'unfinished')
            legs.sequences.pop(car, None)
            if car in legs.books:
                legs.books[car].kind = 'regular'
        # taken on by the goal legs as each has room (`_take_on`); cars still waiting from an earlier change keep
        # waiting if they stay hivemind (forgetting them left hivemind cars with no goal sequence: KeyError in
        # GoalLegs._start, seen on Hudson's PC going 20% -> 100% -> 60% within seconds)
        self.pending = set(added) | (self.pending & new)
        legs.hive = frozenset(new - self.pending)
        env.committed = set(legs.hive)
        self._take_on()
        self.assignment += 1
        self._everyone()
        self.layer = layer_for(self.behaviour, env, legs, self.seed)
        self.hive, self.share = new, share
        self._links()
        self.box.health.update(ours=len(new), share=round(share, 1), assignment=self.assignment)
        return len(added), len(dropped), round(1000. * (time.perf_counter() - started), 1)

    def restart(self, total, ours, seed=None):
        """The live server's restart (a new scene after a failure, or `restart`): `ours` as a share."""
        if seed is not None:
            self.seed = int(seed)
        total = max(1, int(total))
        return self.start(total, 100. * max(0, int(ours)) / total)

    @property
    def scene(self):
        return self.box.scene

    @property
    def env(self):
        return self.box.env

    @property
    def health(self):
        return self.box.health

    def command(self, cmd, value, most=None):
        total = self.health['total']
        if cmd == 'total':
            total = max(1, int(value))
            if most is not None:
                total = min(total, max(most, self.health['total']))
            self.start(total, self.share)
            return dict(event='new scene', cmd=cmd, value=value,
                        note=f'{self.health["total"]} cars, {len(self.hive)} hivemind ({self.share:.0f}%)')
        if cmd == 'ours':
            share = 100. * max(0, min(int(value), total)) / total
        elif cmd == 'share':
            share = float(value)
        else:
            return None
        try:
            added, dropped, ms = self.reassign(share)
        except Exception as error:
            self.layer = self.legs = None
            self.start(total, share)
            return dict(event='new scene', cmd=cmd, value=value,
                        note=f'the share could not be changed in the running scene ({error!r}); new scene with '
                             f'{len(self.hive)} hivemind cars ({self.share:.0f}%)')
        return dict(event='applied', cmd=cmd, value=value,
                    note=f'{len(self.hive)} of {total} cars hivemind ({self.share:.0f}%): {added} taken on, '
                         f'{dropped} let go, same scene, {ms / 1000.:.1f} s')

    # -- the clock -------------------------------------------------------------------------------------------------
    def step(self):
        env, clock = self.box.env, time.perf_counter
        t0 = clock()
        self.box.step()
        t1 = clock()
        if self.layer is not None:
            self.layer.tick()
        t2 = clock()
        self.legs.tick(round(env.time - env.start_time, 1), env.states)
        if self.pending:
            self._take_on()
        t3 = clock()
        if self.linkview is not None:
            self.linkview.refresh()
        ms = self.ms
        ms['links'] = 1000. * (clock() - t3)
        ms['sumo'], ms['layer'], ms['legs'] = 1000. * (t1 - t0), 1000. * (t2 - t1), 1000. * (t3 - t2)
        return env.states

    def frame(self):
        from traffic.la_sandbox import on_model_road
        from traffic.lane_sections import along_lane_sections
        started = time.perf_counter()
        env = self.box.env
        v = env.conn.vehicle
        roles = roles_of(self.hive, self.layer)
        maneuvers = env.maneuvers
        cars = []
        for vid in v.getIDList():
            x, y, z = v.getPosition3D(vid)
            cars.append([vid, round(x, 3), round(y, 3), round(z, 3), round(v.getAngle(vid), 2),
                         round(v.getSpeed(vid), 2), roles.get(vid, 0), int(vid in maneuvers)])
        along_lane_sections(cars, v, env.network, env.states)
        on_model_road(cars)
        layer, view = self.layer, self.linkview
        asking = sum(1 for c in cars if c[6] == 2)
        helping = sum(1 for c in cars if c[6] == 3)
        self.ms['frame'] = 1000. * (time.perf_counter() - started)
        return dict(t=round(env.time, 2), cars=cars, present=env.present(), ours_on_road=len(self.hive),
                    health=dict(self.box.health), density={},
                    loop={k: n for k, n in env._loop.items() if isinstance(n, int)},
                    coop=dict(asking=asking, helping=helping,
                              counts={k: int(n) for k, n in (getattr(layer, 'counts', None) or {}).items()
                                      if isinstance(n, (int, float))}),
                    links=list(view.links) if view is not None else [],
                    link_counts=dict(view.counts) if view is not None else {},
                    safety=dict(collisions=int(env.stats.get('collisions', 0)),
                                teleports=int(env.stats.get('teleports', 0))),
                    ms={k: round(n, 2) for k, n in self.ms.items()})

    def close(self):
        if self.box is not None:
            self._drop()
            self.box.close()
            self.box = None
