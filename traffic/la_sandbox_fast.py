"""Speed only, same decisions: the LA loop scene (traffic/la_sandbox.py) with parts of a step done faster.

Off unless asked for (`--fast NAMES` of experiments/learned_driver_run.py `loop` and of
experiments/learned_driver_server.py). Nothing in an environment file or in traffic/la_sandbox.py is edited: the scene
and its environment are subclassed here, and the scene is told to build the subclass. Each piece has its own name, so
each can be proved alone by running the same seed with it off and on and comparing the two runs row for row
(experiments/learned_driver_same.py).

The pieces that change no decision (`exact` asks for all four):

- `messages`: the status messages between policy cars. The environment's own loop
  (environments/highway_environment_v05.py, `step`, after `_advance`) tests every pair of policy cars with
  `math.hypot`, one after another: the square of the number of policy cars at every step. Here the pairs within 150 m
  come from one array of distances (`deliver`): the same pairs in the same order, one random draw for each in the same
  order from the same generator, the same counters and byte count, the same inbox contents in the same order. A pair
  within 0.15 mm of the 150 m line is settled by the original `math.hypot` test. The environment's own loop then runs
  with its channel switched to 'none' for those lines only (it does one test for each car), and the channel is put
  back before anything reads it (`_update_merge_metrics`, the first call after the loop).
- `merge-distance`: the environment's `merge_distance` of a car (how far to the end of its lane's road) is asked for
  about five times a step for the same car; it is a function of the car's lane, its place on it and its route only.
  The answer is kept for the step.
- `own-set`: the gap table's following bound asks for "the policy cars" as a set for every car, and the set is built
  anew each time (environments/hivemind_env.py `_hive_ours`). Here it is built once for a list of policy cars. The
  rule driver's own `set(env.agents)` (traffic/hivemind_driver.py `_close`) is NOT covered: it cannot be reached
  without a copy of that method.
- `near`: the cars within 600 m of each policy car (`_States.near`, asked once for each policy car at every step) from
  one array query for all of them (`fill_views`): the same cars in the same order, the same state objects. A pair
  within a hair of the limit is settled by the original expression.

One piece changes a file a run writes, not a decision, and is not part of `exact`:

- `no-log`: the per-car log (policy-cars.jsonl.gz, traffic/live_carlog.py) is left out: no rows, no summary, and the
  scene's guard counts that come from it read 0. The log is the main evidence that two runs made the same decisions,
  so a run that proves a piece keeps it on.

The numpy filters are wide; whatever lies near a limit is decided by the very expression the original uses, so no
pair can flip. The array paths are taken only for positions that are plain Python floats and finite; anything else
goes to the original code.
"""
from __future__ import annotations

import json
import math

import numpy as np

import traffic.la_sandbox as M

EXACT = ('messages', 'merge-distance', 'own-set', 'near')      # no decision changes
OTHER = ('no-log',)                                            # an output file changes
PIECES = EXACT + OTHER
MESSAGE_M = 150                # the environment's message range (environments/highway_environment_v05.py)
BAND = 1e-6                    # relative width of the strip round a limit that the original expression settles
ROWS = 256                     # cars handled in one array (keeps the arrays at a few megabytes)


def parse(text):
    """The pieces asked for, in the order of PIECES: a comma list of names, `exact` for every exact piece, or
    nothing (None, ''): no piece."""
    if text is None:
        return ()
    names = [n.strip() for n in text.split(',')] if isinstance(text, str) else [str(n) for n in text]
    chosen = set()
    for name in names:
        if not name:
            continue
        if name == 'exact':
            chosen.update(EXACT)
        elif name in PIECES:
            chosen.add(name)
        else:
            raise ValueError(f'Unknown fast piece {name!r}: {", ".join(PIECES)}, or exact')
    return tuple(p for p in PIECES if p in chosen)


def _plain(*lists):
    """Whether every value is a plain Python float and finite (the array paths are for those only)."""
    for values in lists:
        if set(map(type, values)) - {float}:
            return False
    return all(bool(np.isfinite(np.asarray(values, float)).all()) for values in lists)


def _objects(values):
    out = np.empty(len(values), object)
    for k, value in enumerate(values):
        out[k] = value
    return out


def deliver(agents, snapshots, before, states, inbox, stats, rng, packet_loss):
    """The environment's message delivery of one step, with the pairs in range found in arrays.

    As the original loop: for each `receiver` of `agents` that is in `states`, for each `sender, message` of
    `snapshots` in order, the sender is skipped if it is the receiver or further than 150 m
    (`math.hypot(message['x'] - before[receiver]['x'], message['y'] - before[receiver]['y']) > 150`); then one
    `rng.random()` is drawn, and under `packet_loss` the message is counted as dropped, else put in
    `inbox[receiver][sender]` and counted with its bytes.

    Returns the number delivered, or None with nothing done when the positions are not plain finite floats (the
    caller then leaves the step to the original loop)."""
    senders = list(snapshots)
    receivers = [a for a in agents if a in states]
    if not senders or not receivers:
        return 0
    messages = [snapshots[s] for s in senders]
    sx, sy = [m['x'] for m in messages], [m['y'] for m in messages]
    rx, ry = [before[r]['x'] for r in receivers], [before[r]['y'] for r in receivers]
    if not _plain(sx, sy, rx, ry):
        return None
    SX, SY, RX, RY = (np.array(values, float) for values in (sx, sy, rx, ry))
    column = {name: j for j, name in enumerate(senders)}
    own = np.array([column.get(r, -1) for r in receivers])
    names, parcels = _objects(senders), _objects(messages)
    inside, outside = (MESSAGE_M * (1. - BAND)) ** 2, (MESSAGE_M * (1. + BAND)) ** 2
    batched = type(rng) is np.random.Generator      # tests/test_la_sandbox_fast.py: a batch equals single draws
    sent, dropped = np.zeros(len(senders), np.int64), 0
    for start in range(0, len(receivers), ROWS):
        stop = min(start + ROWS, len(receivers))
        dx = SX[None, :] - RX[start:stop, None]
        dy = SY[None, :] - RY[start:stop, None]
        square = dx * dx + dy * dy
        near = square <= outside
        mine = own[start:stop]
        rows = np.flatnonzero(mine >= 0)
        near[rows, mine[rows]] = False                               # a car sends nothing to itself
        for i, j in zip(*np.nonzero(near & (square >= inside))):     # on the line: the original test decides
            receiver, message = before[receivers[start + int(i)]], messages[int(j)]
            if math.hypot(message['x'] - receiver['x'], message['y'] - receiver['y']) > MESSAGE_M:
                near[i, j] = False
        ri, cj = np.nonzero(near)                                    # receiver by receiver, senders in order
        if not len(ri):
            continue
        draws = rng.random(len(ri)) if batched else np.array([rng.random() for _ in range(len(ri))])
        lost = draws < packet_loss
        if lost.any():
            dropped += int(lost.sum())
            ri, cj = ri[~lost], cj[~lost]
            if not len(ri):
                continue
        sent += np.bincount(cj, minlength=len(senders))
        who, what = names[cj].tolist(), parcels[cj].tolist()
        first = 0
        for i, last in enumerate(np.cumsum(np.bincount(ri, minlength=stop - start)).tolist()):
            if last > first:
                box = inbox[receivers[start + i]]
                if type(box) is dict:                # a key it has keeps its place, a new one goes last
                    box.update(zip(who[first:last], what[first:last]))
                else:
                    for sender, message in zip(who[first:last], what[first:last]):
                        box[sender] = message
                first = last
    delivered = int(sent.sum())
    if dropped:
        stats['dropped_messages'] += dropped
    if delivered:
        stats['delivered_messages'] += delivered
        stats['delivered_bytes'] += sum(
            count * len(json.dumps(messages[j], sort_keys=True, separators=(',', ':')).encode())
            for j, count in enumerate(sent.tolist()) if count)
    return delivered


def fill_views(root, names, radius):
    """Give `root` (a step's states, traffic/la_sandbox._States) the view of each car of `names`: the cars within
    `radius` of it in a straight line, in the order of the states, as `_States.near` builds them one car at a time.
    A view a car already has is left alone. Returns the number made, or None with nothing done when the positions
    are not plain finite floats (`near` then builds them as before)."""
    order, cars = list(dict.keys(root)), list(dict.values(root))
    xs, ys = [s['x'] for s in cars], [s['y'] for s in cars]
    if not cars or not _plain(xs, ys):
        return None
    index = {name: k for k, name in enumerate(order)}
    wanted = [n for n in dict.fromkeys(names) if n in index and (n, radius) not in root._views]
    X, Y = np.array(xs, float), np.array(ys, float)
    limit = radius * radius
    inside, outside = limit * (1. - BAND), limit * (1. + BAND)
    labels, parcels = _objects(order), _objects(cars)
    for start in range(0, len(wanted), ROWS):
        block = wanted[start:start + ROWS]
        at = np.array([index[n] for n in block])
        dx = X[None, :] - X[at, None]
        dy = Y[None, :] - Y[at, None]
        square = dx * dx + dy * dy
        near = square <= outside
        for i, j in zip(*np.nonzero(near & (square >= inside))):     # on the line: the original expression decides
            x, y = xs[int(at[i])], ys[int(at[i])]
            near[i, j] = (xs[int(j)] - x) ** 2 + (ys[int(j)] - y) ** 2 <= limit
        ri, cj = np.nonzero(near)                                    # car by car, the others in the states' order
        who, what = labels[cj].tolist(), parcels[cj].tolist()
        first = 0
        for i, last in enumerate(np.cumsum(np.bincount(ri, minlength=len(block))).tolist()):
            view = M._View()
            view.parent, view._occupancy = root, None
            dict.update(view, zip(who[first:last], what[first:last]))
            root._views[(block[i], radius)] = view
            first = last
    return len(wanted)


class FastStates(M._States):
    """A step's states whose views of the policy cars (the cars within FOCUS_M) are made in one query, the first
    time one is asked for. Every other view, and every car not named, is built by `_States.near` as before."""
    _fast_names = ()             # the policy cars (set by the environment)
    _fast_made = None            # how many views the one query made (None: not asked yet)

    def near(self, vid, radius):
        if self._fast_made is None and radius == M.FOCUS_M and (vid, radius) not in self._views:
            self._fast_made = fill_views(self, self._fast_names, radius) or 0
        return super().near(vid, radius)


class FastEnv(M.SandboxEnv):
    """The loop scene's environment with the pieces of `fast` on (module text). With none on it is its parent."""
    fast = frozenset()
    fast_counts = None           # how often each piece did its work (for the run's result)
    _fast_step = None            # the step in progress: every car's last request, as the step found them
    _fast_quiet = None           # the channel's own setting, while it is switched off for the original loop
    _fast_far = None             # merge_distance answers of this step
    _fast_ours = None            # (the list of policy cars, its length, the same as a set)

    def _fast_count(self, name, more=1):
        if self.fast_counts is None:
            self.fast_counts = {}
        self.fast_counts[name] = self.fast_counts.get(name, 0) + more

    def _fast_talk(self):
        if self._fast_quiet is not None:
            self.communication, self._fast_quiet = self._fast_quiet, None

    def step(self, actions):
        self._fast_step = None
        if ('messages' in self.fast and self.agents and self.communication != 'none'
                and getattr(self, '_hive_faults', None) is None and type(self.inbox) is dict):
            # the messages carry each car's request of the step before; the step overwrites them before it advances
            self._fast_step = dict(self.previous)
        try:
            return super().step(actions)
        finally:
            self._fast_step = None
            self._fast_talk()

    def _advance(self):
        previous, self._fast_step = self._fast_step, None            # only the step's own advance delivers
        snapshots = None
        if previous is not None:
            # what the step built before its commands (environments/highway_environment_v05.py `snapshots`): the
            # states are still the ones before SUMO's step, and so is the clock
            before, agents = self.states, list(self.agents)
            snapshots = {a: dict(time=self.time, x=before[a]['x'], y=before[a]['y'], speed=before[a]['speed'],
                                 acceleration=before[a]['acceleration'],
                                 requires_merge=float(self.merge_distance(before[a]) is not None),
                                 request=previous[a][0], lane_intent=previous[a][1]) for a in agents}
        old = getattr(self, 'states', None)                          # a reset's first advance has none yet
        if isinstance(old, FastStates) and old._fast_made:
            self._fast_count('views', old._fast_made)
        result = super()._advance()
        if 'merge-distance' in self.fast:
            if self._fast_far:
                self._fast_count('merge_distances_kept', len(self._fast_far))
            self._fast_far = {}
        if 'near' in self.fast and type(self.states) is M._States:
            self.states.__class__ = FastStates                       # this step's states only: an instance
            self.states._fast_names = list(getattr(self, 'agents', ()))
        if snapshots is not None:
            done = deliver(agents, snapshots, before, self.states, self.inbox, self.stats, self.rng,
                           self.packet_loss)
            if done is None:
                self._fast_count('message_steps_left_to_the_loop')
            else:
                # the original loop now has nothing to do: one test for each car, no pair, no draw
                self._fast_quiet, self.communication = self.communication, 'none'
                self._fast_count('message_steps')
                self._fast_count('messages', done)
        return result

    def _update_merge_metrics(self, *args, **kwargs):
        self._fast_talk()                                            # the first call after the original loop
        return super()._update_merge_metrics(*args, **kwargs)

    def _observations(self):
        self._fast_talk()                                            # an observation reads the channel
        return super()._observations()

    def merge_distance(self, s):
        memo = self._fast_far
        route = s['route']
        if memo is None or type(route) is not tuple:
            return super().merge_distance(s)
        key = (s['lane_id'], s['lane_position'], id(route))
        found = memo.get(key)
        if found is None or found[0] is not route:                   # the route is held, so its id stays its own
            found = memo[key] = (route, super().merge_distance(s))
        return found[1]

    def _hive_ours(self):
        if 'own-set' not in self.fast or (self.hive_gaps or {}).get('members') is not None:
            return super()._hive_ours()
        agents, kept = self.agents, self._fast_ours
        # the list is replaced, not changed, when the policy cars change (and `trips` swaps it for a moment): the
        # set belongs to one list object, of one length
        if kept is None or kept[0] is not agents or kept[1] != len(agents):
            kept = self._fast_ours = (agents, len(agents), frozenset(agents))
            self._fast_count('own_sets')
        return kept[2]


class _NoLog:
    """Stands in for the per-car log (traffic/live_carlog.CarLog): nothing is read from SUMO, nothing written, and
    the counts the scene reads stay 0."""

    def __init__(self, directory, motion='sumo'):
        self.directory, self.motion, self.lines, self.written = directory, motion, 0, 0
        self.count = dict(car_steps=0, overrides=0, safety_overrides=0, stopped=0, stopped_free=0, hard_brakes=0,
                          jerk_over_10=0, lane_rejected=0)

    def record(self, t, conn, infos, agents):
        return None

    def close(self):
        return None


class _EnvFor:
    """Stands in for the scene's environment builder (`base`, experiments/v15_pool's) while a scene is built: the
    loop scene asks for traffic/la_sandbox.SandboxEnv by name, and is given the fast subclass."""

    def __init__(self, base, env_class):
        self._base, self._env_class = base, env_class

    def env_for(self, cfg, row, directory, env_class=None, **extra):
        if env_class is M.SandboxEnv:
            env_class = self._env_class
        return self._base.env_for(cfg, row, directory, env_class=env_class, **extra)

    def __getattr__(self, name):
        return getattr(self._base, name)


class FastSandbox(M.Sandbox):
    """The loop scene with the pieces of `fast` on. Its environment is `env_class` from the environment's
    construction on, so whatever is wrapped round the environment after the scene is built finds it in place."""
    fast = ()
    env_class = FastEnv

    def restart(self, total, ours, seed=None):
        base = self.base
        self.base = _EnvFor(base, self.env_class)                    # on this scene only, for this call only
        try:
            result = super().restart(total, ours, seed)
        finally:
            self.base = base
        if 'no-log' in self.fast:
            log = self.carlog
            log.close()
            self.carlog = _NoLog(log.directory, log.motion)
        return result


def scene(pieces):
    """The scene class for these pieces (names, or the text `parse` takes). With none: the scene itself."""
    pieces = parse(pieces)
    if not pieces:
        return M.Sandbox
    env = type('FastSandboxEnv', (FastEnv,), dict(fast=frozenset(pieces)))
    return type('FastSandbox', (FastSandbox,), dict(fast=pieces, env_class=env))


def used(scene):
    """For a run's result: the pieces that were on and how often each did its work."""
    env = getattr(scene, 'env', None)
    states = getattr(env, 'states', None)
    counts = dict(getattr(env, 'fast_counts', None) or {})
    if isinstance(states, FastStates) and states._fast_made:
        counts['views'] = counts.get('views', 0) + states._fast_made
    return dict(pieces=list(getattr(scene, 'fast', ())), exact=[p for p in getattr(scene, 'fast', ()) if p in EXACT],
                counts=counts)
