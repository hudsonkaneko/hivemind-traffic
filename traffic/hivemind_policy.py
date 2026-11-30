"""Hive-mind MAPPO plan v01, Phase 3: the learned choices inside a call.

The cooperative rule driver (rule:hivemind-v04) makes two choices the same way every time. Phase 2 showed both are
sometimes wrong: calls help where a car of ours is the one a ramp car waits for, and hurt where ramp cars queue or
a background car is beside the merge. Phase 3 hands exactly these two choices to a small policy:

- **'ask', the asker's:** at a moment the rules would start a call, ask now (1) or hold for `hold_s` and see again
  (0). The rules always ask.
- **'offer', the helper's:** when it could be the car behind the asker's gap, offer (1) or decline (0). The rules
  offer, unless the car's own merge is still being graded, when they decline.

Nothing else is learned. Every acceleration still comes from expert v12's terms and the call's ghost, and every
request still passes Level 1's tests and the environment's guard, so a policy can only choose among things the rule
driver already does: more calls, fewer, or different ones.

The rule's choice at the same moment is recorded beside the policy's (`teacher`). That is the imitation label, and
the anchor of the reinforcement step.

What a policy sees (`LOCAL`, 24 numbers): the kind of choice, the asker's need as its message carries it (where,
when, how fast, how urgent), the car's own speed and place, the offer's cost as the rules compute it, and what the
car can sense or hear around it (cars of ours and human drivers within 150 m, a queue behind it, calls under way).
Every one is a value the deciding car has on board: its own state, the ask message, the status messages. The
central critic also gets `GLOBAL` (12 numbers on the whole scene), in training only.

This module is plain Python and numpy so the benchmark's workers can run a policy without the training code. The
learner (experiments/hivemind_train.py) trains the same network in torch and writes it out with `export`.
"""
from __future__ import annotations

import hashlib
import json
import math
import random
from pathlib import Path

SCHEMA = 'hivemind_policy_v01'
ASK, OFFER = 'ask', 'offer'
LOCAL = ('ask', 'offer', 'stream', 'ahead', 'timed', 'asker_speed', 'to_point', 'eta', 'entry_speed', 'urgency',
         'my_speed', 'my_to_point', 'cost', 'brake', 'opens', 'human_behind', 'followers', 'own_merge',
         'ours_near', 'humans_near', 'queue_behind', 'calls_live', 'group', 'refused')
GLOBAL = ('ours', 'humans', 'ours_speed', 'ours_slowest', 'ours_merging', 'ours_slow', 'humans_speed',
          'humans_slowest', 'time', 'calls_live', 'helping', 'one')
SETTINGS = dict(
    hold_s=2.,              # an asker that holds decides again this much later
    clamp=2.,               # the logit is squashed into +-clamp (clamp x tanh(raw / clamp)), so neither choice
                            # is ever rarer than 12% while a policy is sampled
    near_m=150.,            # "around it": the status messages' range
    queue_m=80.,            # a queue behind it: cars in its own lane this close behind
    hidden=(32, 32),
)


def _clip(value, scale, top=2.):
    if value is None or not math.isfinite(value):
        return 0.
    return max(0., min(top, value / scale))


def local(kind, need, urgency_s, me, around, offer=None, group=0, refused_s=0.):
    """The policy's inputs for one choice, in `LOCAL`'s order.

    `need`: the asker's need (its own for 'ask', the message's for 'offer'). `me`: dict(speed, to_point_m,
    human_behind, followers, own_merge) of the deciding car. `around`: dict(ours_near, humans_near, queue_behind,
    calls_live) from `surroundings`. `offer`: the rules' costing of the help, for 'offer'."""
    if kind not in (ASK, OFFER):
        raise ValueError(f'kind: {ASK!r} or {OFFER!r}')
    offer = offer or {}
    return [float(kind == ASK), float(kind == OFFER), float(need.get('mode') == 'stream'), float(bool(need.get('ahead'))),
            float(need.get('arrive_s') is not None), _clip(need.get('speed'), 30.), _clip(need.get('to_point_m'), 200.),
            _clip(need.get('eta_s'), 20.), _clip(need.get('entry_speed'), 30.), _clip(urgency_s, 30.),
            _clip(me.get('speed'), 30.), _clip(me.get('to_point_m'), 300.), _clip(offer.get('cost_s'), 5.),
            _clip(offer.get('brake_m_s2'), 2.), _clip(offer.get('opens_s'), 20.), float(bool(me.get('human_behind'))),
            float(me.get('followers') or 0), float(bool(me.get('own_merge'))), _clip(around.get('ours_near'), 8.),
            _clip(around.get('humans_near'), 8.), _clip(around.get('queue_behind'), 4.),
            _clip(around.get('calls_live'), 4.), _clip(group, 5.), _clip(refused_s, 5.)]


def surroundings(states, ours, car, calls_live, s=SETTINGS):
    """What the deciding car can sense or hear around it: cars of ours and human drivers within `near_m`, the cars
    in its own lane within `queue_m` behind it, and the calls under way that it has heard of."""
    me = states[car]
    near_ours = near_humans = queue = 0
    for other, state in states.items():
        if other == car:
            continue
        if math.hypot(state['x'] - me['x'], state['y'] - me['y']) <= s['near_m']:
            if other in ours:
                near_ours += 1
            else:
                near_humans += 1
        if state.get('lane_id') == me.get('lane_id') and state.get('lane_position') is not None \
                and me.get('lane_position') is not None \
                and 0. < me['lane_position'] - state['lane_position'] <= s['queue_m']:
            queue += 1
    return dict(ours_near=near_ours, humans_near=near_humans, queue_behind=queue, calls_live=calls_live)


def scene(states, ours, merging, time_s, calls_live, helping):
    """The central critic's view of the whole scene, in `GLOBAL`'s order. Training only: no actor reads it."""
    mine = [state['speed'] for car, state in states.items() if car in ours]
    others = [state['speed'] for car, state in states.items() if car not in ours]
    return [_clip(len(mine), 16.), _clip(len(others), 16.), _clip(sum(mine) / len(mine) if mine else 0., 30.),
            _clip(min(mine) if mine else 0., 30.), _clip(merging, 8.), _clip(sum(v < 5. for v in mine), 8.),
            _clip(sum(others) / len(others) if others else 0., 30.), _clip(min(others) if others else 0., 30.),
            _clip(time_s, 100., 3.), _clip(calls_live, 4.), _clip(helping, 4.), 1.]


# --------------------------------------------------------------------------- the network, as the workers run it

def digest(weights):
    """A policy's id: the first 16 hex digits of the SHA-256 of its canonical JSON."""
    return hashlib.sha256(json.dumps(weights, sort_keys=True, separators=(',', ':')).encode()).hexdigest()[:16]


def check(weights):
    layers = weights.get('layers') or []
    if weights.get('schema') != SCHEMA or not layers:
        raise ValueError('Not a hive-mind policy')
    width = len(LOCAL)
    for layer in layers:
        if any(len(row) != width for row in layer['w']) or len(layer['b']) != len(layer['w']):
            raise ValueError('A hive-mind policy layer has the wrong shape')
        width = len(layer['w'])
    if width != 1:
        raise ValueError('A hive-mind policy ends in one logit')
    return weights


class Policy:
    """A feed-forward network with tanh hidden layers and one logit: the chance of choosing 1 (ask, or offer)."""

    def __init__(self, weights):
        self.weights = check(weights)
        self.clamp = float(weights.get('clamp', SETTINGS['clamp']))
        self.id = digest(weights)

    @classmethod
    def load(cls, path):
        return cls(json.loads(Path(path).read_text(encoding='utf-8')))

    def logit(self, x):
        if len(x) != len(LOCAL):
            raise ValueError(f'A choice has {len(LOCAL)} inputs, not {len(x)}')
        values = list(x)
        last = len(self.weights['layers']) - 1
        for index, layer in enumerate(self.weights['layers']):
            values = [sum(w * v for w, v in zip(row, values)) + b for row, b in zip(layer['w'], layer['b'])]
            if index < last:
                values = [math.tanh(v) for v in values]
        return self.clamp * math.tanh(values[0] / self.clamp)      # smooth, so training can always move it

    def prob(self, x):
        return 1. / (1. + math.exp(-self.logit(x)))


class Chooser:
    """What makes a choice for the driver, and the record of every one it made.

    `mode`: 'teacher' (the rule's own choice: with no policy this is all it can do), 'sample' (drawn from the
    policy, for training) or 'greedy' (the likelier choice, for evaluation). The draws are seeded per episode."""

    def __init__(self, policy=None, mode='teacher', seed=0, hold_s=None):
        if mode not in ('teacher', 'sample', 'greedy') or (policy is None and mode != 'teacher'):
            raise ValueError("mode: 'teacher', or 'sample' / 'greedy' with a policy")
        self.policy, self.mode, self.seed = policy, mode, int(seed)
        self.hold_s = SETTINGS['hold_s'] if hold_s is None else float(hold_s)
        self.reset()

    def reset(self):
        self.rng, self.log = random.Random(self.seed), []

    def choose(self, kind, x, g, teacher, t, car):
        """1 or 0 for this choice; appends dict(t, car, kind, x, g, teacher, action, p) to the log."""
        p = None
        if self.mode == 'teacher':
            action = int(teacher)
        else:
            p = self.policy.prob(x)
            action = int(p >= .5) if self.mode == 'greedy' else int(self.rng.random() < p)
        entry = dict(t=round(float(t), 3), car=car, kind=kind, x=[round(float(v), 5) for v in x],
                     g=[round(float(v), 5) for v in g], teacher=int(teacher), action=action,
                     p=None if p is None else round(p, 6))
        self.log.append(entry)
        return action, entry

    def report(self):
        """The episode's choices in a few numbers, for the environment's report."""
        out = dict(mode=self.mode, policy=None if self.policy is None else self.policy.id, choices=len(self.log))
        for kind in (ASK, OFFER):
            rows = [e for e in self.log if e['kind'] == kind]
            out[kind] = dict(choices=len(rows), chose_1=sum(e['action'] for e in rows),
                             teacher_1=sum(e['teacher'] for e in rows),
                             differs=sum(e['action'] != e['teacher'] for e in rows))
        return out


def export(layers, clamp=None):
    """A policy's weights as the workers read them: [(weight rows, biases)] from the first layer to the logit."""
    return check(dict(schema=SCHEMA, inputs=list(LOCAL), clamp=SETTINGS['clamp'] if clamp is None else float(clamp),
                      layers=[dict(w=[[round(float(v), 7) for v in row] for row in w],
                                   b=[round(float(v), 7) for v in b]) for w, b in layers]))
