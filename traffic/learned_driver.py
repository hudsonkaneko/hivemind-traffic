"""A learned driver for the LA loop, by imitation of the rule driver (documentation/learned-driver-goal-v01.md).

The rule driver (traffic/ramp_driver, `rule:hivemind-v20-ramp`) decides for one car at a time:
`decide(env, agent, ceiling) -> (request m/s^2, lane -1/0/1, record)`. This module puts a `Hook` in front of one
driver object's `decide` (the object's attribute, as experiments/live_merge_check._why_log does; no project file is
edited):

- the rule driver is always asked first. Its answer is the label, and its messages to the other policy cars go out
  as before: the calls between cars stay rules;
- every decision can be kept as a sample: what the network is given, the rule driver's request and lane, and which
  of the rule driver's terms set the request;
- for the cars and moments chosen, the network's request and lane are returned in place of the rule driver's. The
  environment's guard and lane-change rule then treat them as they treat the rule driver's.

**What the network is given** is the environment's own observation of the car (121 values, the actor input of
environments/highway_flow_rl_v12_env: its speed, the cars around it in its lane and the lanes beside it, the road
and its limits, the merge ahead, the ceiling the guard allows, and the last status messages of policy cars near
it), made from current positions, nothing from the future and no rule-driver value. `INPUTS` names the variants:
'plain' leaves out the car's own last acceleration and last request (fields 1 and 5), as plan v15's network did;
'full' keeps them; 'history' adds the observation of 0.5 s and 1.0 s earlier.

**What it gives:** the acceleration request, as a regression in units of 4.5 m/s^2, and the lane request as one
of three classes, masked by the observation's allowed moves (fields 30 to 32).
"""
from __future__ import annotations

import json
import random
from pathlib import Path

import numpy as np

SCHEMA = 'learned_driver_v01'
OBSERVATION = 121
SCALE = 4.5                    # m/s^2 a unit of the network's request
ALLOWED = (30, 31, 32)         # the observation's allowed lane moves: right, keep, left
LANES = (-1, 0, 1)
INPUTS = dict(plain=dict(drop=(1, 5), back=()), full=dict(drop=(), back=()),
              history=dict(drop=(), back=(5, 10)))
MIXING = dict(learner_probability=.7, segment_decisions=5)     # plan v15's DAgger mixing
EVENT_TERMS = ('ramp', 'side', 'yield_ramp', 'bound', 'ghost', 'slot', 'rear_hold', 'brake_test', 'lane_end',
               'junction')
TERMS = ('idm', 'free') + EVENT_TERMS + ('other',)


def features(observation, past, inputs='plain'):
    """The network's input for one car: its observation (some fields left out), then earlier observations.
    `past`: the car's earlier observations, newest last (the current one not among them)."""
    spec = INPUTS[inputs]
    keep = [i for i in range(OBSERVATION) if i not in spec['drop']]
    now = np.asarray(observation, np.float32)
    parts = [now[keep]]
    for back in spec['back']:
        parts.append(np.asarray(past[-back], np.float32)[keep] if len(past) >= back else now[keep])
    return np.concatenate(parts)


def input_size(inputs='plain'):
    spec = INPUTS[inputs]
    return (OBSERVATION - len(spec['drop'])) * (1 + len(spec['back']))


class Network:
    """The fitted network, run with numpy: layers of (weight, bias), ReLU between, the last gives the request
    (1 value, in units of SCALE) and the lane scores (3)."""

    def __init__(self, layers, meta):
        self.layers = [(np.asarray(w, np.float32), np.asarray(b, np.float32)) for w, b in layers]
        self.meta = dict(meta)
        self.inputs = meta['inputs']
        self.mean = np.asarray(meta['mean'], np.float32)
        self.std = np.asarray(meta['std'], np.float32)

    @classmethod
    def load(cls, path):
        data = np.load(path, allow_pickle=False)
        meta = json.loads(str(data['meta']))
        count = len([k for k in data.files if k.startswith('w')])
        return cls([(data[f'w{i}'], data[f'b{i}']) for i in range(count)], meta)

    def save(self, path):
        arrays = {}
        for i, (w, b) in enumerate(self.layers):
            arrays[f'w{i}'], arrays[f'b{i}'] = w, b
        np.savez(path, meta=json.dumps(self.meta), **arrays)

    def __call__(self, x):
        h = (np.asarray(x, np.float32) - self.mean) / self.std
        for w, b in self.layers[:-1]:
            h = np.maximum(h @ w + b, 0.)
        w, b = self.layers[-1]
        out = h @ w + b
        return out[..., 0], out[..., 1:4]

    def decide(self, x, observation):
        """(request m/s^2, lane) for one car. A lane move the observation does not allow is not asked for."""
        request, scores = self(x)
        allowed = np.asarray(observation, np.float32)[list(ALLOWED)] > .5
        allowed[1] = True
        lane = LANES[int(np.argmax(np.where(allowed, scores, -np.inf)))]
        return float(np.clip(request, -1., 1.) * SCALE), lane


def binding_term(record):
    """The name of the rule driver's term that set its request (the lowest), as one of TERMS."""
    terms = {k: v for k, v in ((record or {}).get('terms') or {}).items() if isinstance(v, (int, float))}
    if not terms:
        return 'other'
    low = min(terms, key=terms.get)
    return low if low in TERMS else 'other'


class Hook:
    """In front of one driver's `decide`. `observation_of(agent)` gives the environment's current observation of a
    car. `network` None: the rule driver drives every car (recording only). `cars`: the cars the network may
    drive (None: every car). `probability`: the share of a car's decisions the network drives, in segments of
    MIXING['segment_decisions'] (1.: all of them). `keep`: False keeps no samples."""

    def __init__(self, driver, observation_of, network=None, cars=None, probability=1., seed=0, keep=True):
        self.driver, self.observation_of = driver, observation_of
        self.network, self.cars, self.probability = network, None if cars is None else set(cars), float(probability)
        self.keep = keep
        self._teacher = driver.decide
        self._rng = random.Random(0x1ea5ed ^ int(seed))
        self._past, self._segment, self._seen = {}, {}, {}
        self.rows = dict(x=[], request=[], lane=[], term=[], car=[], t=[], driven=[], applied=[], applied_lane=[],
                         speed=[], give_way=[])
        self.driven_cars = set()
        self.count = dict(decisions=0, network=0, lane_differs=0)
        driver.decide = self.decide

    def release(self):
        self.driver.decide = self._teacher

    def forget(self, agent):
        self._past.pop(agent, None)
        self._segment.pop(agent, None)

    def _drives(self, agent):
        if self.network is None or (self.cars is not None and agent not in self.cars):
            return False
        if self.probability >= 1.:
            return True
        left, learner = self._segment.get(agent, (0, False))
        if left <= 0:
            left, learner = MIXING['segment_decisions'], self._rng.random() < self.probability
        self._segment[agent] = (left - 1, learner)
        return learner

    def decide(self, env, agent, ceiling):
        request, lane, record = self._teacher(env, agent, ceiling)
        observation = np.asarray(self.observation_of(agent), np.float32)
        if env.time - self._seen.get(agent, -1e9) > .15:   # put back on the road, or new: its past is not this trip's
            self.forget(agent)
        self._seen[agent] = env.time
        past = self._past.setdefault(agent, [])
        applied, applied_lane, driven = float(request), int(lane or 0), False
        if self._drives(agent):
            applied, applied_lane = self.network.decide(features(observation, past, self.network.inputs), observation)
            driven = True
            self.driven_cars.add(agent)
            self.count['network'] += 1
            self.count['lane_differs'] += applied_lane != int(lane or 0)
            record = dict(record or {}, learned=dict(request=round(applied, 4), lane=applied_lane,
                                                    rule_request=round(float(request), 4), rule_lane=int(lane or 0)))
        self.count['decisions'] += 1
        if self.keep:
            state = env.states.get(agent) or {}
            r = self.rows
            r['x'].append(observation)                    # the whole observation; `features` is applied at the fit
            r['request'].append(float(request))
            r['lane'].append(int(lane or 0))
            r['term'].append(TERMS.index(binding_term(record)))
            r['car'].append(int(agent.rsplit('_', 1)[-1]))
            r['t'].append(round(float(env.time), 1))
            r['driven'].append(driven)
            r['applied'].append(applied)
            r['applied_lane'].append(applied_lane)
            r['speed'].append(float(state.get('speed', 0.)))
            r['give_way'].append(state.get('lane_id') in getattr(env.graph, 'yield_entries', ()))
        past.append(observation)
        del past[:-max(INPUTS['history']['back'])]
        return applied, applied_lane, record

    def save(self, path):
        r = self.rows
        np.savez_compressed(
            path, x=np.asarray(r['x'], np.float32).reshape(-1, OBSERVATION), request=np.asarray(r['request'], np.float32),
            lane=np.asarray(r['lane'], np.int8), term=np.asarray(r['term'], np.int8),
            car=np.asarray(r['car'], np.int16), t=np.asarray(r['t'], np.float32),
            driven=np.asarray(r['driven'], bool), applied=np.asarray(r['applied'], np.float32),
            applied_lane=np.asarray(r['applied_lane'], np.int8), speed=np.asarray(r['speed'], np.float32),
            give_way=np.asarray(r['give_way'], bool))


def windows(data, inputs):
    """The fit's inputs from one run's samples: `features` for every row, a car's earlier rows as its past."""
    spec = INPUTS[inputs]
    keep = [i for i in range(OBSERVATION) if i not in spec['drop']]
    x = data['x'][:, keep]
    if not spec['back']:
        return x
    car, t = data['car'], data['t']
    order = np.lexsort((t, car))
    parts = [x]
    for back in spec['back']:
        earlier = np.arange(len(x))
        position = np.empty(len(x), np.int64)
        position[order] = np.arange(len(x))
        source = position - back
        ok = source >= 0
        candidate = order[np.clip(source, 0, len(x) - 1)]
        # the same car, and that many decisions earlier (a car put back on the road starts afresh)
        ok &= (car[candidate] == car) & (np.abs(t - t[candidate] - back * .1) < .051)
        earlier = np.where(ok, candidate, earlier)
        parts.append(x[earlier])
    return np.concatenate(parts, axis=1)


def weights(data, event=5.):
    """A sample's weight in the fit: `event` for a merge moment (a term of the merge set the rule driver's request,
    a lane move was asked, or the car was on a give-way lane), 1 otherwise."""
    terms = np.array([name in EVENT_TERMS for name in TERMS])
    is_event = terms[data['term']] | (data['lane'] != 0) | data['give_way']
    return np.where(is_event, float(event), 1.).astype(np.float32), is_event


def fit(files, out, inputs='plain', hidden=(256, 256), epochs=30, batch=1024, rate=1e-3, seed=0, event=5.,
        lane_weight=1., log=print):
    """Fit a network from random weights to the rule driver's requests in the sample files. Plain PyTorch, CPU,
    one thread, deterministic for a seed. Loss: Huber on the request (units of SCALE) plus cross-entropy on the lane,
    each sample weighted by `weights`."""
    import torch
    torch.manual_seed(seed)
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    xs, ys, ls, ws = [], [], [], []
    for path in files:
        data = np.load(path)
        xs.append(windows(data, inputs))
        ys.append(np.clip(data['request'] / SCALE, -1., 1.))
        ls.append(data['lane'].astype(np.int64) + 1)
        ws.append(weights(data, event)[0])
    x, y, lane, w = (np.concatenate(a) for a in (xs, ys, ls, ws))
    mean, std = x.mean(0), x.std(0)
    std = np.where(std < 1e-6, 1., std).astype(np.float32)
    sizes = (x.shape[1],) + tuple(hidden)
    layers = []
    for a, b in zip(sizes[:-1], sizes[1:]):
        layers += [torch.nn.Linear(a, b), torch.nn.ReLU()]
    model = torch.nn.Sequential(*layers, torch.nn.Linear(sizes[-1], 4))
    opt = torch.optim.AdamW(model.parameters(), lr=rate)
    tx = torch.tensor((x - mean) / std, dtype=torch.float32)
    ty, tl, tw = torch.tensor(y, dtype=torch.float32), torch.tensor(lane), torch.tensor(w)
    generator = torch.Generator().manual_seed(seed)
    huber = torch.nn.HuberLoss(reduction='none', delta=.1)
    steps_total = epochs * ((len(tx) + batch - 1) // batch)
    schedule = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=rate, total_steps=max(steps_total, 1))
    for epoch in range(epochs):
        order = torch.randperm(len(tx), generator=generator)
        total = 0.
        for i in range(0, len(tx), batch):
            pick = order[i:i + batch]
            out_ = model(tx[pick])
            loss = (tw[pick] * (huber(out_[:, 0], ty[pick])
                                + lane_weight * torch.nn.functional.cross_entropy(out_[:, 1:], tl[pick],
                                                                                  reduction='none'))).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            schedule.step()
            total += float(loss.detach()) * len(pick)
        if epoch in (0, epochs - 1) or (epoch + 1) % 10 == 0:
            log(f'  epoch {epoch + 1}: loss {total / len(tx):.5f}')
    linear = [m for m in model if isinstance(m, torch.nn.Linear)]
    meta = dict(schema=SCHEMA, inputs=inputs, hidden=list(hidden), epochs=epochs, batch=batch, rate=rate, seed=seed,
                event_weight=event, lane_weight=lane_weight, samples=int(len(x)), files=[str(f) for f in files],
                mean=mean.tolist(), std=std.tolist())
    network = Network([(m.weight.detach().numpy().T.copy(), m.bias.detach().numpy().copy()) for m in linear], meta)
    if out is not None:
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        network.save(out)
    return network


def score(network, files):
    """How well a network repeats the rule driver's answers on sample files (no driving): the share of the
    request's variance it explains, its mean absolute error in m/s^2, for all samples and for merge moments, and
    the lane answers it gets right among those where the rule driver asked for a move."""
    out = {}
    request, predicted, lane, lane_predicted, event = [], [], [], [], []
    for path in files:
        data = np.load(path)
        p, scores = network(windows(data, network.inputs))
        allowed = data['x'][:, list(ALLOWED)] > .5
        allowed[:, 1] = True
        request.append(data['request'])
        predicted.append(np.clip(p, -1., 1.) * SCALE)
        lane.append(data['lane'])
        lane_predicted.append(np.array(LANES)[np.argmax(np.where(allowed, scores, -np.inf), axis=1)])
        event.append(weights(data)[1])
    request, predicted, lane, lane_predicted, event = (np.concatenate(a) for a in
                                                       (request, predicted, lane, lane_predicted, event))
    for name, pick in (('all', np.ones(len(request), bool)), ('merge_moments', event), ('other', ~event)):
        if pick.sum() < 2:
            continue
        r, p = request[pick], predicted[pick]
        out[name] = dict(samples=int(pick.sum()), explained=round(float(1. - ((r - p) ** 2).mean() / max(r.var(), 1e-9)), 4),
                         mean_abs_error_m_s2=round(float(np.abs(r - p).mean()), 4),
                         share_within_0p25=round(float((np.abs(r - p) <= .25).mean()), 4))
    moves = lane != 0
    out['lane'] = dict(moves_asked=int(moves.sum()),
                       moves_matched=int((lane_predicted[moves] == lane[moves]).sum()),
                       moves_added=int((lane_predicted[~moves] != 0).sum()))
    return out
