"""The learned go decision (traffic/learned_go_driver.py): samples from exploration steps, and the fitted policy.

The user, December 6, 2026: "option 2" (a learned search on top of expert v12 with a safety supervisor, trained on
fresh seeds). Exploration runs as benchmark steps (ledger phase hivemind-16, prefix lg-) on la-sections-train-01;
nothing here simulates.

**A sample is one ramp car's decision, credited with that car's own outcome** (the MAPPO track's lesson: an episode's
return shared by all its choices sent credit to the wrong ones):
- a car that went gives one `go` sample: the features at the decision it went;
- a car that never went gives `v12` samples: the features at each decision where a go was allowed, each weighted
  1/n so the car counts once;
- a car whose go was aborted, or that went after decisions where it could have, gives no `v12` samples (its later
  outcome is not v12's).
A sample's outcome is good when the car and our cars that were behind it at that decision (`behind`) all pass:
- the car's own merge quality under option-1 grading (experiments/v16_regrade, as the benchmark grades a row);
- its per-car route checks (headway, time to collision, jerk, interventions; experiments/v15_regrade.gates);
- no collision of its own (named in SUMO's log);
- and, for a `go` sample, no collision or emergency braking by any car within `EVENT_S` of its go.

**The fit.** Two small networks (one hidden layer) with the logistic loss: the chance of a good outcome if the car
goes now (`go`), and if v12 decides from here (`v12`). Inputs are standardised. Seeds are split into five folds; the
held-out folds' log loss and the policy's predicted effect are reported. The model is written to
traffic/models/learned_go_<round>.json, which the driver `rule:expert-v12-learngo-<round>` reads.

Usage:
    python -m experiments.learned_go_train samples STEP [STEP ...]     # writes outputs/hivemind-mappo/learned-go/
    python -m experiments.learned_go_train fit ROUND STEP [STEP ...]   # writes the model and a fit report
"""
from __future__ import annotations

import argparse
import json
import math
import random
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import learned_go_driver as LG     # noqa: E402

OUT = ROOT / 'outputs/hivemind-mappo/learned-go'
STEPS = ROOT / 'outputs/hivemind-mappo/benchmark'
EVENT_S = 10.
FIT = dict(hidden=32, epochs=400, lr=3e-3, weight_decay=1e-3, folds=5, seed=0)
COLLISION = re.compile(r"Vehicle '([^']+)'; (?:junction |lane |)collision with vehicle '([^']+)'.*?time=(\d+(?:\.\d+)?)")
EMERGENCY = re.compile(r"Vehicle '([^']+)' performs emergency braking.*?time=(\d+(?:\.\d+)?)")


def sumo_events(directory):
    """(collisions [(a, b, time)], emergencies [(car, time)]) from an episode's SUMO log."""
    collisions, emergencies = [], []
    for log in Path(directory).glob('episode-*/sumo-errors.log'):
        for line in log.read_text(encoding='utf-8', errors='replace').splitlines():
            m = COLLISION.search(line)
            if m:
                collisions.append((m.group(1), m.group(2), float(m.group(3))))
                continue
            m = EMERGENCY.search(line)
            if m:
                emergencies.append((m.group(1), float(m.group(2))))
    return collisions, emergencies


def car_results(directory):
    """{car: True if it passes its own merge quality and route checks and had no collision}."""
    from experiments import v15_regrade as G
    from experiments import v16_regrade as G16
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    steps = G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)
    quality = G.episode_quality(steps, report, G.RULES)
    route = G.gates()(report).get('per_car') or {}
    collisions, _ = sumo_events(directory)
    crashed = {c for a, b, _ in collisions for c in (a, b)}
    cars = set(quality) | set(route)
    return {car: bool((quality.get(car) or {}).get('qualified', True) and (route.get(car) or {}).get('passed', True)
                      and car not in crashed) for car in cars}


def episode_samples(directory, seed, case):
    """The go and v12 samples of one episode (see the module text)."""
    directory = Path(directory)
    decisions = {}
    for path in directory.glob('episode-*/expert.jsonl'):
        for line in path.read_text(encoding='utf-8').splitlines():
            x = json.loads(line)
            note = (x.get('junction') or {}).get('learngo')
            if note:
                decisions.setdefault(x['agent'], []).append((x['t'], note))
    if not decisions:
        return []
    results = car_results(directory)
    collisions, emergencies = sumo_events(directory)
    events = [t for *_, t in collisions] + [t for _, t in emergencies]

    def good(car, behind):
        return results.get(car, True) and all(results.get(b, True) for b in behind)

    out = []
    for car, seq in decisions.items():
        went = next(((t, n) for t, n in seq if n.get('went')), None)
        if went is not None:
            t, n = went
            clean = (not any(abs(e - t) <= EVENT_S for e in events)
                     and not any(car in (x, y) and when >= t for x, y, when in collisions))
            out.append(dict(kind='go', car=car, seed=seed, case=case, t=t, x=n['x'], weight=1.,
                            good=bool(good(car, n.get('behind') or []) and clean)))
            continue
        if any(n.get('aborted') for _, n in seq):
            continue
        allowed = [(t, n) for t, n in seq if n['allowed']]
        for t, n in allowed:
            out.append(dict(kind='v12', car=car, seed=seed, case=case, t=t, x=n['x'], weight=1. / len(allowed),
                            good=bool(good(car, n.get('behind') or []))))
    return out


def step_samples(step):
    """Every sample of a benchmark step (its results.jsonl and episodes)."""
    out_dir = STEPS / step
    samples = []
    for line in (out_dir / 'results.jsonl').read_text(encoding='utf-8').splitlines():
        record = json.loads(line)
        f = record['fields']
        if f.get('driver') != LG.EXPLORE and not str(f.get('driver')).startswith(LG.LEARNED_PREFIX):
            continue
        samples += episode_samples(out_dir / 'episodes' / record['key'][:16] / 'first', f.get('seed'), f.get('case'))
    return samples


def load_samples(steps):
    out = []
    for step in steps:
        path = OUT / f'samples-{step}.jsonl'
        if not path.exists():
            raise FileNotFoundError(f'{path}: run `samples {step}` first')
        out += [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]
    return out


# --------------------------------------------------------------------------- the fit

def _matrix(samples):
    return [[s['x'][k] for k in LG.FEATURES] for s in samples]


def _fit_head(X, y, w, s=FIT):
    import torch
    torch.manual_seed(s['seed'])
    net = torch.nn.Sequential(torch.nn.Linear(len(X[0]), s['hidden']), torch.nn.ReLU(), torch.nn.Linear(s['hidden'], 1))
    opt = torch.optim.Adam(net.parameters(), lr=s['lr'], weight_decay=s['weight_decay'])
    Xt, yt, wt = torch.tensor(X, dtype=torch.float32), torch.tensor(y, dtype=torch.float32), torch.tensor(
        w, dtype=torch.float32)
    loss_fn = torch.nn.BCEWithLogitsLoss(reduction='none')
    for _ in range(s['epochs']):
        opt.zero_grad()
        loss = (loss_fn(net(Xt).squeeze(1), yt) * wt).sum() / wt.sum()
        loss.backward()
        opt.step()
    return net


def _layers(net):
    return [[lin.weight.detach().tolist(), lin.bias.detach().tolist()] for lin in (net[0], net[2])]


def _standard(samples):
    X = _matrix(samples)
    mean = [sum(col) / len(col) for col in zip(*X)]
    std = [max(1e-3, math.sqrt(sum((v - m) ** 2 for v in col) / len(col))) for col, m in zip(zip(*X), mean)]
    return mean, std


def _scaled(samples, mean, std):
    return [[(v - m) / s for v, m, s in zip(row, mean, std)] for row in _matrix(samples)]


def _logloss(net, X, y, w):
    import torch
    with torch.no_grad():
        p = torch.sigmoid(net(torch.tensor(X, dtype=torch.float32)).squeeze(1)).tolist()
    total = sum(wi * -(yi * math.log(max(pi, 1e-6)) + (1 - yi) * math.log(max(1 - pi, 1e-6)))
                for pi, yi, wi in zip(p, y, w))
    return total / max(sum(w), 1e-9), p


def fit(round_name, steps, s=FIT):
    """Fit both heads on every sample of `steps`, after a five-fold check by seed; write the model and a report."""
    samples = load_samples(steps)
    go = [x for x in samples if x['kind'] == 'go']
    base = [x for x in samples if x['kind'] == 'v12']
    if len(go) < 50 or len(base) < 50:
        raise ValueError(f'Too few samples to fit: {len(go)} go, {len(base)} v12')
    mean, std = _standard(go + base)
    seeds = sorted({x['seed'] for x in samples})
    rng = random.Random(s['seed'])
    rng.shuffle(seeds)
    fold_of = {seed: i % s['folds'] for i, seed in enumerate(seeds)}
    folds = []
    for k in range(s['folds']):
        row = {}
        for name, data in (('go', go), ('v12', base)):
            train = [x for x in data if fold_of[x['seed']] != k]
            test = [x for x in data if fold_of[x['seed']] == k]
            net = _fit_head(_scaled(train, mean, std), [float(x['good']) for x in train], [x['weight'] for x in train],
                            s)
            loss, _ = _logloss(net, _scaled(test, mean, std), [float(x['good']) for x in test],
                               [x['weight'] for x in test])
            prior = sum(x['weight'] * x['good'] for x in train) / sum(x['weight'] for x in train)
            base_loss = sum(x['weight'] * -(x['good'] * math.log(prior) + (1 - x['good']) * math.log(1 - prior))
                            for x in test) / max(sum(x['weight'] for x in test), 1e-9)
            row[name] = dict(test_logloss=round(loss, 4), prior_logloss=round(base_loss, 4), test_samples=len(test))
        folds.append(row)
    heads = {name: _fit_head(_scaled(data, mean, std), [float(x['good']) for x in data], [x['weight'] for x in data], s)
             for name, data in (('go', go), ('v12', base))}
    model = dict(schema='learned_go_model_v01', round=round_name, steps=list(steps), features=list(LG.FEATURES),
                 mean=mean, std=std, go=_layers(heads['go']), v12=_layers(heads['v12']), fit=dict(s),
                 samples=dict(go=len(go), v12=len(base), go_good=sum(x['good'] for x in go),
                              v12_cars=round(sum(x['weight'] for x in base), 1),
                              v12_good=round(sum(x['weight'] * x['good'] for x in base), 1)))
    LG.MODELS.mkdir(parents=True, exist_ok=True)
    path = LG.MODELS / f'learned_go_{round_name}.json'
    path.write_text(json.dumps(model, separators=(',', ':')), encoding='utf-8')
    # what the fitted policy would do at the allowed decisions of the cars that never went
    chooser = LG.Model(path)
    would = [x for x in base if (lambda p: p[0] - p[1] > LG.SETTINGS['delta'])(chooser.chances(x['x']))]
    report = dict(model=str(path.relative_to(ROOT)), samples=model['samples'], folds=folds,
                  v12_decisions_where_policy_goes=len(would), v12_decisions=len(base),
                  v12_cars_where_policy_goes=len({(x['seed'], x['case'], x['car']) for x in would}))
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f'fit-{round_name}.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('samples')
    p.add_argument('steps', nargs='+')
    p = sub.add_parser('fit')
    p.add_argument('round')
    p.add_argument('steps', nargs='+')
    args = parser.parse_args(argv)
    if args.command == 'samples':
        OUT.mkdir(parents=True, exist_ok=True)
        for step in args.steps:
            samples = step_samples(step)
            (OUT / f'samples-{step}.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in samples),
                                                       encoding='utf-8')
            go = [x for x in samples if x['kind'] == 'go']
            base = [x for x in samples if x['kind'] == 'v12']
            print(step, 'go', len(go), 'good', sum(x['good'] for x in go), '| v12 cars',
                  round(sum(x['weight'] for x in base), 1), 'good', round(sum(x['weight'] * x['good'] for x in base), 1))
    else:
        print(json.dumps(fit(args.round, args.steps), indent=1))


if __name__ == '__main__':
    main()
