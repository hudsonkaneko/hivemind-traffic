"""Hive-mind MAPPO plan v01, Phase 3: a policy fitted offline to the training step's exploration data.

**This is not MAPPO.** The training step (experiments/hivemind_train.py, step p3-03) left three policies whose
likelier choice is the rules' everywhere. Its episodes, though, are a randomised trial: every choice that differs
from the rules was drawn at random (about one in seven), and an episode in which nothing differs returns exactly 0.
Looked at one difference at a time, some kinds of difference paid on average and some cost
(documentation/evidence/hivemind-train/p3-03/single-difference-trials.json). PPO did not pick that up: nearly three
quarters of the differing choices sit in episodes with two or more of them, each was credited with the whole
episode's return, and those episodes went worse than the rules on average.

This module uses the same episodes differently, with no simulation:
1. **An additive model of what a difference is worth.** An episode's return (its score less the rule driver's on
   the same row, in seconds) is modelled as the sum, over its choices that differ from the rules, of f(the
   choice's inputs). f is a small network fitted by least squares (Huber) on every training episode, so an episode
   with several differences shares its return among them instead of giving each the whole of it. One training row
   in five is held back to stop the fit early and to measure it.
2. **The rules, changed only where the model is confident.** A choice is flipped from the rules' where f says the
   flip is worth more than `margin_s`. Only choices where the rules say yes are considered (the rules said no 15
   times in 1,307, and the data hold one clean trial of flipping such a choice).
3. **A policy network fitted to those choices** (experiments/hivemind_train.fit_bc on the changed labels), in the
   format the workers run, published to the registry. Its likelier choice is what is evaluated.

The validation rows and the held-out rows are not used here. Whether the policy is any good is for the validation
step to say.

Usage (with .venv-traffic's Python, from this worktree):
    python -m experiments.hivemind_offline p3-03
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_benchmark as B   # noqa: E402
from experiments import hivemind_train as T       # noqa: E402
from experiments import v15_runner as R           # noqa: E402

SCHEMA = 'hivemind_offline_v01'
SETTINGS = dict(hidden=16, epochs=3000, lr=3e-3, weight_decay=1e-3, huber_s=5., patience=200, hold_out_every=5,
                margin_s=.5, seed=1)


def collect(step):
    """Every episode of a training step, graded: [dict(driver, row, score, gate, events, trip_s, crawl_s,
    choices)]. Graded once by the trainer's grading processes and kept in the step's folder."""
    out = T.out_dir(step)
    cache = out / 'episodes-graded.json'
    if cache.is_file():
        return json.loads(cache.read_text(encoding='utf-8'))
    from concurrent.futures import ProcessPoolExecutor
    built = B._built_rows()
    records = B._records(out)
    tasks = [dict(row_set=row_set, row=row, driver=driver) for (driver, row_set, row) in records if row_set == T.TRAIN]
    with ProcessPoolExecutor(max_workers=T.GRADERS, initializer=T._grader_start, initargs=(B.PRIORITY,)) as graders:
        graded = T.grade_batch(graders, out, tasks, built, records)
    episodes = [dict(driver=driver, row=row, score=g['score'], gate=g['gate'], events=g['events'], trip_s=g['trip_s'],
                     crawl_s=g['crawl_s'], choices=g['choices']) for (driver, row), g in graded.items()]
    cache.write_text(json.dumps(episodes), encoding='utf-8')
    return episodes


def trials(episodes, rule):
    """[dict(row, ret, flips)] with `flips` the inputs of each choice that differs from the rules where the rules
    said yes, and `other` the number of differing choices where the rules said no (left out of the model)."""
    out = []
    for e in episodes:
        differing = [c for c in e['choices'] if c['action'] != c['teacher']]
        out.append(dict(row=e['row'], ret=e['score'] - rule[e['row']]['score'],
                        flips=[c['x'] for c in differing if c['teacher'] == 1],
                        other=sum(c['teacher'] == 0 for c in differing)))
    return out


def fit_effect(data, settings=SETTINGS):
    """The additive model f: (net, report). `data`: `trials` output. Episodes with a differing choice where the
    rules said no are left out; episodes with no difference return 0 and tell the fit nothing."""
    import torch
    from traffic import hivemind_policy as POL
    s = settings
    used = [d for d in data if d['flips'] and not d['other']]
    held = [d for d in used if d['row'] % s['hold_out_every'] == 0]
    train = [d for d in used if d['row'] % s['hold_out_every'] != 0]

    def tensors(group):
        x = torch.tensor([x for d in group for x in d['flips']], dtype=torch.float64)
        index = torch.tensor([i for i, d in enumerate(group) for _ in d['flips']])
        target = torch.tensor([d['ret'] for d in group], dtype=torch.float64)
        return x, index, target

    net = T.make_net(s['seed'], len(POL.LOCAL), (s['hidden'],))
    optimizer = torch.optim.Adam(net.parameters(), lr=s['lr'], weight_decay=s['weight_decay'])
    huber = torch.nn.HuberLoss(delta=s['huber_s'])

    def predict(x, index, n):
        return torch.zeros(n, dtype=torch.float64).index_add(0, index, net(x))

    xt, it, yt = tensors(train)
    xh, ih, yh = tensors(held)
    best, best_state, since = None, None, 0
    for epoch in range(s['epochs']):
        optimizer.zero_grad()
        loss = huber(predict(xt, it, len(train)), yt)
        loss.backward()
        optimizer.step()
        with torch.no_grad():
            held_loss = float(huber(predict(xh, ih, len(held)), yh))
        if best is None or held_loss < best - 1e-6:
            best, best_state, since = held_loss, {k: v.clone() for k, v in net.state_dict().items()}, 0
        else:
            since += 1
            if since >= s['patience']:
                break
    net.load_state_dict(best_state)
    with torch.no_grad():
        zero = float(huber(torch.zeros_like(yh), yh))
        single = [d for d in held if len(d['flips']) == 1]
        values = [float(net(torch.tensor([d['flips'][0]], dtype=torch.float64))[0]) for d in single]
        changed = [(v, d['ret']) for v, d in zip(values, single) if abs(d['ret']) > 1e-9]
        chosen = [d['ret'] for v, d in zip(values, single) if v > s['margin_s']]
    report = dict(episodes=len(used), training=len(train), held_back=len(held), epochs=epoch + 1,
                  held_back_loss=round(best, 4), held_back_loss_predicting_0=round(zero, 4),
                  held_back_single_trials=len(single),
                  sign_right_where_it_changed=None if not changed else round(
                      sum((v > 0) == (r > 0) for v, r in changed) / len(changed), 3),
                  held_back_single_trials_it_would_flip=len(chosen),
                  their_mean_return_s=None if not chosen else round(statistics.fmean(chosen), 3),
                  all_single_trials_mean_return_s=None if not single else round(
                      statistics.fmean(d['ret'] for d in single), 3))
    return net, report


def improved(samples, effect, margin_s):
    """[dict(x, teacher)] with the rules' choice flipped where the rules said yes and the model says the flip is
    worth more than `margin_s`; and how many were flipped, by kind."""
    import torch
    with torch.no_grad():
        worth = effect(torch.tensor([s['x'] for s in samples], dtype=torch.float64)).tolist()
    out, flipped = [], dict(ask=0, offer=0)
    for s, w in zip(samples, worth):
        flip = s['teacher'] == 1 and w > margin_s
        flipped[s['kind']] += flip
        out.append(dict(x=s['x'], kind=s['kind'], teacher=0 if flip else s['teacher'], rules=s['teacher'],
                        worth_s=round(w, 3)))
    return out, flipped


def run(step, settings=SETTINGS):
    """Fit the model and the policy from a training step's episodes; publish the policy; write the evidence."""
    from experiments import hivemind_pool as H
    bc = json.loads(T.bc_path().read_text(encoding='utf-8'))
    rule = {int(row): r for row, r in bc['rule'].items()}
    episodes = collect(step)
    data = trials(episodes, rule)
    effect, report = fit_effect(data, settings)
    seen, samples = set(), []
    for e in episodes:                                  # every distinct choice the training step met
        for c in e['choices']:
            key = (c['kind'], tuple(c['x']))
            if key not in seen:
                seen.add(key)
                samples.append(dict(x=c['x'], kind=c['kind'], teacher=c['teacher']))
    labels, flipped = improved(samples, effect, settings['margin_s'])
    saved = dict(T.BC)
    T.BC.update(soft=.02)                               # a policy to be run by its likelier choice: near-hard targets
    try:
        net, fit = T.fit_bc(labels, settings['seed'])
    finally:
        T.BC.clear()
        T.BC.update(saved)
    weights = T.export(net)
    B.REGISTRY.mkdir(parents=True, exist_ok=True)
    digest = H.publish(B.REGISTRY, weights)
    result = dict(schema=SCHEMA, step=step, settings=settings, effect_model=report,
                  choices=dict(distinct=len(samples), rules_yes=sum(s['teacher'] == 1 for s in samples),
                               flipped_to_no=flipped),
                  policy=dict(digest=digest, driver=H.greedy(digest), fit=fit),
                  note='Fitted offline to the training step\'s episodes; not MAPPO. No validation or held-out row '
                       'was used.')
    R._write(T.OUT_ROOT / f'offline-{step}.json', R.dumps(result))
    R._write(T.EVIDENCE / step / 'offline-policy.json', R.dumps(result))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('step', help='the training step whose episodes are used')
    args = parser.parse_args(argv)
    print(json.dumps(run(args.step), indent=1))


if __name__ == '__main__':
    main()
