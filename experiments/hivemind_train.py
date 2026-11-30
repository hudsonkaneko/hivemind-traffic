"""Hive-mind MAPPO plan v01, Phase 3: imitation, then MAPPO anchored to the rules, for the two choices inside a call.

What is learned is in traffic/hivemind_policy.py: when a car asks for room, and when a car agrees to give it. One
small network makes both choices for every car of ours (a shared actor). Everything else is the rule driver
rule:hivemind-v04.

The steps, in order:
1. **Teach** (a benchmark step, `python -m experiments.hivemind_benchmark resolve|run p3-01` with driver
   `rule:hivemind-pol-teach` on `hivemind-train`): the rule driver runs every training row once and records each
   choice it makes. Its trace equals rule:hivemind-v04's.
2. **Imitate** (`bc`, no simulation): one network per training seed is fitted to the rules' choices. It is the
   starting point and the anchor. The rule driver's score on each training row is kept as that row's baseline.
3. **Train** (`resolve` / `run`, a charged step on ledger phase `hivemind-3`): PPO with a central critic, for each
   seed. Each iteration every seed's policy drives a batch of training rows with its choices drawn at random; an
   episode's return is its score less the rule driver's on the same row. A term that fades slowly (KL to the
   imitation policy) keeps the policy near the rules. The settings follow the MAPPO paper's advice as the plan
   lists it: normalised value targets, at most 10 passes over a batch with no mini-batches, a clip under 0.2.

   **How a choice gets its credit.** The simulation is deterministic, so an episode in which every choice is the
   rules' returns exactly 0, and a return other than 0 is the work of the choices that differed. The advantage of
   a choice is therefore counted against the rule's choice at the same moment:
   - a choice that is the rules' has advantage 0 by definition, so it is never blamed or praised for a different
     choice made somewhere else in the episode;
   - a choice that differs has the episode's return less the central critic's value. The critic sees the choice's
     inputs and the whole scene (`GLOBAL`), in training only, and is fitted on the choices that followed the
     rules: it estimates what the episode returns when the rule is followed here, which is the effect of the
     other different choices in the same episode.
   The first version used the usual advantage (return less value, for every choice). Replayed offline on the
   rehearsal's batches (step p3-02) it lowered the chance of the rules' choice wherever an episode went badly,
   whichever choice had caused it: about six of every seven choices in a batch follow the rules.
4. **Compare** (a benchmark step on `hivemind-val`): each seed's policy, taking its likelier choice every time,
   against the rule driver and expert v12 on rows no policy was trained on.

An episode's score, in seconds (higher is better; the weights are this module's own, see `REWARD`):
    -(mean over our cars of the time of their last decision)
    - 0.5 x (mean over our cars of their seconds below 5 m/s before merging)
    - 10 if the row fails its gates under option-1 grading
    - 10 per cut-in or emergency-braking event, 50 per collision.
An episode that ends in a collision counts every car's trip as the row's whole horizon.

The comparisons the plan asks for (no messages, status messages only, status plus calls) are made on the validation
rows with drivers that already exist: expert v12 (no message used), rule:hivemind-v04-notice (only the commit a
car announces is used) and rule:hivemind-v04 (calls), beside the learned policies (calls, learned choices). With
only the choices inside a call learned, there is nothing to train in the first two.

Nothing here touches a held-out row. Checkpoints and policy weights stay under outputs/ (not in Git); the evidence
folder keeps the training log and each policy's digest.
"""
from __future__ import annotations

import argparse
import json
import random
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_benchmark as B   # noqa: E402
from experiments import v15_runner as R           # noqa: E402

SCHEMA = 'hivemind_train_v01'
PHASE = 'hivemind-3'
OUT_ROOT = ROOT / 'outputs/hivemind-mappo/train'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-train'
TRAIN = B.TRAIN
REWARD = dict(crawl=.5, gate=10., cut_in=10., emergency=10., collision=50.)
# The rules' two answers are far from equally common (in the teach step 15 of 1,307 choices were "decline"), so
# each answer's samples weigh the same in the imitation loss. A first fit without that agreed on 98.9%: it had
# learned to say yes to everything.
# The targets are soft: 0.85 where the rules say yes and 0.15 where they say no. Fitted to hard targets the
# squashed logit sat at its limit, where its slope is zero, and the rehearsal (step p3-02) showed what that does:
# an update changed the chance of a choice by 0.00004. At 0.85 the slope is a quarter of its largest, the likelier
# choice is still the rules' every time, and a sampled policy departs from the rules about one time in seven.
BC = dict(epochs=1500, lr=1e-2, weight_decay=0., balanced=True, soft=.15)
GRADERS = 12                        # processes that grade a batch's episodes while the simulation workers idle
# No entropy bonus and no batch-by-batch rescaling of advantages: most training episodes return exactly 0 (the
# policy chose as the rules do, or its different choice changed nothing), and with either of those a batch of
# zeros still moved the policy (the rehearsal's data, replayed offline). The critic starts at 0 for the same
# reason. Exploration comes from the squash, which keeps both choices at 12% or more.
PPO = dict(seeds=(1, 2, 3), iterations=30, episodes=32, epochs=10, clip=.15, lr=3e-3, value_lr=1e-2,
           value_epochs=30, entropy=0., anchor=1., anchor_decay=.97, canary_every=10, failures_allowed=2,
           advantage_limit=5.)
KEEP_FOR_COMPARISON_S = 800.        # of the phase's time, left unreserved for the validation step
AUTHORIZATION = B.AUTHORIZATION
SOURCES = B.SOURCES + ('experiments/hivemind_train.py',)


# --------------------------------------------------------------------------- an episode's score and choices

def read_choices(directory):
    """Every choice an episode recorded (traffic/hivemind_driver._choose), in order."""
    out = []
    for path in sorted(Path(directory).glob('episode-*/hive-choices.jsonl')):
        with open(path, encoding='utf-8') as handle:
            out += [json.loads(line) for line in handle if line.strip()]
    return out


def score(movement, events, gate_passed, horizon_s):
    """An episode's score in seconds (see the module text), or None if no car of ours left a record."""
    cars = list(movement.values())
    if not cars:
        return None
    crashed = bool(events.get('collisions'))
    trip = sum(horizon_s if crashed else c['last_t'] for c in cars) / len(cars)
    crawl = sum(c['below_5_s'] for c in cars) / len(cars)
    w = REWARD
    return -(trip + w['crawl'] * crawl + w['gate'] * (not gate_passed) + w['cut_in'] * events.get('cut_ins', 0)
             + w['emergency'] * (events.get('emergencies', 0) + events.get('controlled_emergencies', 0))
             + w['collision'] * events.get('collisions', 0))


def grade_one(job):
    """One episode's grade, from its folder alone (a job for a grading process): what `grade` gives a row.
    `job`: dict(directory, case, events, horizon_s, decisions)."""
    from experiments import hivemind_check as K
    from experiments import v15_regrade as G
    from experiments import v16_regrade as G16
    directory = Path(job['directory'])
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    steps = G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)        # experiments/v16_benchmark.grade_records
    verdict = G.verdict(report, G.episode_quality(steps, report, G.RULES))  # with added_rule and wide: option 1
    verdict, _ = G16.waive_unreachable_pass(verdict, job['case'], directory, report)
    movement = K.movement(directory)
    cars = max(1, len(movement))
    gate = bool(verdict['passed'])
    return dict(score=score(movement, job['events'], gate, job['horizon_s']), gate=gate,
                events={k: v for k, v in job['events'].items() if v}, decisions=job['decisions'],
                trip_s=round(sum(c['last_t'] for c in movement.values()) / cars, 3),
                crawl_s=round(sum(c['below_5_s'] for c in movement.values()) / cars, 3),
                choices=read_choices(directory))


def grade_batch(graders, out, tasks, built, records):
    """{(driver, row): grade} of a training batch's tasks, graded by the `graders` processes."""
    jobs, slots = [], []
    for t in tasks:
        record = records[(t['driver'], t['row_set'], t['row'])]
        slots.append((t['driver'], t['row']))
        jobs.append(dict(directory=str(B._episode(out, record)), case=record['fields']['case'],
                         events=dict(record['events']), decisions=record['decisions'],
                         horizon_s=built[t['row_set']][t['row']]['horizon_steps'] * .1))
    return dict(zip(slots, graders.map(grade_one, jobs, chunksize=2)))


def _grader_start(priority):
    from experiments import v15_pool as P
    P.set_priority(priority)


def grade(out, driver, row_set, built, records=None):
    """{row: dict(score, gate, events, decisions, trip_s, crawl_s, choices)} for a driver's rows in a pool folder:
    the gates under option-1 grading, the movement and the recorded choices of each episode."""
    from experiments import hivemind_check as K
    from experiments import v16_benchmark as V16
    graded = V16.grade_records(out, driver, row_set, added_rule=True, wide=True)
    records = records or B._records(out)
    rows = {}
    for row, g in graded.items():
        directory = B._episode(out, records[(driver, row_set, row)])
        movement = K.movement(directory)
        events = dict(records[(driver, row_set, row)]['events'])
        horizon = built[row_set][row]['horizon_steps'] * .1
        cars = max(1, len(movement))
        rows[row] = dict(score=score(movement, events, g['rebaselined'], horizon), gate=bool(g['rebaselined']),
                         events={k: v for k, v in events.items() if v}, decisions=g['decisions'],
                         trip_s=round(sum(c['last_t'] for c in movement.values()) / cars, 3),
                         crawl_s=round(sum(c['below_5_s'] for c in movement.values()) / cars, 3),
                         choices=read_choices(directory))
    return rows


# --------------------------------------------------------------------------- the networks (the learner's side)

def _torch():
    import torch
    return torch


def make_net(seed, inputs, hidden, clamp=None):
    """The actor (clamp set: its logit is squashed as the workers squash it) or the critic (clamp None)."""
    torch = _torch()
    generator = torch.Generator().manual_seed(int(seed))
    layers, width = [], inputs
    for size in tuple(hidden) + (1,):
        linear = torch.nn.Linear(width, size)
        with torch.no_grad():
            bound = 1. / max(1, width) ** .5
            linear.weight.copy_((torch.rand(size, width, generator=generator) * 2. - 1.) * bound)
            linear.bias.copy_((torch.rand(size, generator=generator) * 2. - 1.) * bound)
        layers += [linear, torch.nn.Tanh()]
        width = size
    if clamp is None:                                    # the critic's value starts at 0 everywhere
        with torch.no_grad():
            layers[-2].weight.zero_()
            layers[-2].bias.zero_()
    body = torch.nn.Sequential(*layers[:-1])

    class Net(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.body, self.clamp = body, clamp

        def forward(self, x):
            raw = self.body(x).squeeze(-1)
            return raw if self.clamp is None else self.clamp * torch.tanh(raw / self.clamp)
    return Net().double()


def actor_optimizer(net, lr=None):
    """The actor's optimizer. Adam divides a gradient by its own recent size, so with the usual eps of 1e-8 it
    turned gradients at rounding level (the anchor's, at a policy that has not moved) into full steps: a batch
    with no advantage anywhere moved the weights by 0.01. With eps 1e-5 such gradients move nothing."""
    return _torch().optim.Adam(net.parameters(), lr=PPO['lr'] if lr is None else lr, eps=1e-5)


def export(net):
    """The actor's weights as the workers read them (traffic/hivemind_policy.export)."""
    from traffic import hivemind_policy as POL
    linears = [m for m in net.body if hasattr(m, 'weight')]
    return POL.export([(m.weight.detach().tolist(), m.bias.detach().tolist()) for m in linears], clamp=net.clamp)


def fit_bc(samples, seed):
    """An actor fitted to the rules' choices: (net, dict(samples, loss, agreement))."""
    torch = _torch()
    from traffic import hivemind_policy as POL
    net = make_net(seed, len(POL.LOCAL), POL.SETTINGS['hidden'], POL.SETTINGS['clamp'])
    x = torch.tensor([s['x'] for s in samples], dtype=torch.float64)
    y = torch.tensor([float(s['teacher']) for s in samples], dtype=torch.float64)
    optimizer = torch.optim.Adam(net.parameters(), lr=BC['lr'], weight_decay=BC['weight_decay'])
    ones = float(y.sum())
    weight = torch.ones_like(y)
    if BC['balanced'] and 0. < ones < len(samples):
        weight = torch.where(y > .5, len(samples) / (2. * ones), len(samples) / (2. * (len(samples) - ones)))
    soft = y * (1. - 2. * BC['soft']) + BC['soft']
    loss = None
    for _ in range(BC['epochs']):
        optimizer.zero_grad()
        loss = torch.nn.functional.binary_cross_entropy_with_logits(net(x), soft, weight=weight)
        loss.backward()
        optimizer.step()
    with torch.no_grad():
        right = (net(x) > 0.) == (y > .5)
        agree = right.double().mean().item()
        wrong = dict(rules_said_1=int((~right & (y > .5)).sum()), rules_said_0=int((~right & (y < .5)).sum()))
        chance = torch.sigmoid(net(x))
        where_yes = round(float(chance[y > .5].mean()), 4) if ones else None
        where_no = round(float(chance[y < .5].mean()), 4) if ones < len(samples) else None
    return net, dict(samples=len(samples), loss=round(float(loss), 5), agreement=round(agree, 5), disagrees=wrong,
                     chance_where_rules_say_yes=where_yes, chance_where_rules_say_no=where_no)


def ppo_update(state, batch, iteration):
    """One PPO update of a seed's actor and critic from `batch` ([dict(x, g, action, teacher, ret)]); returns its
    log.

    The value target is the return divided by the spread of every return this seed has seen (not centred: a
    return of 0 means "as the rules", and stays 0), kept within +-`advantage_limit`. A choice that is the rules'
    has advantage 0; one that differs has the target less the critic's value. The critic is fitted on the choices
    that followed the rules (see the module text). The actor's loss is the clipped surrogate plus `anchor` x
    KL(policy || imitation policy), which fades by `anchor_decay` each iteration."""
    torch = _torch()
    if not batch:
        return dict(samples=0)
    x = torch.tensor([s['x'] for s in batch], dtype=torch.float64)
    xg = torch.tensor([s['x'] + s['g'] for s in batch], dtype=torch.float64)
    a = torch.tensor([float(s['action']) for s in batch], dtype=torch.float64)
    returns = state['returns']
    spread = statistics.pstdev(returns) if len(returns) > 1 else 1.
    limit = PPO['advantage_limit']
    target = torch.tensor([max(-limit, min(limit, s['ret'] / max(spread, .5))) for s in batch], dtype=torch.float64)
    differs = torch.tensor([s['action'] != s['teacher'] for s in batch])
    net, critic, anchor = state['net'], state['critic'], state['anchor']
    logsig = torch.nn.functional.logsigmoid
    with torch.no_grad():
        old = net(x)
        old_logp = a * logsig(old) + (1. - a) * logsig(-old)
        advantage = torch.where(differs, target - critic(xg), torch.zeros_like(target))
        anchor_p = torch.sigmoid(anchor(x)).clamp(1e-6, 1. - 1e-6)
    beta = PPO['anchor'] * PPO['anchor_decay'] ** iteration
    kl = entropy = surrogate = None
    informative = float(advantage.abs().max()) > 1e-9     # a batch with no advantage anywhere teaches nothing
    for epoch in range(PPO['epochs']):
        logit = net(x)
        logp = a * logsig(logit) + (1. - a) * logsig(-logit)
        ratio = torch.exp(logp - old_logp)
        surrogate = torch.min(ratio * advantage, ratio.clamp(1. - PPO['clip'], 1. + PPO['clip']) * advantage).mean()
        p = torch.sigmoid(logit).clamp(1e-6, 1. - 1e-6)
        kl = (p * torch.log(p / anchor_p) + (1. - p) * torch.log((1. - p) / (1. - anchor_p))).mean()
        entropy = -(p * torch.log(p) + (1. - p) * torch.log(1. - p)).mean()
        if not informative:
            break
        loss = -surrogate + beta * kl - PPO['entropy'] * entropy
        state['optimizer'].zero_grad()
        loss.backward()
        state['optimizer'].step()
    value_loss = None
    followed = ~differs
    if bool(followed.any()) and float(target[followed].abs().max()) > 1e-9:
        for _ in range(PPO['value_epochs']):
            value_loss = ((critic(xg[followed]) - target[followed]) ** 2).mean()
            state['value_optimizer'].zero_grad()
            value_loss.backward()
            state['value_optimizer'].step()
    with torch.no_grad():
        new = torch.sigmoid(net(x))
        moved = (torch.sigmoid(old) - new).abs().mean().item()
    credited = advantage[differs]
    return dict(samples=len(batch), anchor_weight=round(beta, 4), kl_to_imitation=round(float(kl), 5),
                entropy=round(float(entropy), 4), surrogate=round(float(surrogate), 5),
                value_loss=None if value_loss is None else round(float(value_loss), 4),
                mean_change_in_p=round(moved, 5), differing=int(differs.sum()),
                differing_that_paid=int((credited > 1e-9).sum()), differing_that_cost=int((credited < -1e-9).sum()),
                p_ask=_mean([float(v) for v, s in zip(new, batch) if s['kind'] == 'ask']),
                p_offer=_mean([float(v) for v, s in zip(new, batch) if s['kind'] == 'offer']))


def _mean(values):
    return None if not values else round(sum(values) / len(values), 4)


# --------------------------------------------------------------------------- step 2: imitate

def bc_path():
    return OUT_ROOT / 'bc.json'


def imitate(teach_step):
    """Fit one imitation policy per training seed from the teach step's recorded choices (no simulation). Writes
    outputs/hivemind-mappo/train/bc.json and publishes each policy's weights to the registry."""
    from experiments import hivemind_pool as H
    built = B._built_rows()
    out = B.out_dir(teach_step)
    earlier = json.loads(bc_path().read_text(encoding='utf-8')) if bc_path().is_file() else {}
    if earlier.get('teach_step') == teach_step and len(earlier.get('rule') or {}) == len(built[TRAIN]):
        records = B._records(out)             # a re-fit: the rule driver's rows are graded already
        rows = {int(row): dict(r, choices=read_choices(B._episode(out, records[(H.TEACH, TRAIN, int(row))])))
                for row, r in earlier['rule'].items()}
        if any(len(r['choices']) != earlier['rule'][str(row)]['choices'] for row, r in rows.items()):
            raise ValueError('The teach step\'s recorded choices changed since they were graded')
    else:
        rows = grade(out, H.TEACH, TRAIN, built)
    if sorted(rows) != list(range(len(built[TRAIN]))):
        raise ValueError(f'Step {teach_step} does not hold every {TRAIN} row under {H.TEACH}')
    samples = [dict(c, row=row) for row, r in sorted(rows.items()) for c in r['choices']]
    if any(c['action'] != c['teacher'] for c in samples):
        raise ValueError('A teacher episode made a choice that is not the rules\'')
    B.REGISTRY.mkdir(parents=True, exist_ok=True)
    policies = {}
    for seed in PPO['seeds']:
        net, fit = fit_bc(samples, seed)
        weights = export(net)
        digest = H.publish(B.REGISTRY, weights)
        policies[str(seed)] = dict(fit, digest=digest, driver=H.greedy(digest))
    kinds = {kind: dict(choices=sum(c['kind'] == kind for c in samples),
                        rules_chose_1=sum(c['teacher'] for c in samples if c['kind'] == kind))
             for kind in ('ask', 'offer')}
    result = dict(schema=SCHEMA, teach_step=teach_step, row_set=TRAIN, rows=len(rows), settings=BC,
                  samples=len(samples), kinds=kinds,
                  call_rows=[row for row, r in sorted(rows.items()) if r['choices']],
                  rule={str(row): dict(score=r['score'], gate=r['gate'], decisions=r['decisions'],
                                       trip_s=r['trip_s'], crawl_s=r['crawl_s'], events=r['events'],
                                       choices=len(r['choices']))
                        for row, r in sorted(rows.items())},
                  policies=policies)
    R._write(bc_path(), R.dumps(result))
    R._write(EVIDENCE / 'bc.json', R.dumps(result))
    return result


# --------------------------------------------------------------------------- step 3: train

def config_path(step):
    return B.config_path(step)


def out_dir(step):
    return OUT_ROOT / step


def resolve(step, iterations=None, episodes=None):
    """The training step's resolved configuration and expected charge (no simulation). `iterations` and `episodes`
    (a seed, an iteration) default to `PPO`'s; a short rehearsal of the whole loop uses small ones."""
    from traffic import highway_flow_contract as F
    if B.phase_of(step) != PHASE:
        raise ValueError(f'{step} is not a Phase 3 step')
    bc = json.loads(bc_path().read_text(encoding='utf-8'))
    settings = dict(PPO, seeds=list(PPO['seeds']), iterations=int(iterations or PPO['iterations']),
                    episodes=int(episodes or PPO['episodes']))
    calls = bc['call_rows']
    per_episode = statistics.fmean(bc['rule'][str(row)]['decisions'] for row in calls)
    episodes = settings['iterations'] * len(settings['seeds']) * min(settings['episodes'], len(calls))
    canaries = 1 + (settings['iterations'] - 1) // settings['canary_every']
    expected = int(round((episodes + canaries) * per_episode))
    teach = json.loads((B.out_dir(bc['teach_step']) / 'charge.json').read_text(encoding='utf-8'))
    rate = teach['decisions'] / teach['charged_seconds']        # the teach step's own rate, its start-up included
    per_iteration = episodes / settings['iterations'] * per_episode / rate + 15.       # grading and the update
    clock = B.START_S + settings['iterations'] * per_iteration + B.SETTLE_S
    state = B._ledger_state(PHASE)
    allowance = B.ALLOWANCE[PHASE]
    seconds_left = allowance['seconds'] - state['seconds']
    charge = dict(expected_decisions=expected, projected_decisions=round(R.projected(expected)),
                  expected_episodes=episodes + canaries, expected_clock_seconds=round(clock, 1),
                  reserve_seconds=round(max(0., min(clock * 1.35 + 120., seconds_left - KEEP_FOR_COMPARISON_S)), 3),
                  guard_margin=R.MARGIN, decisions_left=allowance['decisions'] - state['decisions'],
                  seconds_left=round(seconds_left, 3),
                  phase_used=dict(segments=state['segments'], decisions=state['decisions'],
                                  seconds=round(state['seconds'], 3)),
                  total_wall_seconds=state['study_cap'] + sum(a['seconds'] for a in B.ALLOWANCE.values()),
                  study_cap_without_this_track=state['study_cap'],
                  charged_outside_this_track=round(state['others'], 3),
                  estimate_source=f'the teach step\'s mean of {per_episode:.0f} decisions an episode on its '
                                  f'{len(calls)} rows with a choice, at its measured {rate:.0f} decisions per clock '
                                  'second; 15 s an iteration for grading and the update')
    return dict(schema=SCHEMA, step=step, phase=PHASE, teach_step=bc['teach_step'], row_set=TRAIN,
                call_rows=len(calls), imitation={seed: p['digest'] for seed, p in bc['policies'].items()},
                ppo=settings, reward=REWARD, round_index=B.ROUND_INDEX, backend='libsumo', workers=B.WORKERS,
                priority=B.PRIORITY, backgrounds=[B.BACKGROUND], allowance=allowance,
                sources={p: F.file_digest(ROOT / p) for p in SOURCES}, charge=charge, authorization=AUTHORIZATION,
                simulator='SUMO (libsumo); no physics', held_out='none: this track\'s training rows only')


def _dispatch(session, pool, tasks, run_name, canary, projected, P):
    """One training batch on the pool, charged. A batch in which a task fails is charged its projection and
    reported as None (the caller counts it); a canary mismatch is charged and raised."""
    session.check_next(projected)
    pool_tasks = [P.Task(t['row_set'], t['row'], t['driver'], background=B.BACKGROUND, run=run_name) for t in tasks]
    try:
        result = pool.run(pool_tasks, canary=canary)
    except P.CanaryMismatch as error:
        if error.result is not None:
            R.charge(session, error.result, pool_tasks, training_row_set=TRAIN)
        else:
            session.charge_estimate(projected, f'{run_name}: {error}')
        raise
    except RuntimeError as error:
        session.charge_estimate(projected, f'{run_name} failed before reporting: {str(error)[:300]}')
        return None, str(error)
    R.charge(session, result, pool_tasks, training_row_set=TRAIN)
    return result, None


def run(step):
    """The training step: PPO for every seed in one session on one pool. Returns the summary it writes."""
    from experiments import hivemind_pool as H
    from experiments import v15_pool as P
    from traffic import hivemind_policy as POL
    torch = _torch()
    form = R.read_slim(config_path(step))
    resolved = json.loads(json.dumps(resolve(step, form['settings']['ppo']['iterations'],
                                             form['settings']['ppo']['episodes'])))
    sha = R.pin(config_path(step), resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    out = out_dir(step)
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: a step runs once')
    R.write_resolved(out, resolved)
    log = R.Log(out / 'training-log.jsonl')
    bc = json.loads(bc_path().read_text(encoding='utf-8'))
    built = B._built_rows()
    cfg, calls = resolved['ppo'], bc['call_rows']
    rule = {int(row): r for row, r in bc['rule'].items()}
    per_episode = statistics.fmean(rule[row]['decisions'] for row in calls)
    seeds = {}
    for seed in cfg['seeds']:
        weights = json.loads((B.REGISTRY / f'hive-{bc["policies"][str(seed)]["digest"]}.json').read_text())
        net = make_net(seed, len(POL.LOCAL), POL.SETTINGS['hidden'], POL.SETTINGS['clamp'])
        linears = [m for m in net.body if hasattr(m, 'weight')]
        with torch.no_grad():
            for linear, layer in zip(linears, weights['layers']):
                linear.weight.copy_(torch.tensor(layer['w'], dtype=torch.float64))
                linear.bias.copy_(torch.tensor(layer['b'], dtype=torch.float64))
        anchor = make_net(seed, len(POL.LOCAL), POL.SETTINGS['hidden'], POL.SETTINGS['clamp'])
        anchor.load_state_dict(net.state_dict())
        for parameter in anchor.parameters():
            parameter.requires_grad_(False)
        critic = make_net(seed + 1000, len(POL.LOCAL) + len(POL.GLOBAL), POL.SETTINGS['hidden'])
        seeds[seed] = dict(net=net, anchor=anchor, critic=critic, returns=[], rng=random.Random(7400000 + seed),
                           optimizer=actor_optimizer(net, cfg['lr']),
                           value_optimizer=torch.optim.Adam(critic.parameters(), lr=cfg['value_lr']),
                           digest=bc['policies'][str(seed)]['digest'], history=[])
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The learner does not run at {B.PRIORITY} priority')
    from concurrent.futures import ProcessPoolExecutor
    from experiments import v15_ledger as L
    failures, stopped, started = [], None, time.perf_counter()
    graders = ProcessPoolExecutor(max_workers=GRADERS, initializer=_grader_start, initargs=(B.PRIORITY,))
    list(graders.map(abs, range(GRADERS)))                # start them before the charged session
    with R.session(resolved, sha, out, phase=PHASE, decision_allowance=resolved['allowance']['decisions']) as session:
        session.segment['hivemind_step'] = step
        with P.WorkerPool(B.WORKERS, out, backend='libsumo', round_index=B.ROUND_INDEX, priority=B.PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {PHASE} step {step}'
            for iteration in range(cfg['iterations']):
                tasks, drivers = [], {}
                for seed, state in seeds.items():
                    state['digest'] = H.publish(out / 'policies', export(state['net']))
                    drivers[seed] = H.sampled(state['digest'], f'{seed}x{iteration:03d}')
                    chosen = state['rng'].sample(calls, min(cfg['episodes'], len(calls)))
                    tasks += [dict(row_set=TRAIN, row=row, driver=drivers[seed]) for row in sorted(chosen)]
                canary = iteration % cfg['canary_every'] == 0
                projected = R.projected((len(tasks) + int(canary)) * per_episode)
                try:
                    result, error = _dispatch(session, pool, tasks, f'hivemind-{step}-i{iteration:03d}', canary,
                                              projected, P)
                except L.BudgetExceeded as limit:       # the reservation or the allowance is used up: stop here,
                    stopped = dict(iteration=iteration, reason=str(limit)[:300])    # and keep what was learned
                    log(dict(step=step, stopped=stopped))
                    break
                if result is None:
                    failures.append(dict(iteration=iteration, error=error[:500]))
                    log(dict(step=step, iteration=iteration, failed=error[:300]))
                    if len(failures) > cfg['failures_allowed']:
                        raise RuntimeError(f'{len(failures)} training batches failed; first: {failures[0]["error"]}')
                    continue
                if result.canary is not None and not result.canary['matched']:
                    raise P.CanaryMismatch(f'iteration {iteration}: {result.canary}', result)
                graded = grade_batch(graders, out, tasks, built, B._records(out))
                for seed, state in seeds.items():
                    rows = {row: g for (driver, row), g in graded.items() if driver == drivers[seed]}
                    batch, returns, flips = [], [], 0
                    for row, r in rows.items():
                        ret = r['score'] - rule[row]['score']
                        returns.append(ret)
                        for c in r['choices']:
                            batch.append(dict(x=c['x'], g=c['g'], action=c['action'], teacher=c['teacher'],
                                              kind=c['kind'], ret=ret))
                            flips += c['action'] != c['teacher']
                    state['returns'] += returns
                    entry = dict(step=step, iteration=iteration, seed=seed, policy=state['digest'],
                                 episodes=len(rows), mean_return_s=round(statistics.fmean(returns), 3),
                                 gates=sum(r['gate'] for r in rows.values()),
                                 rule_gates=sum(rule[row]['gate'] for row in rows),
                                 events=_sum_events(r['events'] for r in rows.values()),
                                 rule_events=_sum_events(rule[row]['events'] for row in rows),
                                 mean_trip_s=round(statistics.fmean(r['trip_s'] - rule[row]['trip_s']
                                                                    for row, r in rows.items()), 3),
                                 mean_crawl_s=round(statistics.fmean(r['crawl_s'] - rule[row]['crawl_s']
                                                                     for row, r in rows.items()), 3),
                                 choices=len(batch), differ_from_rules=flips,
                                 clock_s=round(time.perf_counter() - started, 1))
                    entry.update(ppo_update(state, batch, iteration))
                    state['history'].append(entry)
                    log(entry)
                    torch.save(dict(iteration=iteration, net=state['net'].state_dict(),
                                    critic=state['critic'].state_dict(), returns=state['returns']),
                               out / f'checkpoint-seed-{seed}.pt')
    graders.shutdown()
    charge = R.write_charge(out, session)
    B.REGISTRY.mkdir(parents=True, exist_ok=True)
    final = {}
    for seed, state in seeds.items():
        digest = H.publish(B.REGISTRY, export(state['net']))
        final[str(seed)] = dict(digest=digest, driver=H.greedy(digest), imitation=bc['policies'][str(seed)]['digest'])
    summary = dict(schema=SCHEMA, step=step, phase=PHASE, policies=final, failures=failures, stopped_early=stopped,
                   charge={k: charge.get(k) for k in ('status', 'charged_seconds', 'decisions', 'evaluation_episodes',
                                                      'workers')},
                   history={str(seed): state['history'] for seed, state in seeds.items()})
    R._write(out / 'summary.json', R.dumps(summary))
    R._write(EVIDENCE / step / 'summary.json', R.dumps(summary))
    R._write(EVIDENCE / step / 'report.md', markdown(summary))
    return summary


def _sum_events(groups):
    total = {}
    for events in groups:
        for key, value in events.items():
            total[key] = total.get(key, 0) + value
    return total


def markdown(summary):
    lines = [f'# Hive-mind training step {summary["step"]} (ledger phase {summary["phase"]})', '',
             'SUMO only, this track\'s training rows. Each line is one iteration of one seed: the policy drove a '
             'batch of training rows with its choices drawn at random. "Return" is the mean over the batch of the '
             'episode\'s score less the rule driver\'s on the same row, in seconds (above 0: better than the rules).',
             '']
    c = summary.get('charge') or {}
    if c:
        lines += [f'- **Charged:** {c["charged_seconds"]:.1f} s and {c["decisions"]:,} decisions on {c["workers"]} '
                  f'workers ({c["status"]}).', '']
    if summary.get('stopped_early'):
        lines += [f'- **Stopped early**, before iteration {summary["stopped_early"]["iteration"]}: '
                  f'{summary["stopped_early"]["reason"]}', '']
    for seed, history in summary['history'].items():
        lines += [f'## Seed {seed}', '', '| Iteration | Episodes | Return (s) | Gates (rules) | Events (rules) | '
                  'Choices | Differ from the rules | Chance of asking | Chance of offering | KL to imitation |',
                  '|---|---|---|---|---|---|---|---|---|---|']
        for h in history:
            lines.append(f'| {h["iteration"]} | {h["episodes"]} | {h["mean_return_s"]:+} | {h["gates"]} '
                         f'({h["rule_gates"]}) | {h["events"] or "none"} ({h["rule_events"] or "none"}) | '
                         f'{h["choices"]} | {h["differ_from_rules"]} | {h.get("p_ask")} | {h.get("p_offer")} | '
                         f'{h.get("kl_to_imitation")} |')
        lines.append('')
    lines += ['## Policies', ''] + [f'- Seed {seed}: `{p["driver"]}` (imitation: `{p["imitation"]}`)'
                                    for seed, p in summary['policies'].items()]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('bc', 'resolve', 'run'))
    parser.add_argument('step', help='bc: the teach step; resolve and run: the training step')
    parser.add_argument('--iterations', type=int)
    parser.add_argument('--episodes', type=int, help='episodes a seed in each iteration')
    args = parser.parse_args(argv)
    if args.command == 'bc':
        result = imitate(args.step)
        print(json.dumps({k: v for k, v in result.items() if k != 'rule'}, indent=1)[:3000])
    elif args.command == 'resolve':
        resolved = resolve(args.step, args.iterations, args.episodes)
        R.check_limits(resolved)
        form = R.write_slim(config_path(args.step), resolved)
        print(json.dumps(dict(config=config_path(args.step).relative_to(ROOT).as_posix(),
                              resolved_sha256=form['resolved_sha256'], charge=resolved['charge']), indent=1))
    else:
        summary = run(args.step)
        print(json.dumps({k: v for k, v in summary.items() if k != 'history'}, indent=1))


if __name__ == '__main__':
    main()
