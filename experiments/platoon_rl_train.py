"""Train the learned close-following controller (RL-trained CACC) with PPO on traffic/platoon_jax.py.

One shared policy drives every follower of every line (parameter sharing; each car acts on its own observation).
The broadcaster's samples during its shock are masked out of the loss, since its command is overridden.

    python experiments/platoon_rl_train.py --out outputs/platoon-rl/run01 --minutes 9 [--resume]

Runs for `--minutes` of wall time, then saves a checkpoint and returns; call again with --resume to continue. The
policy is also exported as plain numpy weights (policy.npz) for inference without JAX.
"""
from __future__ import annotations

import argparse
import json
import pickle
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import jax
import jax.numpy as jnp
import numpy as np
import optax

from traffic import platoon_jax as P

CFG = dict(lines=4096, rollout=16, gamma=.99, lam=.95, epochs=4, minibatches=8, lr=1e-3, lr_end=1e-4, total_iters=1400, clip=.2, ent=1e-3,
           vf=.5, max_grad=.5, reward_scale=.1, hidden=64, vhidden=128, seed=0, shield=0, emerg_share=.25)


def init_mlp(key, sizes, last_scale=1.):
    ps = []
    for i, (a, b) in enumerate(zip(sizes[:-1], sizes[1:])):
        key, k = jax.random.split(key)
        sc = last_scale if i == len(sizes) - 2 else np.sqrt(2.)
        w = jax.nn.initializers.orthogonal(sc)(k, (a, b))
        ps.append((w, jnp.zeros(b)))
    return ps


def mlp(ps, x):
    for w, b in ps[:-1]:
        x = jnp.tanh(x @ w + b)
    w, b = ps[-1]
    return x @ w + b


def init_params(key, cfg):
    k1, k2 = jax.random.split(key)
    return dict(pi=init_mlp(k1, [P.OBS_DIM, cfg['hidden'], cfg['hidden'], 1], .01),
                log_std=jnp.full((1,), -1.2),
                vf=init_mlp(k2, [P.OBS_DIM, cfg['vhidden'], cfg['vhidden'], 1], 1.))


def make_policy_fn(params, deterministic=True):
    def fn(vw, obs):
        mu = mlp(params['pi'], obs)[..., 0]
        return P.action_to_u(mu)
    return fn


def build(cfg):
    B, T, F, NF = cfg['lines'], cfg['rollout'], P.OBS_DIM, P.N_CARS - 1
    opt = optax.chain(optax.clip_by_global_norm(cfg['max_grad']), optax.adam(optax.linear_schedule(cfg['lr'], cfg['lr_end'], cfg['total_iters'] * cfg['epochs'] * cfg['minibatches']), eps=1e-5))

    def act(params, obs, key):
        mu = mlp(params['pi'], obs)[..., 0]
        std = jnp.exp(params['log_std'][0])
        a = mu + std * jax.random.normal(key, mu.shape)
        logp = -.5 * ((a - mu) / std) ** 2 - params['log_std'][0] - .5 * jnp.log(2 * jnp.pi)
        return a, logp

    def value(params, obs):
        return mlp(params['vf'], obs)[..., 0]

    def env_step(carry, _):
        params, s, key, ep_stats = carry
        key, ka, ks, kr = jax.random.split(key, 4)
        vw = P.view(s)
        obs = P.observe(vw)[:, 1:]                                          # (B,NF,F)
        a, logp = act(params, obs, ka)
        u = jnp.concatenate([jnp.zeros((B, 1)), P.action_to_u(a)], 1)
        if cfg['shield']:
            u = P.shield(vw, u)
        ns, r, col, info = P.step(s, u, ks)
        trunc = (ns.t >= P.EP_STEPS) & ~col
        done = col | trunc
        mask = ~info['overridden'][:, 1:]
        # bootstrap through time-limit truncation
        r_f = cfg['reward_scale'] * r[:, 1:] + cfg['gamma'] * trunc[:, None] * value(params, P.observe(P.view(ns))[:, 1:])
        fresh = P.reset(kr, B, dict(emerg_share=cfg['emerg_share']))
        ns = jax.tree_util.tree_map(
            lambda n, f: jnp.where(done.reshape((-1,) + (1,) * (n.ndim - 1)), f, n), ns, fresh)
        ep_stats = dict(eps=ep_stats['eps'] + done.sum(), cols=ep_stats['cols'] + col.sum(),
                        abs_e=ep_stats['abs_e'] + jnp.abs(info['e'][:, 1:]).mean(),
                        within=ep_stats['within'] + (jnp.abs(info['e'][:, 1:]) < 1.).mean(),
                        r=ep_stats['r'] + r[:, 1:].mean())
        tr = dict(obs=obs, a=a, logp=logp, v=value(params, obs), r=r_f, done=done, mask=mask)
        return (params, ns, key, ep_stats), tr

    def loss_fn(params, mb):
        mu = mlp(params['pi'], mb['obs'])[..., 0]
        ls = params['log_std'][0]
        logp = -.5 * ((mb['a'] - mu) / jnp.exp(ls)) ** 2 - ls - .5 * jnp.log(2 * jnp.pi)
        ratio = jnp.exp(logp - mb['logp'])
        adv = mb['adv']
        pg = -jnp.minimum(ratio * adv, jnp.clip(ratio, 1 - cfg['clip'], 1 + cfg['clip']) * adv)
        m = mb['mask'].astype(jnp.float32)
        pg = (pg * m).sum() / jnp.maximum(m.sum(), 1.)
        v = value(params, mb['obs'])
        vl = .5 * ((v - mb['ret']) ** 2).mean()
        ent = ls + .5 * jnp.log(2 * jnp.pi * jnp.e)
        return pg + cfg['vf'] * vl - cfg['ent'] * ent, (pg, vl, ratio)

    @jax.jit
    def update(params, opt_state, s, key):
        z = jnp.zeros(())
        ep0 = dict(eps=z, cols=z, abs_e=z, within=z, r=z)
        (params, s, key, ep), tr = jax.lax.scan(env_step, (params, s, key, ep0), None, T)
        last_v = value(params, P.observe(P.view(s))[:, 1:])

        def gae(carry, x):
            adv_next, v_next = carry
            nonterm = 1. - x['done'][:, None].astype(jnp.float32)
            delta = x['r'] + cfg['gamma'] * v_next * nonterm - x['v']
            adv = delta + cfg['gamma'] * cfg['lam'] * nonterm * adv_next
            return (adv, x['v']), adv
        _, adv = jax.lax.scan(gae, (jnp.zeros_like(last_v), last_v), tr, reverse=True)
        ret = adv + tr['v']
        flat = lambda x: x.reshape((T * B * NF,) + x.shape[3:])
        data = dict(obs=flat(tr['obs']), a=flat(tr['a']), logp=flat(tr['logp']), adv=flat(adv), ret=flat(ret),
                    mask=flat(jnp.broadcast_to(tr['mask'], adv.shape)))
        m = data['mask']
        mu_a = (data['adv'] * m).sum() / m.sum()
        sd_a = jnp.sqrt((((data['adv'] - mu_a) ** 2) * m).sum() / m.sum())
        data['adv'] = (data['adv'] - mu_a) / (sd_a + 1e-8)
        n = T * B * NF
        mbs = n // cfg['minibatches']

        def epoch(carry, k):
            params, opt_state = carry
            perm = jax.random.permutation(k, n)[: mbs * cfg['minibatches']].reshape(cfg['minibatches'], mbs)

            def mb_step(carry, ix):
                params, opt_state = carry
                mb = jax.tree_util.tree_map(lambda x: x[ix], data)
                (l, aux), g = jax.value_and_grad(loss_fn, has_aux=True)(params, mb)
                upd, opt_state = opt.update(g, opt_state, params)
                return (optax.apply_updates(params, upd), opt_state), (l, aux[0], aux[1])
            return jax.lax.scan(mb_step, (params, opt_state), perm)
        key, ke = jax.random.split(key)
        (params, opt_state), (l, pg, vl) = jax.lax.scan(epoch, (params, opt_state),
                                                        jax.random.split(ke, cfg['epochs']))
        stats = dict(loss=l.mean(), pg=pg.mean(), vl=vl.mean(), std=jnp.exp(params['log_std'][0]),
                     eps=ep['eps'], cols=ep['cols'], abs_e=ep['abs_e'] / T, within=ep['within'] / T, r=ep['r'] / T)
        return params, opt_state, s, key, stats

    return opt, update


def export_npz(params, path):
    d = {}
    for i, (w, b) in enumerate(params['pi']):
        d[f'w{i}'] = np.asarray(w); d[f'b{i}'] = np.asarray(b)
    d['log_std'] = np.asarray(params['log_std'])
    np.savez(path, **d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='outputs/platoon-rl/run01')
    ap.add_argument('--minutes', type=float, default=9.)
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--lines', type=int, default=None)
    ap.add_argument('--set', action='append', default=[], help='cfg override key=value')
    args = ap.parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    cfg = dict(CFG)
    if args.lines:
        cfg['lines'] = args.lines
    for kv in args.set:
        k_, v_ = kv.split('=')
        cfg[k_] = type(CFG[k_])(float(v_)) if not isinstance(CFG[k_], int) else int(v_)
    ck = out / 'checkpoint.pkl'
    opt, update = build(cfg)
    key = jax.random.PRNGKey(cfg['seed'])
    if args.resume and ck.exists():
        st = pickle.load(open(ck, 'rb'))
        params, opt_state, it, samples, elapsed = st['params'], st['opt_state'], st['it'], st['samples'], st['elapsed']
        key = jax.random.PRNGKey(cfg['seed'] + it)
    else:
        key, kp = jax.random.split(key)
        params = init_params(kp, cfg); opt_state = opt.init(params); it = samples = 0; elapsed = 0.
        (out / 'config.json').write_text(json.dumps(dict(cfg=cfg, obs_dim=P.OBS_DIM, dt=P.DT, n_cars=P.N_CARS,
                                                         ep_steps=P.EP_STEPS, jax=jax.__version__), indent=1))
    key, kr = jax.random.split(key)
    s = P.reset(kr, cfg['lines'], dict(emerg_share=cfg['emerg_share']))
    log = open(out / 'train_log.jsonl', 'a')
    t0 = time.time()
    per_iter = cfg['lines'] * (P.N_CARS - 1) * cfg['rollout']
    while time.time() - t0 < args.minutes * 60:
        params, opt_state, s, key, st = update(params, opt_state, s, key)
        it += 1; samples += per_iter
        if it % 10 == 0 or it == 1:
            st = {k: float(v) for k, v in st.items()}
            st.update(it=it, samples=samples, wall_s=round(elapsed + time.time() - t0, 1),
                      col_per_ep=st['cols'] / max(st['eps'], 1.))
            log.write(json.dumps(st) + '\n'); log.flush()
            print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in st.items()}), flush=True)
        if it % 100 == 0:
            pickle.dump(dict(params=params, opt_state=opt_state, it=it, samples=samples,
                             elapsed=elapsed + time.time() - t0), open(ck, 'wb'))
    elapsed += time.time() - t0
    pickle.dump(dict(params=params, opt_state=opt_state, it=it, samples=samples, elapsed=elapsed), open(ck, 'wb'))
    export_npz(params, out / 'policy.npz')
    print(f'saved it={it} samples={samples:.3g} elapsed={elapsed/60:.1f} min')


if __name__ == '__main__':
    main()
