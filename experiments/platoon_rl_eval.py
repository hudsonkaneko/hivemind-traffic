"""Evaluate the learned close-following policy against the classical controllers on held-out shock scenarios.

    python experiments/platoon_rl_eval.py --run outputs/platoon-rl/run01 [--video]

Every controller drives exactly the same scenarios (same episode parameters and the same radio packet draws).
Writes eval.json, eval.md, plots (PNG) and, with --video, an MP4 of one hard-braking scenario side by side.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import jax
import jax.numpy as jnp
import numpy as np

from traffic import platoon_jax as P

EVAL_SEED = 20261210           # never used in training (training uses PRNGKey(0) and its splits)

SETS = {
    'main (randomised like training, 25% of brakings are emergency stops)': dict(emerg_share=.25),
    'braking, loss 0': dict(p_brake=1., loss=0.),
    'braking, loss 0.25': dict(p_brake=1., loss=.25),
    'braking, loss 0.5': dict(p_brake=1., loss=.5),
    'braking, loss 0.8 (unseen)': dict(p_brake=1., loss=.8),
    'emergency stop 5-8 m/s2, 2-5 s': dict(p_brake=1., emerg_share=1.),
    'emergency stop, loss 0.5': dict(p_brake=1., emerg_share=1., loss=.5),
    'h 0.3 s, braking': dict(p_brake=1., h=.3),
    'h 0.6 s, braking': dict(p_brake=1., h=.6),
    'head car brakes, broadcast off': dict(p_brake=1., k=0, bc_on=0.),
    'head car brakes, broadcast on': dict(p_brake=1., k=0),
}


def load_policy(path):
    d = np.load(path)
    layers = []
    i = 0
    while f'w{i}' in d:
        layers.append((jnp.asarray(d[f'w{i}']), jnp.asarray(d[f'b{i}']))); i += 1

    def fn(vw, obs):
        x = obs
        for w, b in layers[:-1]:
            x = jnp.tanh(x @ w + b)
        return P.action_to_u((x @ layers[-1][0] + layers[-1][1])[..., 0])
    return fn


def _shielded(fn):
    return lambda vw, obs: P.shield(vw, fn(vw, obs))


def controllers(run, policies=()):
    pols = {f'RL {Path(pp).stem} + shield': load_policy(Path(run) / pp) for pp in policies} if policies else \
        {'RL + shield': load_policy(Path(run) / 'policy.npz')}
    # order: unshielded RL first (it was trained without the shield), then the shielded variants
    c = {}
    for k, f in pols.items():
        c[k.replace(' + shield', '')] = f
        c[k] = _shielded(f)
    cacc = P.tuned_cacc(.7, 6.)   # best on validation (outputs/platoon-rl/cacc_tuning_v02.json + kd extension)
    c.update({'tuned CACC + shield': lambda vw, obs: P.shield(vw, cacc(vw)),
              'tuned CACC (no shield)': lambda vw, obs: cacc(vw),
              'Rule follow law (hivemind_gaps)': lambda vw, obs: P.rule_follow(vw)})
    return c


def evaluate(ctrls, lines):
    res = {}
    for si, (name, ov) in enumerate(SETS.items()):
        k = jax.random.PRNGKey(EVAL_SEED + si)
        s0 = P.reset(k, lines, ov)
        res[name] = {}
        for cn, fn in ctrls.items():
            tr = P.rollout(fn, s0, P.EP_STEPS, jax.random.fold_in(k, 7))
            res[name][cn] = P.metrics(jax.device_get(tr), s0.p)
            print(name, '|', cn, '|', {a: round(b, 3) for a, b in res[name][cn].items()}, flush=True)
    return res


def table(res):
    cols = [('collision_rate', 'collisions', '{:.2%}'), ('min_gap_m', 'min gap m', '{:.2f}'),
            ('p01_gap_m', '1st pct line-min gap m', '{:.2f}'), ('rms_gap_err_m', 'RMS gap err m', '{:.2f}'),
            ('within_1m_share', 'within ±1 m', '{:.1%}'), ('time_gap_s', 'mean time gap s', '{:.2f}'), ('rms_jerk', 'RMS jerk m/s³', '{:.2f}'),
            ('hard_brake_share', 'braking < -4', '{:.2%}'), ('string_gain_median', 'string gain (median)', '{:.2f}'),
            ('string_gain_max_p90', 'string gain p90', '{:.2f}'), ('string_stable_share', 'string-stable lines', '{:.1%}')]
    lines = []
    for sname, by in res.items():
        lines.append(f'\n### {sname}\n')
        lines.append('| controller | ' + ' | '.join(c[1] for c in cols) + ' |')
        lines.append('|---' * (len(cols) + 1) + '|')
        for cn, m in by.items():
            lines.append(f'| {cn} | ' + ' | '.join(c[2].format(m[c[0]]) if c[0] in m and m[c[0]] == m[c[0]] else '–'
                                                    for c in cols) + ' |')
    return '\n'.join(lines)


def demo_trace(ctrls, ov, seed=EVAL_SEED + 99, pick=None):
    s0 = P.reset(jax.random.PRNGKey(seed), 64, ov)
    out = {}
    for cn, fn in ctrls.items():
        tr = jax.device_get(P.rollout(fn, s0, P.EP_STEPS, jax.random.PRNGKey(seed + 1)))
        out[cn] = tr
    return s0, out


def plot_demo(s0, traces, b, path, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    n = len(traces)
    fig, ax = plt.subplots(3, n, figsize=(5.2 * n, 9), sharex=True, sharey='row')
    t = np.arange(P.EP_STEPS) * P.DT
    cmap = plt.get_cmap('viridis')
    k = int(s0.p.k[b])
    for j, (cn, tr) in enumerate(traces.items()):
        for i in range(P.N_CARS):
            c = 'crimson' if i == k else cmap(i / P.N_CARS)
            lw = 2.2 if i == k else 1.2
            ax[0, j].plot(t, tr['v'][:, b, i], color=c, lw=lw)
            if i > 0:
                ax[1, j].plot(t, tr['gap'][:, b, i], color=c, lw=lw)
            ax[2, j].plot(t, tr['a'][:, b, i], color=c, lw=lw)
        col = tr['col'][:, b].any()
        ax[0, j].set_title(cn + ('  — COLLISION' if col else ''), color='crimson' if col else 'black')
        ax[2, j].set_xlabel('time (s)')
    ax[1, 0].set_ylim(0, 40)
    ax[0, 0].set_ylabel('speed (m/s)'); ax[1, 0].set_ylabel('gap to car ahead (m)'); ax[2, 0].set_ylabel('accel (m/s²)')
    fig.suptitle(title + f'  (broadcaster = car {k} in red, h={float(s0.p.h[b]):.2f} s, '
                 f'loss={float(s0.p.loss[b]):.2f})')
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


def plot_loss_sweep(res, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    names = ['braking, loss 0', 'braking, loss 0.25', 'braking, loss 0.5', 'braking, loss 0.8 (unseen)']
    xs = [0, .25, .5, .8]
    mets = [('rms_gap_err_m', 'RMS gap error (m)'), ('string_gain_median', 'string gain (median, <1 = stable)'),
            ('collision_rate', 'collision rate'), ('rms_jerk', 'RMS jerk (m/s³)')]
    fig, ax = plt.subplots(1, 4, figsize=(18, 4))
    for cn in res[names[0]]:
        for a, (m, lab) in zip(ax, mets):
            a.plot(xs, [res[n][cn].get(m, np.nan) for n in names], 'o-', label=cn)
            a.set_title(lab); a.set_xlabel('packet loss')
    ax[1].axhline(1., color='grey', ls=':')
    ax[0].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


def plot_training(run, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows = [json.loads(l) for l in open(Path(run) / 'train_log.jsonl')]
    x = [r['samples'] / 1e6 for r in rows]
    fig, ax = plt.subplots(1, 3, figsize=(15, 3.6))
    ax[0].plot(x, [r['r'] for r in rows]); ax[0].set_title('mean reward per car-step')
    ax[1].plot(x, [r['within'] for r in rows]); ax[1].set_title('share of car-steps within ±1 m of target gap')
    ax[2].semilogy(x, [max(r['cols'], .5) for r in rows]); ax[2].set_title('collisions per iteration (4096 lines)')
    for a in ax:
        a.set_xlabel('million car-steps')
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


def video(s0, traces, b, path, fps=20):
    """Top-down view of the same line under each controller, one lane per controller, camera on the line's middle."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from matplotlib.patches import Rectangle
    names = list(traces)
    k = int(s0.p.k[b])
    fig, ax = plt.subplots(len(names), 1, figsize=(16, 1.7 * len(names) + .6))
    cmap = plt.get_cmap('RdYlGn')
    writer = FFMpegWriter(fps=fps)
    v0 = float(s0.p.vref[b])
    with writer.saving(fig, str(path), dpi=90):
        for f in range(0, P.EP_STEPS, 1):
            for a, cn in zip(ax, names):
                tr = traces[cn]
                a.clear()
                x = tr['x'][f, b]; v = tr['v'][f, b]
                a.set_xlim(x[-1] - 12, x[-1] + 200); a.set_ylim(-3, 3); a.set_yticks([])
                a.axhspan(-1.6, 1.6, color='#ddd'); a.set_xlabel('')
                for i in range(P.N_CARS):
                    c = cmap(np.clip(v[i] / max(v0, 1.), 0, 1))
                    a.add_patch(Rectangle((x[i] - P.CAR_LEN, -.7), P.CAR_LEN, 1.4, fc=c,
                                          ec='crimson' if i == k else 'black', lw=2.5 if i == k else .8))
                    a.text(x[i] - P.CAR_LEN / 2, -1.25, f'{v[i]:.0f}', ha='center', va='top', fontsize=7)
                    if i == k and int(s0.p.ts[b]) <= f < int(s0.p.te[b]):
                        a.text(x[i] - P.CAR_LEN / 2, 2.1, 'BROADCAST', ha='center', fontsize=7, color='crimson')
                    if i > 0:
                        g = tr['gap'][f, b, i]
                        a.text(x[i] + g / 2, 1.3, f'{g:.1f}', ha='center', fontsize=7)
                hit = tr['col'][:f + 1, b].any()
                a.set_title(f'{cn}   t={f * P.DT:4.1f}s   (numbers: gap m above, speed m/s below)   ' + ('COLLISION' if hit else
                            f'min gap {tr["gap"][:f + 1, b, 1:].min():.1f} m'), fontsize=9,
                            color='crimson' if hit else 'black', loc='left')
            fig.tight_layout()
            writer.grab_frame()
    plt.close(fig)


def pick_demo(s0, traces, rl_name):
    """A braking case where the shock is near the front and strong, and where the controllers differ most."""
    p = s0.p
    cands = [b for b in range(s0.x.shape[0]) if float(p.ashock[b]) < -4 and int(p.k[b]) <= 1]
    if not cands:
        cands = list(range(s0.x.shape[0]))
    def spread(b):
        return np.ptp([tr['gap'][:, b, 1:].min() for tr in traces.values()])
    return max(cands, key=spread)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', default='outputs/platoon-rl/run01')
    ap.add_argument('--lines', type=int, default=2048)
    ap.add_argument('--video', action='store_true')
    ap.add_argument('--policy', action='append', default=[], help='policy file(s) in the run folder')
    ap.add_argument('--extra', action='append', default=[], help='name=module:function controller to add')
    args = ap.parse_args()
    run = Path(args.run)
    ctrls = controllers(run, args.policy)
    for e in args.extra:
        name, spec = e.split('=', 1)
        mod, fn = spec.split(':')
        ctrls[name] = getattr(__import__(mod, fromlist=[fn]), fn)
    res = evaluate(ctrls, args.lines)
    (run / 'eval.json').write_text(json.dumps(res, indent=1))
    (run / 'eval.md').write_text('# Close-following evaluation (held-out seeds)\n' + table(res) + '\n')
    plot_loss_sweep(res, run / 'loss_sweep.png')
    plot_training(run, run / 'training_curve.png')
    vid = {k: v for k, v in ctrls.items() if k.startswith('RL') and 'shield' not in k}
    vid.update({k: v for k, v in ctrls.items() if k.startswith('tuned CACC (no') or k.startswith('Rule')})
    s0, traces = demo_trace(vid, dict(p_brake=1., emerg_share=1., loss=.2))
    b = pick_demo(s0, traces, 'RL (learned CACC)')
    plot_demo(s0, traces, b, run / 'demo_braking.png', 'Hard braking near the front of the line')
    if args.video:
        video(s0, traces, b, run / 'demo_braking.mp4')
    print('wrote', run)


if __name__ == '__main__':
    main()
