"""The chain-formation sweep: hivemind share x layer on/off x seeds, each one LA sandbox run
(experiments/chain_formation_run.py), several at once. Then `table.md`, `results.json` and `sweep.png` in `--out`.

    python experiments/chain_formation_sweep.py --out outputs/chain-formation/sweep-v01 --shares 10 20 30 40 50 \
        --seeds 1 2 --minutes 10 --jobs 4
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
KEYS = ('linked_share_mean', 'chain_len_mean', 'chain_len_max', 'link_lifetime_median_s', 'link_lifetime_mean_s',
        'regular_mean_mph', 'regular_hard_brakes_per_car_h', 'regular_emergency_per_car_h', 'regular_stopped_share',
        'near_regular_mean_mph', 'near_regular_hard_brake_share', 'hive_mean_mph', 'hive_hard_brakes_per_car_h',
        'hive_lane_changes_per_car_h', 'regular_lane_changes_per_car_h')


# Rule variants: name -> chain_formation SETTINGS overrides ('off': the layer off, the no-chaining baseline)
VARIANTS = {
    'off': None,
    'on': {},
    # lane changes for the chain without slowing down to make them, and regroup behind a peer that changed lane
    'a': {'lc_mode_chain': 1793},
    # SUMO's lane-change speed adaptation kept, no regroup: a follower whose peer changed lane approaches it again
    'c': {'regroup_s': 0.},
}


def one(args):
    share, chain, seed, a = args
    out = Path(a.out) / f'share{share:02d}-{chain}-seed{seed}'
    if (out / 'summary.json').exists():
        return out
    variant = VARIANTS[chain]
    cmd = [sys.executable, str(ROOT / 'experiments/chain_formation_run.py'), '--share', str(share), '--chain',
           'off' if variant is None else 'on', '--seed', str(seed), '--minutes', str(a.minutes), '--warmup',
           str(a.warmup), '--total', str(a.total), '--out', str(out)]
    if variant:
        cmd += ['--set'] + [f'{k}={v}' for k, v in variant.items()]
    out.mkdir(parents=True, exist_ok=True)
    with open(out / 'run.log', 'w') as log:
        subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=False)
    return out


def table(out, shares, seeds, variants=('off', 'on')):
    rows, results = [], {}
    for share in shares:
        for chain in variants:
            runs = []
            for seed in seeds:
                f = Path(out) / f'share{share:02d}-{chain}-seed{seed}' / 'summary.json'
                if f.exists():
                    runs.append(json.loads(f.read_text()))
            if not runs:
                continue
            mean = {k: sum(r[k] for r in runs) / len(runs) for k in KEYS}
            mean['collisions'] = sum(r['sumo_collisions_total'] for r in runs)
            mean['collision_events_measured'] = sum(r['collisions']['events'] for r in runs)
            mean['teleports'] = sum(r['teleports'] for r in runs)
            mean['runs'] = len(runs)
            mean['per_seed'] = {r['seed']: {k: r[k] for k in KEYS} for r in runs}
            results[f'{share}-{chain}'] = mean
    head = ('| Hivemind share | Layer | Hivemind cars in a chain | Mean chain length (cars) | Median link life (s) '
            '| Regular cars mph | Regular hard brakes per car-hour | Regular stopped share | Hivemind mph '
            '| Hivemind lane changes per car-hour | Collisions |')
    rows = [head, '|' + ' --- |' * 11]
    for key, m in results.items():
        share, chain = key.split('-')
        rows.append(f"| {share}% | {chain} | {100 * m['linked_share_mean']:.1f}% | {m['chain_len_mean']:.2f} "
                    f"| {m['link_lifetime_median_s']:.0f} | {m['regular_mean_mph']:.2f} "
                    f"| {m['regular_hard_brakes_per_car_h']:.1f} | {100 * m['regular_stopped_share']:.3f}% "
                    f"| {m['hive_mean_mph']:.2f} | {m['hive_lane_changes_per_car_h']:.1f} | {m['collisions']} |")
    (Path(out) / 'table.md').write_text('\n'.join(rows) + '\n')
    (Path(out) / 'results.json').write_text(json.dumps(results, indent=1))
    return results


def plot(out, results, shares, variants=('off', 'on')):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.4))
    panels = (('linked_share_mean', 'Hivemind cars in a chain (%)', 100.),
              ('regular_mean_mph', 'Regular cars: mean speed (mph)', 1.),
              ('regular_hard_brakes_per_car_h', 'Regular cars: hard brakes per car-hour', 1.))
    for ax, (key, title, scale) in zip(axes, panels):
        palette = ['#8a8a8a', '#1a9e3f', '#2f6fdb', '#f08c00', '#8a3fd1']
        for chain, color in zip(variants, palette):
            xs = [s for s in shares if f'{s}-{chain}' in results]
            ys = [scale * results[f'{s}-{chain}'][key] for s in xs]
            ax.plot(xs, ys, 'o-', color=color, label='no chaining (baseline)' if chain == 'off' else f'rules {chain}')
            for s in xs:
                per = results[f'{s}-{chain}']['per_seed']
                ax.scatter([s] * len(per), [scale * v[key] for v in per.values()], color=color, s=10, alpha=.5)
        ax.set_title(title, fontsize=11)
        ax.set_xlabel('Hivemind share of all cars (%)')
        ax.grid(alpha=.3)
    axes[0].legend(frameon=False)
    fig.tight_layout()
    fig.savefig(Path(out) / 'sweep.png', dpi=150)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--shares', type=int, nargs='+', default=[10, 20, 30, 40, 50])
    ap.add_argument('--seeds', type=int, nargs='+', default=[1, 2])
    ap.add_argument('--minutes', type=float, default=10.)
    ap.add_argument('--warmup', type=float, default=120.)
    ap.add_argument('--total', type=int, default=2000)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--variants', nargs='+', default=['off', 'on'], choices=sorted(VARIANTS))
    ap.add_argument('--table-only', action='store_true')
    a = ap.parse_args()
    if not a.table_only:
        work = [(s, c, seed, a) for seed in a.seeds for s in a.shares for c in a.variants]
        with ThreadPoolExecutor(a.jobs) as pool:
            for out in pool.map(one, work):
                print('done', out, flush=True)
    results = table(a.out, a.shares, a.seeds, a.variants)
    plot(a.out, results, a.shares, a.variants)
    print((Path(a.out) / 'table.md').read_text())


if __name__ == '__main__':
    main()
